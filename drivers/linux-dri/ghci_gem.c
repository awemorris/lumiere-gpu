// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_gem.c: buffer objects.  Every object is host memory from the GEM
 * shmem helper or, when flat/scanout requires a single contiguous bus run
 * on hosts without a system IOMMU, coherent DMA memory (ghci.md 11.1).
 *
 * The CPU maps shmem objects cached: the PCIe hosts the driver is for snoop
 * the CPU caches (ghci.md 11.4).  A device-tree GPU need not snoop them, so
 * shmem objects are refused there.
 */

#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/iosys-map.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <drm/drm_print.h>

#include "ghci_drv.h"

static void ghci_bo_free(struct drm_gem_object *obj);
static int ghci_bo_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma);

static const struct drm_gem_object_funcs ghci_gem_funcs = {
	.free = ghci_bo_free,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = ghci_bo_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

static const struct vm_operations_struct ghci_gem_dma_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static void ghci_bo_dma_free(struct drm_gem_object *obj)
{
	struct ghci_bo *bo = to_ghci_bo(obj);

	if (bo->dma_sgt) {
		sg_free_table(bo->dma_sgt);
		kfree(bo->dma_sgt);
		bo->dma_sgt = NULL;
	}

	if (bo->dma_vaddr)
		dma_free_coherent(obj->dev->dev, obj->size, bo->dma_vaddr,
				  bo->dma_addr);

	mutex_destroy(&bo->lock);
	drm_gem_object_release(obj);
	kfree(bo);
}

static void ghci_bo_dma_print_info(struct drm_printer *p, unsigned int indent,
				   const struct drm_gem_object *obj)
{
	const struct ghci_bo *bo = container_of(to_drm_gem_shmem_obj(obj),
						struct ghci_bo, base);

	drm_printf_indent(p, indent, "dma_addr=%pad size=%zu\n",
			  &bo->dma_addr, obj->size);
}

static struct sg_table *ghci_bo_dma_get_sg_table(struct drm_gem_object *obj)
{
	struct ghci_bo *bo = to_ghci_bo(obj);
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = dma_get_sgtable(obj->dev->dev, sgt, bo->dma_vaddr, bo->dma_addr,
			      obj->size);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}

	return sgt;
}

static int ghci_bo_dma_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct ghci_bo *bo = to_ghci_bo(obj);

	iosys_map_set_vaddr(map, bo->dma_vaddr);
	return 0;
}

static int ghci_bo_dma_mmap(struct drm_gem_object *obj,
			    struct vm_area_struct *vma)
{
	struct ghci_bo *bo = to_ghci_bo(obj);
	unsigned long start = drm_vma_node_start(&obj->vma_node);

	if (bo->flags & DRM_GHCI_BO_NO_MMAP)
		return -EPERM;

	if (vma->vm_pgoff >= start)
		vma->vm_pgoff -= start;

	/* Q-2: do not force VM_PFNMAP before dma_mmap_coherent() so IOMMU
	 * remapped allocations using vm_map_pages() succeed cleanly. */
	vm_flags_set(vma, VM_IO | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_ops = &ghci_gem_dma_vm_ops;

	return dma_mmap_coherent(obj->dev->dev, vma, bo->dma_vaddr,
				 bo->dma_addr, obj->size);
}

static const struct drm_gem_object_funcs ghci_gem_dma_funcs = {
	.free = ghci_bo_dma_free,
	.print_info = ghci_bo_dma_print_info,
	.get_sg_table = ghci_bo_dma_get_sg_table,
	.vmap = ghci_bo_dma_vmap,
	.mmap = ghci_bo_dma_mmap,
	.vm_ops = &ghci_gem_dma_vm_ops,
};

static void ghci_bo_vram_free(struct drm_gem_object *obj)
{
	struct ghci_device *gdev = to_ghci(obj->dev);
	struct ghci_bo *bo = to_ghci_bo(obj);

	if (bo->dma_sgt) {
		sg_free_table(bo->dma_sgt);
		kfree(bo->dma_sgt);
		bo->dma_sgt = NULL;
	}

	if (bo->is_vram && drm_mm_node_allocated(&bo->vram_node)) {
		mutex_lock(&gdev->vram_lock);
		drm_mm_remove_node(&bo->vram_node);
		mutex_unlock(&gdev->vram_lock);
	}

	mutex_destroy(&bo->lock);
	drm_gem_object_release(obj);
	kfree(bo);
}

static void ghci_bo_vram_print_info(struct drm_printer *p, unsigned int indent,
				    const struct drm_gem_object *obj)
{
	const struct ghci_bo *bo = container_of(to_drm_gem_shmem_obj(obj),
						struct ghci_bo, base);

	drm_printf_indent(p, indent, "vram_addr=%#llx size=%zu\n",
			  (unsigned long long)bo->gpu_addr, obj->size);
}

static int ghci_bo_vram_mmap(struct drm_gem_object *obj,
			     struct vm_area_struct *vma)
{
	/* Host does not mmap local VRAM directly (§11.3 rule 4). */
	return -EPERM;
}

static struct sg_table *ghci_bo_vram_get_sg_table(struct drm_gem_object *obj)
{
	/* local VRAM is not CPU-mappable/PRIME-exportable; return clean error. */
	return ERR_PTR(-EOPNOTSUPP);
}

static const struct drm_gem_object_funcs ghci_gem_vram_funcs = {
	.free = ghci_bo_vram_free,
	.print_info = ghci_bo_vram_print_info,
	.get_sg_table = ghci_bo_vram_get_sg_table,
	.mmap = ghci_bo_vram_mmap,
};

static struct ghci_bo *ghci_bo_create_vram(struct ghci_device *gdev,
					   size_t size, u32 flags)
{
	struct ghci_bo *bo;
	int ret;

	if (!gdev->vram_mm_init || gdev->local_size == 0)
		return ERR_PTR(-EOPNOTSUPP);

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	mutex_init(&bo->lock);
	bo->flags = flags | DRM_GHCI_BO_NO_MMAP;
	bo->is_vram = true;
	bo->base.base.funcs = &ghci_gem_vram_funcs;

	ret = drm_gem_object_init(&gdev->drm, &bo->base.base, size);
	if (ret) {
		mutex_destroy(&bo->lock);
		kfree(bo);
		return ERR_PTR(ret);
	}

	mutex_lock(&gdev->vram_lock);
	ret = drm_mm_insert_node_generic(&gdev->vram_mm, &bo->vram_node,
					 size, PAGE_SIZE, GHCI_VRAM_NODE_BO,
					 DRM_MM_INSERT_BEST);
	mutex_unlock(&gdev->vram_lock);
	if (ret) {
		mutex_destroy(&bo->lock);
		drm_gem_object_release(&bo->base.base);
		kfree(bo);
		return ERR_PTR(ret);
	}

	bo->gpu_addr = bo->vram_node.start;
	bo->gpu_mapped = true;

	/* Sanity check non-crossing and MEM_FW_VRAM exclusion in flat mode. */
	if (!ghci_has_walker(gdev) &&
	    !ghci_flat_span_valid(gdev, bo->gpu_addr, size, true)) {
		drm_gem_object_put(&bo->base.base);
		return ERR_PTR(-ERANGE);
	}

	/* zero-clear newly allocated local VRAM before handing it out. */
	ret = ghci_vm_clear_vram(gdev, bo->gpu_addr, size);
	if (ret) {
		drm_gem_object_put(&bo->base.base);
		return ERR_PTR(ret);
	}

	return bo;
}

static int ghci_bo_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	struct ghci_bo *bo = to_ghci_bo(obj);

	if (bo->flags & DRM_GHCI_BO_NO_MMAP)
		return -EPERM;

	return drm_gem_shmem_object_mmap(obj, vma);
}

static void ghci_bo_free(struct drm_gem_object *obj)
{
	struct ghci_bo *bo = to_ghci_bo(obj);

	mutex_destroy(&bo->lock);

	/* Frees the object too: the shmem object is the first member. */
	drm_gem_shmem_free(&bo->base);
}

struct drm_gem_object *ghci_gem_create_object(struct drm_device *drm,
					      size_t size)
{
	struct ghci_bo *bo;

	BUILD_BUG_ON(offsetof(struct ghci_bo, base) != 0);

	/* Every shmem object, a dumb buffer or an import too, comes here. */
	if (dev_is_platform(to_ghci(drm)->dev)) {
		drm_warn_once(drm, "shmem objects need a GPU that snoops the CPU caches\n");
		return ERR_PTR(-EOPNOTSUPP);
	}

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	mutex_init(&bo->lock);
	bo->base.base.funcs = &ghci_gem_funcs;
	bo->base.map_wc = false;

	return &bo->base.base;
}

static struct ghci_bo *ghci_bo_create_dma(struct ghci_device *gdev, size_t size,
					  u32 flags)
{
	struct ghci_bo *bo;
	int ret;

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	mutex_init(&bo->lock);
	bo->flags = flags;
	bo->is_dma = true;
	bo->base.base.funcs = &ghci_gem_dma_funcs;

	ret = drm_gem_object_init(&gdev->drm, &bo->base.base, size);
	if (ret) {
		mutex_destroy(&bo->lock);
		kfree(bo);
		return ERR_PTR(ret);
	}

	bo->dma_vaddr = dma_alloc_coherent(gdev->drm.dev, size, &bo->dma_addr,
					   GFP_KERNEL | __GFP_NOWARN);
	if (!bo->dma_vaddr) {
		mutex_destroy(&bo->lock);
		drm_gem_object_release(&bo->base.base);
		kfree(bo);
		return ERR_PTR(-ENOMEM);
	}

	bo->gpu_addr = bo->dma_addr;
	bo->gpu_mapped = true;

	if (!ghci_has_walker(gdev) &&
	    !ghci_flat_span_valid(gdev, bo->gpu_addr, size, false)) {
		drm_gem_object_put(&bo->base.base);
		return ERR_PTR(-ERANGE);
	}

	return bo;
}

struct ghci_bo *ghci_bo_create(struct ghci_device *gdev, size_t size,
			       u32 flags)
{
	struct drm_gem_shmem_object *shmem;
	struct ghci_bo *bo;
	size_t aligned_size = PAGE_ALIGN(size);
	u64 addr;
	int ret;

	if (flags & DRM_GHCI_BO_LOCAL)
		return ghci_bo_create_vram(gdev, aligned_size, flags);

	/*
	 * Platform devices need not snoop CPU caches, and hosts without a
	 * system IOMMU would bounce shmem pages above DMA_BIT_MASK(dma_bits).
	 * Allocate coherent DMA memory directly in both cases.
	 */
	if (dev_is_platform(gdev->dev) ||
	    (!device_iommu_mapped(gdev->dev) &&
	     (gdev->host_limit != 0 || gdev->dma_bits < 64u)))
		return ghci_bo_create_dma(gdev, aligned_size, flags);

	shmem = drm_gem_shmem_create(&gdev->drm, aligned_size);
	if (IS_ERR(shmem))
		return ERR_CAST(shmem);

	bo = to_ghci_bo(&shmem->base);
	bo->flags = flags;

	/*
	 * Flat objects (and scanout objects, which bypass the GPU MMU) need a
	 * single contiguous DMA run.  Try shmem first (works under an IOMMU or
	 * for single-page buffers), and fall back to coherent DMA allocation
	 * when scattered pages cannot form a contiguous bus run.
	 */
	if (!ghci_has_walker(gdev) || (flags & DRM_GHCI_BO_SCANOUT)) {
		if (!ghci_has_walker(gdev))
			ret = ghci_bo_gpu_addr(gdev, bo, &addr);
		else
			ret = ghci_bo_scanout_addr(gdev, bo, &addr);
		if (ret == -ENOSPC || ret == -ERANGE) {
			drm_gem_object_put(&shmem->base);
			return ghci_bo_create_dma(gdev, aligned_size, flags);
		}
		if (ret) {
			drm_gem_object_put(&shmem->base);
			return ERR_PTR(ret);
		}
	}

	return bo;
}

static int ghci_sgt_contiguous_addr(struct sg_table *sgt, size_t size,
				    u64 *addr)
{
	struct scatterlist *sg;
	dma_addr_t start = 0;
	u64 run = 0;
	unsigned int i;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		if (i == 0)
			start = sg_dma_address(sg);
		else if (sg_dma_address(sg) != start + run)
			break;
		run += sg_dma_len(sg);
	}

	if (run < size)
		return -ENOSPC;

	*addr = start;
	return 0;
}

/*
 * The bus address of byte 0 of a flat-model object, mapping and pinning
 * its pages the first time.  The pages stay mapped until the object is
 * freed, so the address stays valid for every job that lists the object.
 */
int ghci_bo_gpu_addr(struct ghci_device *gdev, struct ghci_bo *bo, u64 *addr)
{
	struct drm_gem_object *obj = &bo->base.base;
	struct sg_table *sgt;
	u64 start = 0;
	int ret = 0;

	if (ghci_has_walker(gdev))
		return -EOPNOTSUPP;

	mutex_lock(&bo->lock);
	if (bo->gpu_mapped) {
		*addr = bo->gpu_addr;
		goto out;
	}

	if (bo->is_vram) {
		bo->gpu_addr = bo->vram_node.start;
		bo->gpu_mapped = true;
		*addr = bo->gpu_addr;
		goto out;
	}

	if (bo->is_dma) {
		if (!ghci_flat_span_valid(gdev, bo->dma_addr, obj->size, false)) {
			ret = -ERANGE;
			goto out;
		}
		bo->gpu_addr = bo->dma_addr;
		bo->gpu_mapped = true;
		*addr = bo->gpu_addr;
		goto out;
	}

	sgt = drm_gem_shmem_get_pages_sgt(&bo->base);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto out;
	}

	ret = ghci_sgt_contiguous_addr(sgt, obj->size, &start);
	if (ret) {
		drm_dbg_driver(&gdev->drm,
			       "object of %zu bytes is not one run of bus addresses\n",
			       obj->size);
		goto out;
	}

	if (!ghci_flat_span_valid(gdev, start, obj->size, false)) {
		ret = -ERANGE;
		goto out;
	}

	bo->gpu_addr = start;
	bo->gpu_mapped = true;
	*addr = start;

out:
	mutex_unlock(&bo->lock);

	return ret;
}

/*
 * Display scanout addresses bypass the GPU MMU and must be a single contiguous
 * 64-byte-aligned physical address within PA_BITS, strictly in host memory
 * [0, H_PA) \ VRAM or usable local VRAM outside MEM_FW_VRAM (§13.2).
 */
int ghci_bo_scanout_addr(struct ghci_device *gdev, struct ghci_bo *bo, u64 *pa)
{
	struct drm_gem_object *obj = &bo->base.base;
	struct sg_table *sgt;
	u64 start = 0;
	u64 end;
	u64 pa_limit = 1ULL << gdev->pa_bits;
	int ret = 0;

	mutex_lock(&bo->lock);
	if (bo->is_vram) {
		start = bo->vram_node.start;
	} else if (bo->is_dma) {
		start = bo->dma_addr;
	} else if (bo->gpu_mapped) {
		start = bo->gpu_addr;
	} else {
		sgt = drm_gem_shmem_get_pages_sgt(&bo->base);
		if (IS_ERR(sgt)) {
			ret = PTR_ERR(sgt);
			goto out;
		}
		ret = ghci_sgt_contiguous_addr(sgt, obj->size, &start);
		if (ret)
			goto out;
	}

	if (!IS_ALIGNED(start, 64u) ||
	    check_add_overflow(start, (u64)obj->size, &end) ||
	    end > pa_limit) {
		ret = -ERANGE;
		goto out;
	}

	if (bo->is_vram) {
		if (start < gdev->local_base ||
		    end > gdev->local_base + gdev->local_size ||
		    (gdev->fw_local_size &&
		     start < gdev->fw_local_base + gdev->fw_local_size &&
		     end > gdev->fw_local_base)) {
			ret = -ERANGE;
			goto out;
		}
	} else {
		if ((gdev->host_limit && end > gdev->host_limit) ||
		    (gdev->local_size &&
		     start < gdev->local_base + gdev->local_size &&
		     end > gdev->local_base)) {
			ret = -ERANGE;
			goto out;
		}
	}

	*pa = start;

out:
	mutex_unlock(&bo->lock);
	return ret;
}

int ghci_bo_get_sgt(struct ghci_device *gdev, struct ghci_bo *bo,
		    struct sg_table **out_sgt)
{
	struct sg_table *sgt;
	int ret = 0;

	mutex_lock(&bo->lock);
	if (bo->is_dma || bo->is_vram) {
		if (!bo->dma_sgt) {
			sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
			if (!sgt) {
				ret = -ENOMEM;
				goto out;
			}
			ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
			if (ret) {
				kfree(sgt);
				goto out;
			}
			sg_dma_address(sgt->sgl) = bo->is_vram ?
						   bo->vram_node.start :
						   bo->dma_addr;
			sg_dma_len(sgt->sgl) = bo->base.base.size;
			sgt->nents = 1;
			bo->dma_sgt = sgt;
		}
		*out_sgt = bo->dma_sgt;
		goto out;
	}

	sgt = drm_gem_shmem_get_pages_sgt(&bo->base);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto out;
	}

	/* verify every mapped DMA segment lies below host_limit. */
	if (gdev->host_limit) {
		struct scatterlist *sg;
		unsigned int i;

		for_each_sgtable_dma_sg(sgt, sg, i) {
			u64 a = sg_dma_address(sg);
			u64 l = sg_dma_len(sg);
			u64 e;

			if (check_add_overflow(a, l, &e) ||
			    e > gdev->host_limit) {
				ret = -ERANGE;
				goto out;
			}
		}
	}

	*out_sgt = sgt;

out:
	mutex_unlock(&bo->lock);
	return ret;
}

/* Creates a 64-byte-pitch contiguous scanout dumb buffer in host memory. */
int ghci_dumb_create(struct drm_file *file, struct drm_device *drm,
		     struct drm_mode_create_dumb *args)
{
	struct ghci_device *gdev;
	struct ghci_bo *bo;
	u64 cpp;
	u64 row_bytes;
	u64 pitch;
	u64 size;
	int ret;

	gdev = to_ghci(drm);

	if (args->width == 0u || args->height == 0u || args->bpp == 0u)
		return -EINVAL;

	cpp = DIV_ROUND_UP_ULL((u64)args->bpp, 8ULL);
	if (check_mul_overflow((u64)args->width, cpp, &row_bytes))
		return -EINVAL;
	if (check_add_overflow(row_bytes, (u64)(GHCI_SCAN_ALIGN - 1u), &pitch))
		return -EINVAL;
	pitch = round_down(pitch, (u64)GHCI_SCAN_ALIGN);
	if (pitch == 0u || pitch > U32_MAX)
		return -EINVAL;
	if (check_mul_overflow(pitch, (u64)args->height, &size) ||
	    size == 0u || size > SIZE_MAX)
		return -EINVAL;

	bo = ghci_bo_create(gdev, (size_t)size, DRM_GHCI_BO_SCANOUT);
	if (IS_ERR(bo)) {
		if (PTR_ERR(bo) == -ENOMEM && !device_iommu_mapped(gdev->dev))
			drm_warn_once(drm,
				      "contiguous scanout buffer (%llu bytes) failed without IOMMU; enable IOMMU for large modes\n",
				      (unsigned long long)size);
		return PTR_ERR(bo);
	}

	ret = drm_gem_handle_create(file, &bo->base.base, &args->handle);
	if (ret == 0) {
		args->pitch = (u32)pitch;
		args->size = bo->base.base.size;
	}
	drm_gem_object_put(&bo->base.base);
	return ret;
}
