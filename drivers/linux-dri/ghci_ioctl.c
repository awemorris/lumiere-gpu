// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_ioctl.c: the ioctls of include/uapi/drm/ghci_drm.h.
 */

#include <linux/capability.h>
#include <linux/dma-fence-chain.h>
#include <linux/dma-resv.h>
#include <linux/ktime.h>
#include <linux/overflow.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_drv.h>
#include <drm/drm_exec.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>
#include <drm/drm_utils.h>

#include "ghci_drv.h"

/* The most VMs one file may hold. */
#define GHCI_VMS_PER_FILE	64u

/* Reasonable caps on user-supplied obj arrays per ioctl. */
#define GHCI_MAX_SUBMIT_BOS	4096u
#define GHCI_MAX_BIND_OPS	4096u
#define GHCI_MAX_SYNCS		1024u

static int ghci_copy_obj_array(const struct drm_ghci_obj_array *arr,
			       size_t elem_size, u32 max_count,
			       void **out_buf)
{
	const char __user *uptr;
	char *kbuf;
	u32 i;

	if (!arr->count) {
		*out_buf = NULL;
		return 0;
	}

	if (arr->count > max_count || arr->stride < elem_size ||
	    arr->stride > PAGE_SIZE)
		return -EINVAL;

	kbuf = kvmalloc_array(arr->count, elem_size, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	uptr = u64_to_user_ptr(arr->array);
	if (arr->stride == elem_size) {
		if (copy_from_user(kbuf, uptr, (size_t)arr->count * elem_size)) {
			kvfree(kbuf);
			return -EFAULT;
		}
		*out_buf = kbuf;
		return 0;
	}

	for (i = 0; i < arr->count; i++) {
		u8 tail[64];
		size_t rem = arr->stride - elem_size;
		size_t off = elem_size;

		if (copy_from_user(kbuf + (size_t)i * elem_size,
				   uptr + (size_t)i * arr->stride, elem_size)) {
			kvfree(kbuf);
			return -EFAULT;
		}

		while (rem) {
			size_t chunk = min(rem, sizeof(tail));

			if (copy_from_user(tail,
					   uptr + (size_t)i * arr->stride + off,
					   chunk)) {
				kvfree(kbuf);
				return -EFAULT;
			}
			if (memchr_inv(tail, 0, chunk)) {
				kvfree(kbuf);
				return -EINVAL;
			}
			off += chunk;
			rem -= chunk;
		}
	}

	*out_buf = kbuf;
	return 0;
}

static int ghci_ioctl_dev_query(struct drm_device *drm, void *data,
				struct drm_file *file)
{
	struct ghci_device *gdev = to_ghci(drm);
	struct drm_ghci_dev_query *q = data;
	struct drm_ghci_dev_info info;
	const void *src;
	u32 size;

	switch (q->type) {
	case DRM_GHCI_DEV_QUERY_INFO:
		info = (struct drm_ghci_dev_info) {
			.ghci_version = gdev->version,
			.boot_caps = gdev->boot_caps,
			.device_caps = ghci_caps_word(gdev,
						      GHCI_CAPS_WORD_DEVICE_CAPS),
			.ext_cap_feature =
				ghci_caps_word(gdev,
					       GHCI_CAPS_WORD_EXT_CAP_FEATURE),
			.address_mode = ghci_has_walker(gdev) ?
						DRM_GHCI_ADDRESS_MMU :
						DRM_GHCI_ADDRESS_FLAT,
			.protection = ghci_protection(gdev),
			.pci_vendor = gdev->pdev->vendor,
			.pci_device = gdev->pdev->device,
			.flags = (gdev->polled ? 0 : DRM_GHCI_DEV_INFO_IRQ) |
				 (gdev->has_display ?
					  DRM_GHCI_DEV_INFO_DISPLAY : 0),
			.caps_bytes = gdev->caps_bytes ? gdev->caps_bytes :
				      GHCI_CAPS_MAX_BUF_BYTES,
			.gclk_hz = ghci_caps_word(gdev, GHCI_CAPS_WORD_GCLK_HZ),
			.max_chunks = GHCI_MAX_CHUNKS,
			.max_chunk_dwords = GHCI_MAX_CHUNK_DWORDS,
			.va_start = gdev->va_start,
			.va_end = gdev->va_end,
			.host_limit = gdev->host_limit,
			.local_base = gdev->local_base,
			.local_size = gdev->local_size,
			.ext_cap_feature2 = gdev->ext_cap_feature2,
			.caps_dwords = gdev->caps_dwords ? gdev->caps_dwords :
				       GHCI_CAPS_MAX_DWORDS,
			.fw_local_base = gdev->fw_local_base,
			.fw_local_size = gdev->fw_local_size,
			.timestamp_hz = ghci_caps_word(gdev,
						       GHCI_CAPS_WORD_TIMESTAMP_HZ),
		};
		src = &info;
		size = sizeof(info);
		break;
	case DRM_GHCI_DEV_QUERY_CAPS:
		src = gdev->caps;
		size = gdev->caps_bytes ? gdev->caps_bytes : sizeof(gdev->caps);
		break;
	default:
		return -EINVAL;
	}

	if (q->size &&
	    copy_to_user(u64_to_user_ptr(q->pointer), src, min(q->size, size)))
		return -EFAULT;

	q->size = size;

	return 0;
}

static int ghci_ioctl_bo_create(struct drm_device *drm, void *data,
				struct drm_file *file)
{
	struct ghci_device *gdev = to_ghci(drm);
	struct drm_ghci_bo_create *args = data;
	struct ghci_bo *bo;
	u64 addr = 0;
	int ret;

	if (!args->size || args->size > SIZE_MAX - PAGE_SIZE + 1 ||
	    (args->flags & ~DRM_GHCI_BO_FLAGS))
		return -EINVAL;

	bo = ghci_bo_create(gdev, args->size, args->flags);
	if (IS_ERR(bo))
		return PTR_ERR(bo);

	if (!ghci_has_walker(gdev)) {
		ret = ghci_bo_gpu_addr(gdev, bo, &addr);
		if (ret)
			goto out;
	}

	ret = drm_gem_handle_create(file, &bo->base.base, &args->handle);
	if (!ret)
		args->gpu_addr = addr;

out:
	/* The handle holds the object now, or nothing does. */
	drm_gem_object_put(&bo->base.base);

	return ret;
}

static int ghci_ioctl_bo_mmap_offset(struct drm_device *drm, void *data,
				     struct drm_file *file)
{
	struct drm_ghci_bo_mmap_offset *args = data;
	struct drm_gem_object *obj;
	int ret;

	if (args->pad)
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	if (to_ghci_bo(obj)->flags & DRM_GHCI_BO_NO_MMAP) {
		ret = -EPERM;
		goto out;
	}

	ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);

out:
	drm_gem_object_put(obj);

	return ret;
}

static int ghci_ioctl_bo_info(struct drm_device *drm, void *data,
			      struct drm_file *file)
{
	struct ghci_device *gdev = to_ghci(drm);
	struct drm_ghci_bo_info *args = data;
	struct drm_gem_object *obj;
	u64 addr = 0;
	int ret = 0;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	if (!ghci_has_walker(gdev))
		ret = ghci_bo_gpu_addr(gdev, to_ghci_bo(obj), &addr);

	if (!ret) {
		args->flags = to_ghci_bo(obj)->flags;
		args->size = obj->size;
		args->gpu_addr = addr;
	}

	drm_gem_object_put(obj);

	return ret;
}

static int ghci_ioctl_bo_wait(struct drm_device *drm, void *data,
			      struct drm_file *file)
{
	struct drm_ghci_bo_wait *args = data;
	struct drm_gem_object *obj;
	unsigned long timeout;
	long ret;

	if (args->flags & ~DRM_GHCI_BO_WAIT_WRITE)
		return -EINVAL;

	timeout = drm_timeout_abs_to_jiffies(args->timeout_ns);

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	ret = dma_resv_wait_timeout(obj->resv,
				    (args->flags & DRM_GHCI_BO_WAIT_WRITE) ?
					    DMA_RESV_USAGE_WRITE :
					    DMA_RESV_USAGE_READ,
				    true, timeout);

	drm_gem_object_put(obj);
	if (ret == 0)
		return (timeout || args->timeout_ns > 0) ? -ETIMEDOUT : -EBUSY;

	return ret < 0 ? ret : 0;
}

static int ghci_ioctl_vm_create(struct drm_device *drm, void *data,
				struct drm_file *file)
{
	struct ghci_file *gfile = file->driver_priv;
	struct drm_ghci_vm_create *args = data;
	struct ghci_vm *vm;
	u32 id;
	int idx;
	int ret;

	if (args->flags & ~DRM_GHCI_VM_CREATE_PROTECTED)
		return -EINVAL;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;

	vm = ghci_vm_create(gfile, args->flags, &ret);
	if (!vm)
		goto out_exit;

	ret = xa_alloc(&gfile->vms, &id, vm, XA_LIMIT(1, GHCI_VMS_PER_FILE),
		       GFP_KERNEL);
	if (ret) {
		ghci_vm_close(vm);
		ret = ret == -EBUSY ? -ENOSPC : ret;
		goto out_exit;
	}

	vm->id = id;
	args->vm_id = id;

out_exit:
	drm_dev_exit(idx);
	return ret;
}

static int ghci_ioctl_vm_destroy(struct drm_device *drm, void *data,
				 struct drm_file *file)
{
	struct ghci_file *gfile = file->driver_priv;
	struct drm_ghci_vm_destroy *args = data;
	struct ghci_vm *vm;

	if (args->pad)
		return -EINVAL;

	vm = xa_erase(&gfile->vms, args->vm_id);
	if (!vm)
		return -ENOENT;

	ghci_vm_close(vm);

	return 0;
}

static int ghci_ioctl_vm_get_state(struct drm_device *drm, void *data,
				   struct drm_file *file)
{
	struct ghci_file *gfile = file->driver_priv;
	struct drm_ghci_vm_get_state *args = data;
	struct ghci_vm *vm;

	xa_lock(&gfile->vms);
	vm = xa_load(&gfile->vms, args->vm_id);
	if (vm)
		args->state = READ_ONCE(vm->state);
	xa_unlock(&gfile->vms);

	return vm ? 0 : -ENOENT;
}

struct ghci_out_sync {
	struct drm_syncobj *syncobj;
	struct dma_fence_chain *chain;
	u64 point;
};

static int ghci_prepare_syncs(struct drm_file *file,
			      struct ghci_job *job,
			      const struct drm_ghci_sync *in_syncs, u32 n_in,
			      const struct drm_ghci_sync *out_syncs, u32 n_out,
			      struct ghci_out_sync **out_resolved)
{
	struct ghci_out_sync *resolved = NULL;
	u32 i;
	int ret;

	for (i = 0; i < n_in; i++) {
		struct dma_fence *fence;

		if (in_syncs[i].flags)
			return -EINVAL;

		ret = drm_syncobj_find_fence(file, in_syncs[i].handle,
					     in_syncs[i].point, 0, &fence);
		if (ret)
			return ret;

		ret = drm_sched_job_add_dependency(&job->base, fence);
		if (ret) {
			dma_fence_put(fence);
			return ret;
		}
	}

	if (!n_out) {
		*out_resolved = NULL;
		return 0;
	}

	resolved = kcalloc(n_out, sizeof(*resolved), GFP_KERNEL);
	if (!resolved)
		return -ENOMEM;

	for (i = 0; i < n_out; i++) {
		if (out_syncs[i].flags) {
			ret = -EINVAL;
			goto err;
		}

		resolved[i].syncobj = drm_syncobj_find(file,
						       out_syncs[i].handle);
		if (!resolved[i].syncobj) {
			ret = -ENOENT;
			goto err;
		}
		resolved[i].point = out_syncs[i].point;
		if (resolved[i].point) {
			resolved[i].chain = dma_fence_chain_alloc();
			if (!resolved[i].chain) {
				ret = -ENOMEM;
				goto err;
			}
		}
	}

	*out_resolved = resolved;
	return 0;

err:
	for (i = 0; i < n_out; i++) {
		if (resolved[i].chain)
			dma_fence_chain_free(resolved[i].chain);
		if (resolved[i].syncobj)
			drm_syncobj_put(resolved[i].syncobj);
	}
	kfree(resolved);
	return ret;
}

static void ghci_publish_out_syncs(struct ghci_out_sync *resolved, u32 n_out,
				   struct dma_fence *fence)
{
	u32 i;

	if (!resolved)
		return;

	for (i = 0; i < n_out; i++) {
		if (resolved[i].point) {
			drm_syncobj_add_point(resolved[i].syncobj,
					      resolved[i].chain,
					      fence, resolved[i].point);
		} else {
			drm_syncobj_replace_fence(resolved[i].syncobj, fence);
		}
		drm_syncobj_put(resolved[i].syncobj);
	}
	kfree(resolved);
}

static void ghci_free_out_syncs(struct ghci_out_sync *resolved, u32 n_out)
{
	u32 i;

	if (!resolved)
		return;

	for (i = 0; i < n_out; i++) {
		if (resolved[i].chain)
			dma_fence_chain_free(resolved[i].chain);
		if (resolved[i].syncobj)
			drm_syncobj_put(resolved[i].syncobj);
	}
	kfree(resolved);
}

static struct ghci_vm *ghci_lookup_vm(struct ghci_file *gfile, u32 vm_id)
{
	struct ghci_vm *vm;

	xa_lock(&gfile->vms);
	vm = ghci_vm_get(xa_load(&gfile->vms, vm_id));
	xa_unlock(&gfile->vms);

	return vm;
}

static int ghci_ioctl_vm_bind(struct drm_device *drm, void *data,
			      struct drm_file *file)
{
	struct ghci_device *gdev = to_ghci(drm);
	struct ghci_file *gfile = file->driver_priv;
	struct drm_ghci_vm_bind *args = data;
	struct drm_ghci_vm_bind_op *ops = NULL;
	struct drm_ghci_sync *in_syncs = NULL, *out_syncs = NULL;
	struct ghci_out_sync *resolved_out = NULL;
	struct dma_fence *finished = NULL;
	struct ghci_vm *vm;
	struct ghci_job *job = NULL;
	int idx;
	int ret;

	/*
	 * Flat-physical and flat-physical + local-VRAM devices (CAP_MMU == 0
	 * && CAP_PROT == 0) have no hardware sessions and never emit CMD_VM_MAP
	 * (§11.2, §11.6).
	 */
	if (!ghci_has_sessions(gdev))
		return -EOPNOTSUPP;

	if (args->flags & ~DRM_GHCI_VM_BIND_ASYNC)
		return -EINVAL;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;

	vm = ghci_lookup_vm(gfile, args->vm_id);
	if (!vm) {
		ret = -ENOENT;
		goto out_exit;
	}

	if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
		ret = -EIO;
		goto out_vm;
	}

	ret = ghci_copy_obj_array(&args->ops, sizeof(*ops), GHCI_MAX_BIND_OPS,
				  (void **)&ops);
	if (ret)
		goto out_vm;

	ret = ghci_copy_obj_array(&args->in_syncs, sizeof(*in_syncs),
				  GHCI_MAX_SYNCS, (void **)&in_syncs);
	if (ret)
		goto out_ops;

	ret = ghci_copy_obj_array(&args->out_syncs, sizeof(*out_syncs),
				  GHCI_MAX_SYNCS, (void **)&out_syncs);
	if (ret)
		goto out_in;

	job = ghci_job_alloc(vm, file, GHCI_JOB_VM_BIND);
	if (IS_ERR(job)) {
		ret = PTR_ERR(job);
		job = NULL;
		goto out_out;
	}

	ret = ghci_vm_bind_prepare(vm, file, ops, args->ops.count, job);
	if (ret)
		goto out_job;

	ret = ghci_prepare_syncs(file, job,
				 in_syncs, args->in_syncs.count,
				 out_syncs, args->out_syncs.count,
				 &resolved_out);
	if (ret)
		goto out_job;

	/* L-10: serialize VM_BIND commit/arm/push against VM_DESTROY. */
	mutex_lock(&vm->submit_lock);
	if (vm->destroyed || vm->entity_destroyed) {
		mutex_unlock(&vm->submit_lock);
		ret = -ENOENT;
		goto out_job;
	}
	if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
		mutex_unlock(&vm->submit_lock);
		ret = -EIO;
		goto out_job;
	}

	/* Point of no return: apply VMA tree changes and submit. */
	ghci_vm_bind_commit(vm, ops, args->ops.count, job);

	drm_sched_job_arm(&job->base);
	finished = dma_fence_get(&job->base.s_fence->finished);
	ghci_publish_out_syncs(resolved_out, args->out_syncs.count, finished);
	resolved_out = NULL;

	drm_sched_entity_push_job(&job->base);
	job = NULL;
	mutex_unlock(&vm->submit_lock);

	ret = 0;
	if (!(args->flags & DRM_GHCI_VM_BIND_ASYNC)) {
		long wret = dma_fence_wait(finished, true);

		if (wret < 0) {
			ret = wret;
		} else {
			{
				bool faulted = false;

				mutex_lock(&gdev->reset_lock);
				{
					u32 fi = ghci_read(gdev, GHCI_REG_FAULT_INFO);

					if (GHCI_FAULT_KIND(fi) != GHCI_FAULT_KIND_NONE)
						faulted = true;
					else if (gdev->fault_ring) {
						u32 slot = (u32)((gdev->fault_seq - 1) %
								 GHCI_FAULT_RING_ENTRIES);
						u64 seq = le64_to_cpu(READ_ONCE(
							gdev->fault_ring[slot].seq));

						if (seq == gdev->fault_seq)
							faulted = true;
					}
				}
				mutex_unlock(&gdev->reset_lock);
				if (faulted ||
				    (ghci_has_walker(gdev) && vm->session_id &&
				     READ_ONCE(vm->session_closed)) ||
				    READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
					ghci_sched_queue_fault(gdev);
					flush_work(&gdev->fault_work);
				}
			}

			if (finished->error)
				ret = finished->error;
			else if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE)
				ret = -ENOMEM;
		}
	}

	dma_fence_put(finished);

out_job:
	ghci_free_out_syncs(resolved_out, args->out_syncs.count);
	ghci_job_free_partial(job);
out_out:
	kvfree(out_syncs);
out_in:
	kvfree(in_syncs);
out_ops:
	kvfree(ops);
out_vm:
	ghci_vm_put(vm);
out_exit:
	drm_dev_exit(idx);
	return ret;
}

static bool ghci_flat_opcode_allowed(const struct ghci_device *gdev, u32 hdr)
{
	u32 op = GHCI_HEADER_OPCODE(hdr);
	u32 flags = GHCI_HEADER_FLAGS(hdr);
	u32 dev_caps = ghci_caps_word(gdev, GHCI_CAP_WORD_DEVICE_CAPS);

	switch (op) {
	case 0x00u: /* CMD_NOP */
	case GHCI_CMD_BIND_PIPELINE:
	case GHCI_CMD_BIND_VERTEX_BUFFERS:
	case GHCI_CMD_BIND_INDEX_BUFFER:
	case GHCI_CMD_BIND_DESCRIPTOR_TABLE:
	case GHCI_CMD_SET_VIEWPORT:
	case GHCI_CMD_SET_SCISSOR:
	case GHCI_CMD_SET_DYNAMIC_STATE:
	case GHCI_CMD_DRAW:
	case GHCI_CMD_DRAW_INDEXED:
	case GHCI_CMD_BEGIN_RENDER_PASS:
	case GHCI_CMD_END_RENDER_PASS:
	case GHCI_CMD_LOAD_CONST:
	case GHCI_CMD_DISPATCH:
	case GHCI_CMD_BARRIER:
	case GHCI_CMD_BEGIN_QUERY:
	case GHCI_CMD_END_QUERY:
	case GHCI_CMD_WRITE_MEM:
		return true;
	case GHCI_CMD_DISPATCH_BASE:
		return ghci_is_v11(gdev) && GHCI_DEV_CAP_NUM_SU(dev_caps) > 0;
	case GHCI_CMD_BARRIER2:
		return ghci_is_v11(gdev) &&
		       !!(gdev->ext_cap_feature2 & GHCI_CAP2_SYNC2);
	case GHCI_CMD_DRAW_INDIRECT:
		if (!(dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW))
			return false;
		if ((flags & GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER) &&
		    !(gdev->ext_cap_feature2 & GHCI_CAP2_DRAW_INDIRECT_COUNT))
			return false;
		return true;
	case GHCI_CMD_DISPATCH_INDIRECT:
		return !!(dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW);
	case GHCI_CMD_DRAW_MESH_TASKS:
		return !!(dev_caps & GHCI_DEV_CAP_MESH_SHADER);
	case GHCI_CMD_COPY_BUFFER:
	case GHCI_CMD_COPY_IMAGE:
	case GHCI_CMD_BLIT:
	case GHCI_CMD_FILL_BUFFER:
	case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
	case GHCI_CMD_COPY_IMAGE_TO_BUFFER:
		/* CP firmware emulates these in SW when GHCI_DEV_CAP_BLT == 0. */
		return true;
	case GHCI_CMD_RESOLVE_IMAGE:
		return !!(dev_caps & GHCI_DEV_CAP_MSAA);
	case GHCI_CMD_WRITE_TIMESTAMP:
		/* flags[0] == 1 writes host physical DMA directly (primary only). */
		return flags == 0u;
	default:
		return false;
	}
}

static u32 ghci_fmt_block_height(u8 fmt)
{
	/* BC1..BC7 (0x80..0x8F) and ETC2/EAC (0x90..0x99) are 4x4 blocks. */
	if ((fmt >= 0x80u && fmt <= 0x8Fu) || (fmt >= 0x90u && fmt <= 0x99u))
		return 4u;
	/* ASTC 2D LDR/sRGB/HDR (0xA0..0xCD): block height per §8.5. */
	if (fmt >= 0xA0u && fmt <= 0xCDu) {
		static const u8 astc_bh[14] = {
			4, 4, 5, 5, 5, 6, 5, 6, 8, 5, 6, 8, 10, 12
		};
		u32 idx;

		if (fmt <= 0xADu)
			idx = fmt - 0xA0u;
		else if (fmt <= 0xBBu)
			idx = fmt - 0xAEu;
		else if (fmt <= 0xC9u)
			idx = fmt - 0xBCu;
		else
			return 4u;
		if (idx < ARRAY_SIZE(astc_bh))
			return astc_bh[idx];
	}
	return 1u;
}

static int ghci_validate_primary_packets(const struct ghci_device *gdev,
					 const u32 *pkts, u32 dwords,
					 bool check_flat_spans)
{
	u32 dev_caps = ghci_caps_word(gdev, GHCI_CAP_WORD_DEVICE_CAPS);
	u32 max_vp = GHCI_FMT_LIMITS_MAX_VIEWPORTS(
			ghci_caps_word(gdev, GHCI_CAPS_WORD_FMT_LIMITS));
	u32 pos = 0;

	if (!max_vp)
		max_vp = 1u;

	while (pos < dwords) {
		u32 hdr = pkts[pos];
		u32 op = GHCI_HEADER_OPCODE(hdr);
		u32 flags = GHCI_HEADER_FLAGS(hdr);
		u32 len = GHCI_HEADER_DWORDS(hdr);

		if (!len || len > dwords - pos)
			return -EINVAL;
		if (!ghci_flat_opcode_allowed(gdev, hdr))
			return -EPERM;

		/*
		 * L-04: Validate exact packet length, reserved header flags,
		 * capability gates, and (in flat/PROT mode) every address
		 * span for EVERY whitelisted opcode so a client cannot cause
		 * a Session 0 framing fault or reach MEM_FW_VRAM / out-of-range
		 * addresses.
		 */
		switch (op) {
		case GHCI_CMD_NOP:
			if (flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_BIND_PIPELINE: {
			u64 va;

			if (len != 3u || flags != 0)
				return -EINVAL;
			va = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			if (va & 63u)
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_flat_span_valid(gdev, va, 256u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BIND_VERTEX_BUFFERS: {
			u32 first, count, b;

			if (flags != 0 || len < 2u)
				return -EINVAL;
			first = pkts[pos + 1] & 0xFFFFu;
			count = pkts[pos + 1] >> 16;
			if (first + count > 16u || len != 2u + 4u * count)
				return -EINVAL;
			for (b = 0; b < count; b++) {
				u64 va = ((u64)pkts[pos + 3 + 4 * b] << 32) |
					 pkts[pos + 2 + 4 * b];
				u32 sz = pkts[pos + 4 + 4 * b];
				u32 stride = pkts[pos + 5 + 4 * b];

				if (stride > 4095u &&
				    !(stride == 0xFFFFFFFFu && first + b < 4u))
					return -EINVAL;
				if (check_flat_spans && sz > 0 &&
				    !ghci_flat_span_valid(gdev, va, sz, true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_BIND_INDEX_BUFFER: {
			u64 va;
			u32 idx_type;

			if (len != 4u || flags != 0)
				return -EINVAL;
			va = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			idx_type = pkts[pos + 3] & 0xFFFFu;
			if ((pkts[pos + 3] >> 16) != 0 || idx_type > 1u)
				return -EINVAL;
			if (va & (idx_type ? 3u : 1u))
				return -EINVAL;
			if (check_flat_spans && va != 0 &&
			    !ghci_flat_span_valid(gdev, va,
						  idx_type ? 4u : 2u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BIND_DESCRIPTOR_TABLE: {
			u64 va;
			u32 set_idx, size_16b;
			bool is_samp = !!(flags & 4u);

			if (len != 4u || (flags & ~7u) != 0)
				return -EINVAL;
			va = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			set_idx = pkts[pos + 3] & 0xFFFFu;
			size_16b = pkts[pos + 3] >> 16;
			if (set_idx >= 8u)
				return -EINVAL;
			if (va & (is_samp ? 15u : 31u))
				return -EINVAL;
			if (va == 0 && size_16b != 0)
				return -EINVAL;
			if (check_flat_spans && va != 0) {
				u64 span = size_16b ? (u64)size_16b * 16u : 16u;

				if (!ghci_flat_span_valid(gdev, va, span, true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_SET_VIEWPORT: {
			u32 first = flags & 0xFu;
			u32 count = ((flags >> 4) & 0xFu) + 1u;
			bool set_cnt = !!(flags & (1u << 8));

			if (!ghci_is_v11(gdev) && flags != 0)
				return -EPERM;
			if ((flags & ~0x1FFu) != 0)
				return -EINVAL;
			if (len != 1u + 6u * count)
				return -EINVAL;
			if (first + count > max_vp || (set_cnt && first != 0))
				return -EINVAL;
			break;
		}
		case GHCI_CMD_SET_SCISSOR: {
			u32 first = flags & 0xFu;
			u32 count = ((flags >> 4) & 0xFu) + 1u;
			bool set_cnt = !!(flags & (1u << 8));

			if (!ghci_is_v11(gdev) && flags != 0)
				return -EPERM;
			if ((flags & ~0x1FFu) != 0)
				return -EINVAL;
			if (len != 1u + 4u * count)
				return -EINVAL;
			if (first + count > max_vp || (set_cnt && first != 0))
				return -EINVAL;
			break;
		}
		case GHCI_CMD_SET_DYNAMIC_STATE: {
			u32 state_id;

			if (len != 6u || flags != 0)
				return -EINVAL;
			state_id = pkts[pos + 1];
			if (!ghci_is_v11(gdev) &&
			    (state_id == GHCI_DYNAMIC_STATE_DEPTH_BOUNDS ||
			     (state_id >= GHCI_DYNAMIC_STATE_RASTER_EXT &&
			      state_id <= GHCI_DYNAMIC_STATE_YCBCR_TABLE)))
				return -EPERM;

			switch (state_id) {
			case 0x01u: /* DEPTH_BIAS */
			case 0x02u: /* BLEND_CONSTANTS */
			case 0x03u: /* STENCIL_PARAMS */
			case 0x04u: /* LINE_WIDTH */
				break;
			case GHCI_DYNAMIC_STATE_DEPTH_BOUNDS:
				if ((pkts[pos + 4] & ~0x103u) != 0 ||
				    pkts[pos + 5] != 0)
					return -EINVAL;
				if ((pkts[pos + 4] & 2u) &&
				    (pkts[pos + 4] & (1u << 8)) &&
				    !(gdev->ext_cap_feature2 &
				      GHCI_CAP2_DEPTH_BOUNDS))
					return -EPERM;
				break;
			case 0x07u ... 0x0Eu: /* BLEND_ATTACHMENT_0..7 */
				if (!(dev_caps & GHCI_DEV_CAP_MRT_BLEND))
					return -EPERM;
				break;
			case 0x10u: { /* BORDER_COLOR_TABLE */
				u64 va = ((u64)pkts[pos + 3] << 32) |
					 pkts[pos + 2];

				if ((va & 15u) || pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if (check_flat_spans && va != 0 &&
				    !ghci_flat_span_valid(gdev, va, 256u, true))
					return -ERANGE;
				break;
			}
			case GHCI_DYNAMIC_STATE_RASTER_EXT:
			case GHCI_DYNAMIC_STATE_DEPTH_EXT:
			case GHCI_DYNAMIC_STATE_STENCIL_EXT:
				if (pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				break;
			case GHCI_DYNAMIC_STATE_PRIMITIVE_EXT: {
				u32 mask = pkts[pos + 2];
				u32 val = pkts[pos + 3];
				u32 topo = val & 7u;
				u32 adj = (val >> 4) & 0xFu;

				if ((mask & ~3u) || pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if (mask & 1u) {
					if (adj != 0) {
						if (!(dev_caps & GHCI_DEV_CAP_GEOMETRY_SHADER))
							return -EPERM;
						if (topo != 0 || adj < 6u || adj > 9u)
							return -EINVAL;
					} else {
						if (topo == 6u)
							return -EINVAL;
						if (topo == 7u &&
						    !(dev_caps & GHCI_DEV_CAP_TESSELLATION))
							return -EPERM;
					}
				}
				break;
			}
			case GHCI_DYNAMIC_STATE_VERTEX_STRIDE:
				if ((pkts[pos + 2] & ~0xFu) ||
				    pkts[pos + 3] > 4095u ||
				    pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				break;
			case GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT: {
				u32 mask = pkts[pos + 2];
				u32 vpc = pkts[pos + 3] & 0xFFu;
				u32 scc = (pkts[pos + 3] >> 8) & 0xFFu;

				if ((mask & ~3u) || (pkts[pos + 3] >> 16) ||
				    pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if ((mask & 1u) && (vpc == 0 || vpc > max_vp))
					return -EINVAL;
				if ((mask & 2u) && (scc == 0 || scc > max_vp))
					return -EINVAL;
				break;
			}
			case GHCI_DYNAMIC_STATE_YCBCR_TABLE: {
				u64 va = ((u64)pkts[pos + 3] << 32) |
					 pkts[pos + 2];

				if (!(gdev->ext_cap_feature2 &
				      GHCI_CAP2_SAMPLER_YCBCR))
					return -EPERM;
				if ((va & 63u) || pkts[pos + 4] || pkts[pos + 5])
					return -EINVAL;
				if (check_flat_spans && va != 0 &&
				    !ghci_flat_span_valid(gdev, va, 1024u, true))
					return -ERANGE;
				break;
			}
			default:
				return -EINVAL;
			}
			break;
		}
		case GHCI_CMD_DRAW:
			if (len != 5u || flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_DRAW_INDEXED:
			if (len != 6u || flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_DRAW_INDIRECT: {
			bool indexed = !!(flags & 1u);
			bool has_cnt = !!(flags & GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER);
			u64 buf_va, start_va;
			u32 off, cnt, stride;

			if ((flags & ~3u) != 0)
				return -EINVAL;
			if (len != (has_cnt ? 8u : 7u))
				return -EINVAL;
			buf_va = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			off = pkts[pos + 3];
			cnt = pkts[pos + 4];
			stride = pkts[pos + 5];
			if (off & 3u)
				return -EINVAL;
			if (!has_cnt && pkts[pos + 6] != 0)
				return -EINVAL;
			if (cnt > 1u && ((stride & 3u) ||
					 stride < (indexed ? 20u : 16u)))
				return -EINVAL;
			if (has_cnt) {
				u64 cnt_va = ((u64)pkts[pos + 7] << 32) |
					     pkts[pos + 6];

				if (cnt_va & 3u)
					return -EINVAL;
				if (check_flat_spans &&
				    !ghci_flat_span_valid(gdev, cnt_va, 4u, true))
					return -ERANGE;
			}
			if (check_flat_spans && cnt > 0) {
				u64 elem = indexed ? 20u : 16u;
				u64 span = (cnt == 1u) ? elem :
					   ((u64)(cnt - 1u) * stride + elem);

				if (check_add_overflow(buf_va, (u64)off, &start_va) ||
				    !ghci_flat_span_valid(gdev, start_va, span, true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_DRAW_MESH_TASKS:
			if (len != 4u || flags != 0)
				return -EINVAL;
			if (pkts[pos + 1] > 65535u || pkts[pos + 2] > 65535u ||
			    pkts[pos + 3] > 65535u)
				return -EINVAL;
			break;
		case GHCI_CMD_BEGIN_RENDER_PASS: {
			u64 rp_va;

			if (len != 10u || flags != 0)
				return -EINVAL;
			rp_va = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			if ((rp_va & 63u) ||
			    (pkts[pos + 8] & ~(0x3FFu | (1u << 16))) ||
			    pkts[pos + 9] != 0)
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_flat_span_valid(gdev, rp_va, 256u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_END_RENDER_PASS:
			if (len != 1u || flags != 0)
				return -EINVAL;
			break;
		case GHCI_CMD_LOAD_CONST: {
			u32 off, cnt;

			if (len < 3u)
				return -EINVAL;
			off = pkts[pos + 1];
			cnt = pkts[pos + 2];
			if (len != 3u + cnt)
				return -EINVAL;
			if (flags & GHCI_LOAD_CONST_FLAG_INLINE_UBO) {
				if ((flags & ~GHCI_LOAD_CONST_FLAG_INLINE_UBO) ||
				    !ghci_is_v11(gdev) ||
				    !(gdev->ext_cap_feature2 &
				      GHCI_CAP2_INLINE_UNIFORM_BLOCK) ||
				    cnt == 0 || cnt > 64u)
					return -EPERM;
			} else if (flags != 0 || cnt == 0 || cnt > 32u) {
				return -EINVAL;
			}
			if ((u64)off + cnt > 512u)
				return -EINVAL;
			break;
		}
		case GHCI_CMD_DISPATCH_INDIRECT: {
			u64 buf_va, start_va;
			u32 off;

			if (len != 6u || flags != 0)
				return -EINVAL;
			buf_va = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			off = pkts[pos + 3];
			if ((off & 3u) || pkts[pos + 4] || pkts[pos + 5])
				return -EINVAL;
			if (check_flat_spans &&
			    (check_add_overflow(buf_va, (u64)off, &start_va) ||
			     !ghci_flat_span_valid(gdev, start_va, 12u, true)))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_DISPATCH_BASE: {
			u32 k;

			if (len != 7u || flags != 0)
				return -EINVAL;
			for (k = 0; k < 3u; k++) {
				u64 sum = (u64)pkts[pos + 1 + k] +
					  (u64)pkts[pos + 4 + k];
				if (sum > 65535u)
					return -EINVAL;
			}
			break;
		}
		case GHCI_CMD_DISPATCH:
			if (len != 4u || flags != 0)
				return -EINVAL;
			if (pkts[pos + 1] > 65535u || pkts[pos + 2] > 65535u ||
			    pkts[pos + 3] > 65535u)
				return -EINVAL;
			break;
		case GHCI_CMD_BARRIER:
			if (len != 4u || flags != 0)
				return -EINVAL;
			if ((pkts[pos + 1] & ~0x5FFu) ||
			    (pkts[pos + 2] & ~0x5FFu) ||
			    (pkts[pos + 3] & ~0xFFu))
				return -EINVAL;
			if (!ghci_is_v11(gdev) &&
			    (pkts[pos + 3] & GHCI_BARRIER_FLAG_INVAL_L2))
				return -EPERM;
			break;
		case GHCI_CMD_WRITE_TIMESTAMP: {
			u64 dst;

			if (len != 4u || flags != 0)
				return -EINVAL;
			dst = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			if ((dst & 7u) || pkts[pos + 3] > 2u)
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_flat_span_valid(gdev, dst, 8u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BEGIN_QUERY:
		case GHCI_CMD_END_QUERY: {
			u64 pool_va, slot_va;
			u32 qword, qidx, stride;

			if (len != 4u || flags != 0)
				return -EINVAL;
			pool_va = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			qword = pkts[pos + 3];
			if ((pool_va & 7u) || (qword >> 26) != 0)
				return -EINVAL;
			qidx = qword & 0xFFFFFFu;
			stride = (qword & (1u << 25)) ? 16u : 8u;
			if (check_flat_spans &&
			    (check_add_overflow(pool_va, (u64)qidx * stride,
						&slot_va) ||
			     !ghci_flat_span_valid(gdev, slot_va, stride, true)))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_BARRIER2: {
			u64 s_stage, d_stage, s_acc, d_acc;

			if (len != 10u || flags != 0)
				return -EINVAL;
			s_stage = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			d_stage = ((u64)pkts[pos + 4] << 32) | pkts[pos + 3];
			s_acc = ((u64)pkts[pos + 6] << 32) | pkts[pos + 5];
			d_acc = ((u64)pkts[pos + 8] << 32) | pkts[pos + 7];
			if ((s_stage & ~(0xFFFFFFULL & ~(1ULL << 9))) ||
			    (d_stage & ~(0xFFFFFFULL & ~(1ULL << 9))) ||
			    (s_acc & ~0x7FFFFULL) ||
			    (d_acc & ~0x7FFFFULL) ||
			    (pkts[pos + 9] & ~0x1FFu))
				return -EINVAL;
			break;
		}
		case GHCI_CMD_WRITE_MEM: {
			u32 stage = flags & 3u;
			bool w64 = !!(flags & 4u);
			bool flush = !!(flags & 8u);
			u64 dst;

			if (len != 5u || (flags & ~0xFu) || stage > 1u ||
			    (stage == 0u && flush))
				return -EINVAL;
			dst = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			if (dst & (w64 ? 7u : 3u))
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_flat_span_valid(gdev, dst,
						  w64 ? 8u : 4u, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_COPY_BUFFER: {
			u64 src, dst;
			u32 sz, cflags;

			if (len != 8u || flags != 0)
				return -EINVAL;
			src = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((u64)pkts[pos + 4] << 32) | pkts[pos + 3];
			sz = pkts[pos + 5];
			cflags = pkts[pos + 6];
			if (cflags & ~0xFu)
				return -EINVAL;

			/* 4-byte alignment required only when FILL_PATTERN == 1 (§7.3). */
			if (cflags & GHCI_COPY_BUFFER_FLAG_FILL_PATTERN) {
				if ((dst & 3u) || (sz & 3u))
					return -EINVAL;
			} else if (check_flat_spans) {
				if (!ghci_flat_span_valid(gdev, src, sz, true))
					return -ERANGE;
			}
			if (check_flat_spans &&
			    !ghci_flat_span_valid(gdev, dst, sz, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_COPY_IMAGE: {
			u64 src, dst;
			u32 spitch, dpitch, sy, dy, w, h, ff, bh;

			if (len != 11u || flags != 0)
				return -EINVAL;
			ff = pkts[pos + 10];
			if ((ff >> 14) != 0 || ((ff >> 10) & 3u) == 3u ||
			    ((ff >> 12) & 3u) == 3u)
				return -EINVAL;
			if (((ff >> 12) & 3u) != 0 &&
			    !(dev_caps & GHCI_DEV_CAP_MSAA))
				return -EPERM;
			src = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((u64)pkts[pos + 4] << 32) | pkts[pos + 3];
			spitch = pkts[pos + 5];
			dpitch = pkts[pos + 6];
			sy = pkts[pos + 7] >> 16;
			dy = pkts[pos + 8] >> 16;
			w = pkts[pos + 9] & 0xFFFFu;
			h = pkts[pos + 9] >> 16;
			bh = ghci_fmt_block_height(ff & 0xFFu);
			if (check_flat_spans && w && h) {
				u64 sspan = (u64)DIV_ROUND_UP(sy + h, bh) * spitch;
				u64 dspan = (u64)DIV_ROUND_UP(dy + h, bh) * dpitch;

				if (!ghci_flat_span_valid(gdev, src,
							  max_t(u64, sspan, 1u),
							  true) ||
				    !ghci_flat_span_valid(gdev, dst,
							  max_t(u64, dspan, 1u),
							  true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_BLIT: {
			u64 src, dst;
			u32 spitch, dpitch, sy, dy, ff, sbh, dbh;

			if (len != 12u || flags != 0)
				return -EINVAL;
			ff = pkts[pos + 11];
			if (ff >> 19)
				return -EINVAL;
			src = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((u64)pkts[pos + 4] << 32) | pkts[pos + 3];
			spitch = pkts[pos + 5];
			dpitch = pkts[pos + 6];
			sy = max(pkts[pos + 7] >> 16, pkts[pos + 8] >> 16);
			dy = max(pkts[pos + 9] >> 16, pkts[pos + 10] >> 16);
			sbh = ghci_fmt_block_height(ff & 0xFFu);
			dbh = ghci_fmt_block_height((ff >> 8) & 0xFFu);
			if (check_flat_spans) {
				u64 sspan = (u64)DIV_ROUND_UP(sy, sbh) * spitch;
				u64 dspan = (u64)DIV_ROUND_UP(dy, dbh) * dpitch;

				if (!ghci_flat_span_valid(gdev, src,
							  max_t(u64, sspan, 1u),
							  true) ||
				    !ghci_flat_span_valid(gdev, dst,
							  max_t(u64, dspan, 1u),
							  true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_FILL_BUFFER: {
			u64 dst;
			u32 sz;

			if (len != 5u || flags != 0)
				return -EINVAL;
			dst = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			sz = pkts[pos + 3];
			if ((dst & 3u) || (sz & 3u))
				return -EINVAL;
			if (check_flat_spans &&
			    !ghci_flat_span_valid(gdev, dst, sz, true))
				return -ERANGE;
			break;
		}
		case GHCI_CMD_RESOLVE_IMAGE: {
			u64 src, dst;
			u32 spitch, dpitch, sy, dy, w, h, params, samples;

			if (len != 11u || flags != 0)
				return -EINVAL;
			params = pkts[pos + 10];
			samples = (params >> 10) & 3u;
			if ((params >> 12) != 0 || samples == 0 || samples == 3u)
				return -EINVAL;
			src = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			dst = ((u64)pkts[pos + 4] << 32) | pkts[pos + 3];
			spitch = pkts[pos + 5];
			dpitch = pkts[pos + 6];
			sy = pkts[pos + 7] >> 16;
			dy = pkts[pos + 8] >> 16;
			w = pkts[pos + 9] & 0xFFFFu;
			h = pkts[pos + 9] >> 16;
			if (check_flat_spans && w && h) {
				u64 sspan = (u64)(sy + h) * spitch;
				u64 dspan = (u64)(dy + h) * dpitch;

				if (!ghci_flat_span_valid(gdev, src,
							  max_t(u64, sspan, 1u),
							  true) ||
				    !ghci_flat_span_valid(gdev, dst,
							  max_t(u64, dspan, 1u),
							  true))
					return -ERANGE;
			}
			break;
		}
		case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
		case GHCI_CMD_COPY_IMAGE_TO_BUFFER: {
			u64 va1, va2;
			u32 p1, p2, iy, w, h, ff, bh;

			if (len != 10u || (flags & ~3u) != 0 || (flags & 3u) == 3u)
				return -EINVAL;
			ff = pkts[pos + 9];
			if (ff >> 9)
				return -EINVAL;
			va1 = ((u64)pkts[pos + 2] << 32) | pkts[pos + 1];
			va2 = ((u64)pkts[pos + 4] << 32) | pkts[pos + 3];
			p1 = pkts[pos + 5];
			p2 = pkts[pos + 6];
			iy = pkts[pos + 7] >> 16;
			w = pkts[pos + 8] & 0xFFFFu;
			h = pkts[pos + 8] >> 16;
			bh = ghci_fmt_block_height(ff & 0xFFu);
			if (check_flat_spans && w && h) {
				u64 span1, span2;

				if (op == GHCI_CMD_COPY_BUFFER_TO_IMAGE) {
					span1 = (u64)DIV_ROUND_UP(h, bh) * p1;
					span2 = (u64)DIV_ROUND_UP(iy + h, bh) * p2;
				} else {
					span1 = (u64)DIV_ROUND_UP(iy + h, bh) * p1;
					span2 = (u64)DIV_ROUND_UP(h, bh) * p2;
				}
				if (!ghci_flat_span_valid(gdev, va1,
							  max_t(u64, span1, 1u),
							  true) ||
				    !ghci_flat_span_valid(gdev, va2,
							  max_t(u64, span2, 1u),
							  true))
					return -ERANGE;
			}
			break;
		}
		default:
			return -EPERM;
		}

		pos += len;
	}

	return 0;
}

static int ghci_prepare_submit_chunks(struct ghci_device *gdev,
				      const struct drm_ghci_submit_chunk *in,
				      u32 count, struct ghci_job *job)
{
	struct ghci_submit_chunk *chunks;
	u32 i;
	int ret;

	if (!count)
		return 0;

	chunks = kcalloc(count, sizeof(*chunks), GFP_KERNEL);
	if (!chunks)
		return -ENOMEM;

	job->chunks = chunks;
	job->num_chunks = count;

	for (i = 0; i < count; i++) {
		if (in[i].flags || !in[i].dwords ||
		    in[i].dwords > GHCI_MAX_CHUNK_DWORDS)
			return -EINVAL;

		chunks[i].addr = in[i].addr;
		chunks[i].dwords = in[i].dwords;

		if (ghci_use_secondary_ring(gdev)) {
			u64 end;
			u64 byte_len = (u64)in[i].dwords * sizeof(u32);

			if (!IS_ALIGNED(in[i].addr, 64) ||
			    check_add_overflow(in[i].addr, byte_len, &end) ||
			    in[i].addr < gdev->va_start ||
			    end > gdev->va_end)
				return -EINVAL;
		} else {
			u32 *kbuf = kvmalloc_array(in[i].dwords, sizeof(u32),
						   GFP_KERNEL);

			if (!kbuf)
				return -ENOMEM;

			if (copy_from_user(kbuf, u64_to_user_ptr(in[i].addr),
					   (size_t)in[i].dwords * sizeof(u32))) {
				kvfree(kbuf);
				return -EFAULT;
			}
			chunks[i].kbuf = kbuf;

			ret = ghci_validate_primary_packets(gdev, kbuf,
							    in[i].dwords,
							    !ghci_has_walker(gdev));
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int ghci_prepare_submit_bos(struct ghci_device *gdev,
				   struct drm_file *file,
				   const struct drm_ghci_submit_bo *in_bos,
				   u32 count, struct ghci_job *job,
				   bool **out_writes)
{
	struct drm_gem_object **objs;
	bool *writes;
	u32 unique = 0;
	u32 i, j;
	int ret;

	if (!count) {
		*out_writes = NULL;
		return 0;
	}

	objs = kcalloc(count, sizeof(*objs), GFP_KERNEL);
	writes = kcalloc(count, sizeof(*writes), GFP_KERNEL);
	if (!objs || !writes) {
		kfree(objs);
		kfree(writes);
		return -ENOMEM;
	}

	for (i = 0; i < count; i++) {
		struct drm_gem_object *obj;
		bool is_write;

		if (in_bos[i].flags & ~(DRM_GHCI_SUBMIT_BO_READ |
					DRM_GHCI_SUBMIT_BO_WRITE)) {
			ret = -EINVAL;
			goto err;
		}

		obj = drm_gem_object_lookup(file, in_bos[i].handle);
		if (!obj) {
			ret = -ENOENT;
			goto err;
		}

		if (!ghci_has_walker(gdev)) {
			u64 addr;

			ret = ghci_bo_gpu_addr(gdev, to_ghci_bo(obj), &addr);
			if (ret) {
				drm_gem_object_put(obj);
				goto err;
			}
		}

		is_write = !!(in_bos[i].flags & DRM_GHCI_SUBMIT_BO_WRITE);

		for (j = 0; j < unique; j++) {
			if (objs[j] == obj) {
				writes[j] |= is_write;
				drm_gem_object_put(obj);
				obj = NULL;
				break;
			}
		}
		if (obj) {
			objs[unique] = obj;
			writes[unique] = is_write;
			unique++;
		}
	}

	job->bos = objs;
	job->num_bos = unique;
	*out_writes = writes;
	return 0;

err:
	for (i = 0; i < unique; i++)
		drm_gem_object_put(objs[i]);
	kfree(objs);
	kfree(writes);
	return ret;
}

static int ghci_ioctl_submit(struct drm_device *drm, void *data,
			     struct drm_file *file)
{
	struct ghci_device *gdev = to_ghci(drm);
	struct ghci_file *gfile = file->driver_priv;
	struct drm_ghci_submit *args = data;
	struct drm_ghci_submit_chunk *in_chunks = NULL;
	struct drm_ghci_submit_bo *in_bos = NULL;
	struct drm_ghci_sync *in_syncs = NULL, *out_syncs = NULL;
	struct ghci_out_sync *resolved_out = NULL;
	struct ghci_vm *vm;
	struct ghci_job *job = NULL;
	bool *bo_writes = NULL;
	struct drm_exec exec;
	bool exec_init = false;
	struct dma_fence *finished;
	u32 i;
	int idx;
	int ret;

	if (args->flags)
		return -EINVAL;

	/*
	 * L-12: Without GPU MMU or PROT, client command streams can address
	 * arbitrary host physical memory (or all clients' IOVA mappings under
	 * IOMMU). Require CAP_SYS_ADMIN unless allow_unsafe_flat=1 was set.
	 */
	{
		u32 prot = ghci_protection(gdev);

		if ((prot == DRM_GHCI_PROTECTION_NONE ||
		     prot == DRM_GHCI_PROTECTION_IOMMU) &&
		    !ghci_allow_unsafe_flat && !capable(CAP_SYS_ADMIN))
			return -EACCES;
	}

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;

	vm = ghci_lookup_vm(gfile, args->vm_id);
	if (!vm) {
		ret = -ENOENT;
		goto out_exit;
	}

	if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
		ret = -EIO;
		goto out_vm;
	}

	ret = ghci_copy_obj_array(&args->chunks, sizeof(*in_chunks),
				  GHCI_MAX_CHUNKS, (void **)&in_chunks);
	if (ret)
		goto out_vm;

	ret = ghci_copy_obj_array(&args->bos, sizeof(*in_bos),
				  GHCI_MAX_SUBMIT_BOS, (void **)&in_bos);
	if (ret)
		goto out_chunks;

	ret = ghci_copy_obj_array(&args->in_syncs, sizeof(*in_syncs),
				  GHCI_MAX_SYNCS, (void **)&in_syncs);
	if (ret)
		goto out_bos;

	ret = ghci_copy_obj_array(&args->out_syncs, sizeof(*out_syncs),
				  GHCI_MAX_SYNCS, (void **)&out_syncs);
	if (ret)
		goto out_in;

	job = ghci_job_alloc(vm, file, GHCI_JOB_SUBMIT);
	if (IS_ERR(job)) {
		ret = PTR_ERR(job);
		job = NULL;
		goto out_out;
	}

	ret = ghci_prepare_submit_chunks(gdev, in_chunks, args->chunks.count,
					 job);
	if (ret)
		goto out_job;

	ret = ghci_prepare_submit_bos(gdev, file, in_bos, args->bos.count,
				      job, &bo_writes);
	if (ret)
		goto out_job;

	ret = ghci_prepare_syncs(file, job,
				 in_syncs, args->in_syncs.count,
				 out_syncs, args->out_syncs.count,
				 &resolved_out);
	if (ret)
		goto out_job;

	if (job->num_bos) {
		drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT, job->num_bos);
		exec_init = true;

		drm_exec_until_all_locked(&exec) {
			for (i = 0; i < job->num_bos; i++) {
				ret = drm_exec_prepare_obj(&exec, job->bos[i], 1);
				drm_exec_retry_on_contention(&exec);
				if (ret)
					goto out_exec;
			}
		}

		for (i = 0; i < job->num_bos; i++) {
			ret = drm_sched_job_add_implicit_dependencies(&job->base,
								      job->bos[i],
								      bo_writes[i]);
			if (ret)
				goto out_exec;
		}
	}

	/* L-10: serialize SUBMIT arm/push against VM_DESTROY. */
	mutex_lock(&vm->submit_lock);
	if (vm->destroyed || vm->entity_destroyed) {
		mutex_unlock(&vm->submit_lock);
		ret = -ENOENT;
		goto out_exec;
	}
	if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
		mutex_unlock(&vm->submit_lock);
		ret = -EIO;
		goto out_exec;
	}

	/* Point of no return. */
	drm_sched_job_arm(&job->base);
	finished = &job->base.s_fence->finished;

	for (i = 0; i < job->num_bos; i++) {
		dma_resv_add_fence(job->bos[i]->resv, finished,
				   bo_writes[i] ? DMA_RESV_USAGE_WRITE :
						  DMA_RESV_USAGE_READ);
	}

	ghci_publish_out_syncs(resolved_out, args->out_syncs.count, finished);
	resolved_out = NULL;

	drm_sched_entity_push_job(&job->base);
	job = NULL;
	mutex_unlock(&vm->submit_lock);

	if (exec_init) {
		drm_exec_fini(&exec);
		exec_init = false;
	}

out_exec:
	if (exec_init)
		drm_exec_fini(&exec);
out_job:
	kfree(bo_writes);
	ghci_free_out_syncs(resolved_out, args->out_syncs.count);
	ghci_job_free_partial(job);
out_out:
	kvfree(out_syncs);
out_in:
	kvfree(in_syncs);
out_bos:
	kvfree(in_bos);
out_chunks:
	kvfree(in_chunks);
out_vm:
	ghci_vm_put(vm);
out_exit:
	drm_dev_exit(idx);
	return ret;
}

#define GHCI_IOCTL(n, func) \
	DRM_IOCTL_DEF_DRV(GHCI_##n, ghci_ioctl_##func, DRM_RENDER_ALLOW)

const struct drm_ioctl_desc ghci_ioctls[GHCI_NUM_IOCTLS] = {
	GHCI_IOCTL(DEV_QUERY, dev_query),
	GHCI_IOCTL(BO_CREATE, bo_create),
	GHCI_IOCTL(BO_MMAP_OFFSET, bo_mmap_offset),
	GHCI_IOCTL(BO_INFO, bo_info),
	GHCI_IOCTL(VM_CREATE, vm_create),
	GHCI_IOCTL(VM_DESTROY, vm_destroy),
	GHCI_IOCTL(VM_BIND, vm_bind),
	GHCI_IOCTL(SUBMIT, submit),
	GHCI_IOCTL(VM_GET_STATE, vm_get_state),
	GHCI_IOCTL(BO_WAIT, bo_wait),
};

int ghci_file_open(struct drm_device *drm, struct drm_file *file)
{
	struct ghci_file *gfile = kzalloc(sizeof(*gfile), GFP_KERNEL);

	if (!gfile)
		return -ENOMEM;

	gfile->gdev = to_ghci(drm);
	xa_init_flags(&gfile->vms, XA_FLAGS_ALLOC1);
	file->driver_priv = gfile;

	return 0;
}

void ghci_file_close(struct drm_device *drm, struct drm_file *file)
{
	struct ghci_file *gfile = file->driver_priv;
	struct ghci_vm *vm;
	unsigned long id;

	xa_for_each(&gfile->vms, id, vm)
		ghci_vm_close(vm);
	xa_destroy(&gfile->vms);
	kfree(gfile);
}
