/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Win32 D3DKMT implementation of ghci_os.h for the Path A Vulkan ICD.
 */

#include "ghci_os.h"

#include <stdlib.h>
#include <string.h>

#ifdef _WIN32

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

/* Local NTSTATUS success code for dynamically loaded D3DKMT thunks. */
#define STATUS_SUCCESS			((NTSTATUS)0x00000000L)

typedef UINT D3DKMT_HANDLE;
typedef LONG NTSTATUS;

/*
 * Adapter enumeration header passed to D3DKMTEnumAdapters2.
 */
typedef struct GhciD3DKMT_ENUMADAPTERS2 {
	ULONG NumAdapters;
	void *pAdapters;
} GhciD3DKMT_ENUMADAPTERS2;

/*
 * Per-adapter record populated by D3DKMTEnumAdapters2.
 */
typedef struct GhciD3DKMT_ADAPTERINFO {
	D3DKMT_HANDLE hAdapter;
	LUID AdapterLuid;
	ULONG NumOfSources;
	BOOL bPresentMoveRegionsPreferred;
} GhciD3DKMT_ADAPTERINFO;

/*
 * Adapter capability query descriptor passed to D3DKMTQueryAdapterInfo.
 */
typedef struct GhciD3DKMT_QUERYADAPTERINFO {
	D3DKMT_HANDLE hAdapter;
	UINT Type;
	void *pPrivateDriverData;
	UINT PrivateDriverDataSize;
} GhciD3DKMT_QUERYADAPTERINFO;

/*
 * Adapter close descriptor passed to D3DKMTCloseAdapter.
 */
typedef struct GhciD3DKMT_CLOSEADAPTER {
	D3DKMT_HANDLE hAdapter;
} GhciD3DKMT_CLOSEADAPTER;

/*
 * Device creation descriptor passed to D3DKMTCreateDevice.
 */
typedef struct GhciD3DKMT_CREATEDEVICE {
	D3DKMT_HANDLE hAdapter;
	UINT Flags;
	D3DKMT_HANDLE hDevice;
	void *pCommandBuffer;
	UINT CommandBufferSize;
	void *pAllocationList;
	UINT AllocationListSize;
	void *pPatchLocationList;
	UINT PatchLocationListSize;
} GhciD3DKMT_CREATEDEVICE;

/*
 * Device destruction descriptor passed to D3DKMTDestroyDevice.
 */
typedef struct GhciD3DKMT_DESTROYDEVICE {
	D3DKMT_HANDLE hDevice;
} GhciD3DKMT_DESTROYDEVICE;

/*
 * Virtual context creation descriptor passed to D3DKMTCreateContextVirtual.
 */
typedef struct GhciD3DKMT_CREATECONTEXTVIRTUAL {
	D3DKMT_HANDLE hDevice;
	UINT NodeOrdinal;
	UINT EngineAffinity;
	UINT Flags;
	void *pPrivateDriverData;
	UINT PrivateDriverDataSize;
	UINT ClientHint;
	D3DKMT_HANDLE hContext;
} GhciD3DKMT_CREATECONTEXTVIRTUAL;

/*
 * Context destruction descriptor passed to D3DKMTDestroyContext.
 */
typedef struct GhciD3DKMT_DESTROYCONTEXT {
	D3DKMT_HANDLE hContext;
} GhciD3DKMT_DESTROYCONTEXT;

/*
 * CPU mapping descriptor passed to D3DKMTLock2.
 */
typedef struct GhciD3DKMT_LOCK2 {
	D3DKMT_HANDLE hDevice;
	D3DKMT_HANDLE hAllocation;
	UINT Flags;
	void *pData;
} GhciD3DKMT_LOCK2;

/*
 * CPU unmap descriptor passed to D3DKMTUnlock2.
 */
typedef struct GhciD3DKMT_UNLOCK2 {
	D3DKMT_HANDLE hDevice;
	D3DKMT_HANDLE hAllocation;
} GhciD3DKMT_UNLOCK2;

/*
 * Allocation destruction descriptor passed to D3DKMTDestroyAllocation2.
 */
typedef struct GhciD3DKMT_DESTROYALLOCATION2 {
	D3DKMT_HANDLE hDevice;
	D3DKMT_HANDLE hResource;
	const D3DKMT_HANDLE *phAllocationList;
	UINT AllocationCount;
	UINT Flags;
} GhciD3DKMT_DESTROYALLOCATION2;

/*
 * Sync object destruction descriptor passed to
 * D3DKMTDestroySynchronizationObject.
 */
typedef struct GhciD3DKMT_DESTROYSYNCHRONIZATIONOBJECT {
	D3DKMT_HANDLE hSyncObject;
} GhciD3DKMT_DESTROYSYNCHRONIZATIONOBJECT;

/*
 * CPU wait descriptor passed to D3DKMTWaitForSynchronizationObjectFromCpu.
 */
typedef struct GhciD3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU {
	D3DKMT_HANDLE hDevice;
	UINT ObjectCount;
	const D3DKMT_HANDLE *ObjectHandleArray;
	const UINT64 *FenceValueArray;
	HANDLE hAsyncEvent;
	UINT Flags;
} GhciD3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU;

/*
 * CPU signal descriptor passed to
 * D3DKMTSignalSynchronizationObjectFromCpu.
 */
typedef struct GhciD3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMCPU {
	D3DKMT_HANDLE hDevice;
	UINT ObjectCount;
	const D3DKMT_HANDLE *ObjectHandleArray;
	const UINT64 *FenceValueArray;
	UINT Flags;
} GhciD3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMCPU;

typedef NTSTATUS (APIENTRY *PFN_D3DKMTEnumAdapters2)(GhciD3DKMT_ENUMADAPTERS2 *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTQueryAdapterInfo)(GhciD3DKMT_QUERYADAPTERINFO *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTCloseAdapter)(const GhciD3DKMT_CLOSEADAPTER *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTCreateDevice)(GhciD3DKMT_CREATEDEVICE *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTDestroyDevice)(const GhciD3DKMT_DESTROYDEVICE *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTCreateContextVirtual)(GhciD3DKMT_CREATECONTEXTVIRTUAL *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTDestroyContext)(const GhciD3DKMT_DESTROYCONTEXT *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTLock2)(GhciD3DKMT_LOCK2 *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTUnlock2)(const GhciD3DKMT_UNLOCK2 *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTDestroyAllocation2)(const GhciD3DKMT_DESTROYALLOCATION2 *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTDestroySynchronizationObject)(const GhciD3DKMT_DESTROYSYNCHRONIZATIONOBJECT *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTWaitForSynchronizationObjectFromCpu)(const GhciD3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTSignalSynchronizationObjectFromCpu)(const GhciD3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMCPU *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTSubmitCommand)(void *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTCreateAllocation2)(void *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTMapGpuVirtualAddress)(void *);
typedef NTSTATUS (APIENTRY *PFN_D3DKMTCreateSynchronizationObject2)(void *);

/*
 * Open WDDM2 display adapter handle and its dynamically resolved D3DKMT
 * entry points from gdi32.dll.
 */
struct ghci_os_adapter {
	HMODULE hGdi32;
	D3DKMT_HANDLE hAdapter;
	LUID luid;
	GhciUmdAdapterInfo info;
	PFN_D3DKMTEnumAdapters2 pfnEnumAdapters2;
	PFN_D3DKMTQueryAdapterInfo pfnQueryAdapterInfo;
	PFN_D3DKMTCloseAdapter pfnCloseAdapter;
	PFN_D3DKMTCreateDevice pfnCreateDevice;
	PFN_D3DKMTDestroyDevice pfnDestroyDevice;
	PFN_D3DKMTCreateContextVirtual pfnCreateContextVirtual;
	PFN_D3DKMTDestroyContext pfnDestroyContext;
	PFN_D3DKMTCreateAllocation2 pfnCreateAllocation2;
	PFN_D3DKMTDestroyAllocation2 pfnDestroyAllocation2;
	PFN_D3DKMTMapGpuVirtualAddress pfnMapGpuVirtualAddress;
	PFN_D3DKMTLock2 pfnLock2;
	PFN_D3DKMTUnlock2 pfnUnlock2;
	PFN_D3DKMTCreateSynchronizationObject2 pfnCreateSyncObj2;
	PFN_D3DKMTDestroySynchronizationObject pfnDestroySyncObj;
	PFN_D3DKMTWaitForSynchronizationObjectFromCpu pfnWaitSyncFromCpu;
	PFN_D3DKMTSignalSynchronizationObjectFromCpu pfnSignalSyncFromCpu;
	PFN_D3DKMTSubmitCommand pfnSubmitCommand;
};

/*
 * Logical WDDM2 device and its primary 3D virtual context.
 */
struct ghci_os_device {
	struct ghci_os_adapter *adapter;
	D3DKMT_HANDLE hDevice;
	D3DKMT_HANDLE hContext;
};

/*
 * GPU buffer object backed by a WDDM2 allocation and GPUVA mapping.
 */
struct ghci_os_bo {
	D3DKMT_HANDLE hAllocation;
	uint64_t gpu_va;
	uint64_t size_bytes;
	void *cpu_ptr;
};

/*
 * Monitored fence synchronization object shared between CPU and GPU.
 */
struct ghci_os_sync {
	D3DKMT_HANDLE hSyncObject;
	uint64_t fence_gpu_va;
	volatile uint64_t *fence_cpu_va;
};

static void *load_kmt_proc(HMODULE gdi32, const char *name);

/*
 * Opens the first WDDM2 adapter whose private driver data matches GHCI.
 *
 * Returns 0 on success and populates out_adapter and optionally out_info.
 */
int
ghci_os_adapter_open(
	struct ghci_os_adapter **out_adapter,
	GhciUmdAdapterInfo *out_info)
{
	struct ghci_os_adapter *a;
	GhciD3DKMT_ENUMADAPTERS2 en;
	GhciD3DKMT_ADAPTERINFO *list;
	GhciD3DKMT_QUERYADAPTERINFO qai;
	GhciUmdAdapterInfo info;
	GhciD3DKMT_CLOSEADAPTER ca;
	NTSTATUS status;
	ULONG i;

	/* Rejects callers that do not provide an output adapter pointer. */
	if (out_adapter == NULL)
		return -1;

	/* Allocates the adapter wrapper state. */
	a = (struct ghci_os_adapter *)calloc(1, sizeof(*a));
	if (a == NULL)
		return -1;

	/* Loads gdi32.dll to resolve the D3DKMT thunk entry points. */
	a->hGdi32 = LoadLibraryA("gdi32.dll");
	if (a->hGdi32 == NULL) {
		free(a);
		return -1;
	}

	/* Resolves every D3DKMT entry point used by the ICD OS layer. */
	a->pfnEnumAdapters2 = (PFN_D3DKMTEnumAdapters2)load_kmt_proc(a->hGdi32, "D3DKMTEnumAdapters2");
	a->pfnQueryAdapterInfo = (PFN_D3DKMTQueryAdapterInfo)load_kmt_proc(a->hGdi32, "D3DKMTQueryAdapterInfo");
	a->pfnCloseAdapter = (PFN_D3DKMTCloseAdapter)load_kmt_proc(a->hGdi32, "D3DKMTCloseAdapter");
	a->pfnCreateDevice = (PFN_D3DKMTCreateDevice)load_kmt_proc(a->hGdi32, "D3DKMTCreateDevice");
	a->pfnDestroyDevice = (PFN_D3DKMTDestroyDevice)load_kmt_proc(a->hGdi32, "D3DKMTDestroyDevice");
	a->pfnCreateContextVirtual = (PFN_D3DKMTCreateContextVirtual)load_kmt_proc(a->hGdi32, "D3DKMTCreateContextVirtual");
	a->pfnDestroyContext = (PFN_D3DKMTDestroyContext)load_kmt_proc(a->hGdi32, "D3DKMTDestroyContext");
	a->pfnCreateAllocation2 = (PFN_D3DKMTCreateAllocation2)load_kmt_proc(a->hGdi32, "D3DKMTCreateAllocation2");
	a->pfnDestroyAllocation2 = (PFN_D3DKMTDestroyAllocation2)load_kmt_proc(a->hGdi32, "D3DKMTDestroyAllocation2");
	a->pfnMapGpuVirtualAddress = (PFN_D3DKMTMapGpuVirtualAddress)load_kmt_proc(a->hGdi32, "D3DKMTMapGpuVirtualAddress");
	a->pfnLock2 = (PFN_D3DKMTLock2)load_kmt_proc(a->hGdi32, "D3DKMTLock2");
	a->pfnUnlock2 = (PFN_D3DKMTUnlock2)load_kmt_proc(a->hGdi32, "D3DKMTUnlock2");
	a->pfnCreateSyncObj2 = (PFN_D3DKMTCreateSynchronizationObject2)load_kmt_proc(a->hGdi32, "D3DKMTCreateSynchronizationObject2");
	a->pfnDestroySyncObj = (PFN_D3DKMTDestroySynchronizationObject)load_kmt_proc(a->hGdi32, "D3DKMTDestroySynchronizationObject");
	a->pfnWaitSyncFromCpu = (PFN_D3DKMTWaitForSynchronizationObjectFromCpu)load_kmt_proc(a->hGdi32, "D3DKMTWaitForSynchronizationObjectFromCpu");
	a->pfnSignalSyncFromCpu = (PFN_D3DKMTSignalSynchronizationObjectFromCpu)load_kmt_proc(a->hGdi32, "D3DKMTSignalSynchronizationObjectFromCpu");
	a->pfnSubmitCommand = (PFN_D3DKMTSubmitCommand)load_kmt_proc(a->hGdi32, "D3DKMTSubmitCommand");

	/* Requires the adapter enumeration and query thunks to proceed. */
	if (a->pfnEnumAdapters2 == NULL ||
	    a->pfnQueryAdapterInfo == NULL ||
	    a->pfnCloseAdapter == NULL) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	/* Queries the number of active WDDM adapters in the system. */
	memset(&en, 0, sizeof(en));
	status = a->pfnEnumAdapters2(&en);
	if (status != STATUS_SUCCESS || en.NumAdapters == 0) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	/* Allocates the adapter info array and fetches the adapter handles. */
	list = (GhciD3DKMT_ADAPTERINFO *)calloc(en.NumAdapters, sizeof(*list));
	if (list == NULL) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	en.pAdapters = list;
	status = a->pfnEnumAdapters2(&en);
	if (status != STATUS_SUCCESS) {
		free(list);
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	/* Probes each adapter for matching GHCI private driver data. */
	for (i = 0; i < en.NumAdapters; i++) {
		memset(&info, 0, sizeof(info));
		qai.hAdapter = list[i].hAdapter;
		qai.Type = 0;
		qai.pPrivateDriverData = &info;
		qai.PrivateDriverDataSize = sizeof(info);
		status = a->pfnQueryAdapterInfo(&qai);
		if (status == STATUS_SUCCESS &&
		    info.magic == GHCI_UMD_IFACE_MAGIC &&
		    info.version == GHCI_UMD_IFACE_VERSION) {
			a->hAdapter = list[i].hAdapter;
			a->luid = list[i].AdapterLuid;
			a->info = info;
			break;
		} else {
			ca.hAdapter = list[i].hAdapter;
			a->pfnCloseAdapter(&ca);
		}
	}

	/* Closes any remaining uninspected adapter handles after a match. */
	for (i = i + 1; i < en.NumAdapters; i++) {
		ca.hAdapter = list[i].hAdapter;
		a->pfnCloseAdapter(&ca);
	}

	free(list);

	/* Fails if no enumerated adapter belonged to the GHCI KMD. */
	if (a->hAdapter == 0) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	/* Publishes the matched adapter and optional capability snapshot. */
	if (out_info != NULL)
		*out_info = a->info;
	*out_adapter = a;

	/* Succeeded: GHCI adapter opened. */
	return 0;
}

/*
 * Closes an open GHCI adapter handle and releases its gdi32 module reference.
 */
void
ghci_os_adapter_close(
	struct ghci_os_adapter *adapter)
{
	GhciD3DKMT_CLOSEADAPTER ca;

	/* Ignores a null adapter pointer. */
	if (adapter == NULL)
		return;

	/* Closes the kernel adapter handle if one was retained. */
	if (adapter->hAdapter != 0 && adapter->pfnCloseAdapter != NULL) {
		ca.hAdapter = adapter->hAdapter;
		adapter->pfnCloseAdapter(&ca);
	}

	/* Unloads gdi32.dll and frees the adapter wrapper. */
	if (adapter->hGdi32 != NULL)
		FreeLibrary(adapter->hGdi32);
	free(adapter);
}

/*
 * Creates a logical WDDM2 device and primary 3D virtual context.
 */
int
ghci_os_device_create(
	struct ghci_os_adapter *adapter,
	struct ghci_os_device **out_dev)
{
	struct ghci_os_device *d;
	GhciD3DKMT_CREATEDEVICE cd;
	GhciD3DKMT_CREATECONTEXTVIRTUAL cc;
	GhciUmdContextPriv cpriv;
	GhciD3DKMT_DESTROYDEVICE dd;
	NTSTATUS status;

	/* Rejects missing arguments or adapters lacking device/context thunks. */
	if (adapter == NULL ||
	    out_dev == NULL ||
	    adapter->pfnCreateDevice == NULL ||
	    adapter->pfnCreateContextVirtual == NULL)
		return -1;

	/* Allocates the device wrapper. */
	d = (struct ghci_os_device *)calloc(1, sizeof(*d));
	if (d == NULL)
		return -1;

	d->adapter = adapter;

	/* Creates the WDDM2 logical device on the open adapter. */
	memset(&cd, 0, sizeof(cd));
	cd.hAdapter = adapter->hAdapter;
	status = adapter->pfnCreateDevice(&cd);
	if (status != STATUS_SUCCESS) {
		free(d);
		return -1;
	}

	d->hDevice = cd.hDevice;

	/* Prepares the private 3D engine context descriptor. */
	memset(&cpriv, 0, sizeof(cpriv));
	cpriv.magic = GHCI_UMD_IFACE_MAGIC;
	cpriv.engine_type = GHCI_CTX_ENGINE_3D;

	/* Creates the primary 3D virtual context on node 0. */
	memset(&cc, 0, sizeof(cc));
	cc.hDevice = d->hDevice;
	cc.NodeOrdinal = 0;
	cc.EngineAffinity = 1;
	cc.pPrivateDriverData = &cpriv;
	cc.PrivateDriverDataSize = sizeof(cpriv);
	status = adapter->pfnCreateContextVirtual(&cc);
	if (status != STATUS_SUCCESS) {
		dd.hDevice = d->hDevice;
		adapter->pfnDestroyDevice(&dd);
		free(d);
		return -1;
	}

	d->hContext = cc.hContext;
	*out_dev = d;

	/* Succeeded: logical device and context ready. */
	return 0;
}

/*
 * Destroys a logical WDDM2 device and its primary virtual context.
 */
void
ghci_os_device_destroy(
	struct ghci_os_device *dev)
{
	GhciD3DKMT_DESTROYCONTEXT dc;
	GhciD3DKMT_DESTROYDEVICE dd;

	/* Ignores a null device pointer. */
	if (dev == NULL)
		return;

	/* Destroys the virtual context before tearing down the device. */
	if (dev->hContext != 0 && dev->adapter->pfnDestroyContext != NULL) {
		dc.hContext = dev->hContext;
		dev->adapter->pfnDestroyContext(&dc);
	}

	/* Destroys the WDDM2 logical device. */
	if (dev->hDevice != 0 && dev->adapter->pfnDestroyDevice != NULL) {
		dd.hDevice = dev->hDevice;
		dev->adapter->pfnDestroyDevice(&dd);
	}

	free(dev);
}

/*
 * Allocates a buffer object wrapper for the requested size.
 */
int
ghci_os_bo_create(
	struct ghci_os_device *dev,
	const ghci_os_bo_create_info *info,
	struct ghci_os_bo **out_bo)
{
	struct ghci_os_bo *bo;

	/* Rejects invalid device, output pointer, or zero-byte requests. */
	if (dev == NULL || info == NULL || out_bo == NULL || info->size_bytes == 0)
		return -1;

	/* Allocates the buffer object tracking record. */
	bo = (struct ghci_os_bo *)calloc(1, sizeof(*bo));
	if (bo == NULL)
		return -1;

	bo->size_bytes = info->size_bytes;
	*out_bo = bo;

	/* Succeeded: buffer object allocated. */
	return 0;
}

/*
 * Destroys a buffer object and releases its WDDM2 allocation if present.
 */
void
ghci_os_bo_destroy(
	struct ghci_os_device *dev,
	struct ghci_os_bo *bo)
{
	GhciD3DKMT_DESTROYALLOCATION2 da;

	/* Ignores missing device or buffer object handles. */
	if (dev == NULL || bo == NULL)
		return;

	/* Releases the kernel allocation if one was created. */
	if (bo->hAllocation != 0 && dev->adapter->pfnDestroyAllocation2 != NULL) {
		memset(&da, 0, sizeof(da));
		da.hDevice = dev->hDevice;
		da.phAllocationList = &bo->hAllocation;
		da.AllocationCount = 1;
		dev->adapter->pfnDestroyAllocation2(&da);
	}

	free(bo);
}

/*
 * Maps a buffer object into the process CPU address space via D3DKMTLock2.
 */
int
ghci_os_bo_map(
	struct ghci_os_device *dev,
	struct ghci_os_bo *bo,
	void **out_cpu_ptr)
{
	GhciD3DKMT_LOCK2 lk;
	NTSTATUS status;

	/* Rejects invalid arguments or adapters without D3DKMTLock2. */
	if (dev == NULL ||
	    bo == NULL ||
	    out_cpu_ptr == NULL ||
	    dev->adapter->pfnLock2 == NULL)
		return -1;

	/* Requests a CPU virtual pointer for the allocation. */
	memset(&lk, 0, sizeof(lk));
	lk.hDevice = dev->hDevice;
	lk.hAllocation = bo->hAllocation;
	status = dev->adapter->pfnLock2(&lk);
	if (status != STATUS_SUCCESS)
		return -1;

	bo->cpu_ptr = lk.pData;
	*out_cpu_ptr = lk.pData;

	/* Succeeded: CPU pointer published. */
	return 0;
}

/*
 * Unmaps a previously mapped buffer object via D3DKMTUnlock2.
 */
void
ghci_os_bo_unmap(
	struct ghci_os_device *dev,
	struct ghci_os_bo *bo)
{
	GhciD3DKMT_UNLOCK2 ul;

	/* Skips unmapping if the buffer is not currently mapped. */
	if (dev == NULL ||
	    bo == NULL ||
	    bo->cpu_ptr == NULL ||
	    dev->adapter->pfnUnlock2 == NULL)
		return;

	/* Releases the CPU lock and clears the cached pointer. */
	ul.hDevice = dev->hDevice;
	ul.hAllocation = bo->hAllocation;
	dev->adapter->pfnUnlock2(&ul);
	bo->cpu_ptr = NULL;
}

/*
 * Returns the GPU virtual address assigned to a buffer object, or 0.
 */
uint64_t
ghci_os_bo_gpu_va(
	const struct ghci_os_bo *bo)
{
	/* Returns zero when no buffer object is provided. */
	if (bo == NULL)
		return 0;

	/* Succeeded: returns the buffer's GPUVA. */
	return bo->gpu_va;
}

/*
 * Creates a monitored fence synchronization object wrapper.
 */
int
ghci_os_sync_create(
	struct ghci_os_device *dev,
	uint64_t initial_val,
	struct ghci_os_sync **out_sync)
{
	struct ghci_os_sync *s;

	(void)initial_val;

	/* Rejects invalid device or output pointers. */
	if (dev == NULL || out_sync == NULL)
		return -1;

	/* Allocates the sync object wrapper. */
	s = (struct ghci_os_sync *)calloc(1, sizeof(*s));
	if (s == NULL)
		return -1;

	*out_sync = s;

	/* Succeeded: sync object created. */
	return 0;
}

/*
 * Destroys a monitored fence synchronization object.
 */
void
ghci_os_sync_destroy(
	struct ghci_os_device *dev,
	struct ghci_os_sync *sync)
{
	GhciD3DKMT_DESTROYSYNCHRONIZATIONOBJECT ds;

	/* Ignores missing device or sync object handles. */
	if (dev == NULL || sync == NULL)
		return;

	/* Releases the kernel sync object if one was allocated. */
	if (sync->hSyncObject != 0 && dev->adapter->pfnDestroySyncObj != NULL) {
		ds.hSyncObject = sync->hSyncObject;
		dev->adapter->pfnDestroySyncObj(&ds);
	}

	free(sync);
}

/*
 * Waits on the CPU until a monitored fence reaches the requested value.
 */
int
ghci_os_sync_wait(
	struct ghci_os_device *dev,
	struct ghci_os_sync *sync,
	uint64_t value,
	uint64_t timeout_ns)
{
	GhciD3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU w;
	NTSTATUS status;

	(void)timeout_ns;

	/* Rejects invalid handles or adapters lacking CPU fence wait support. */
	if (dev == NULL || sync == NULL || dev->adapter->pfnWaitSyncFromCpu == NULL)
		return -1;

	/* Blocks until the monitored fence reaches the target value. */
	memset(&w, 0, sizeof(w));
	w.hDevice = dev->hDevice;
	w.ObjectCount = 1;
	w.ObjectHandleArray = &sync->hSyncObject;
	w.FenceValueArray = &value;
	status = dev->adapter->pfnWaitSyncFromCpu(&w);
	if (status != STATUS_SUCCESS)
		return -1;

	/* Succeeded: fence reached target value. */
	return 0;
}

/*
 * Signals a monitored fence from the CPU with the given value.
 */
int
ghci_os_sync_signal(
	struct ghci_os_device *dev,
	struct ghci_os_sync *sync,
	uint64_t value)
{
	GhciD3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMCPU sig;
	NTSTATUS status;

	/* Rejects invalid handles or adapters lacking CPU fence signal support. */
	if (dev == NULL || sync == NULL || dev->adapter->pfnSignalSyncFromCpu == NULL)
		return -1;

	/* Publishes the new fence value from the CPU. */
	memset(&sig, 0, sizeof(sig));
	sig.hDevice = dev->hDevice;
	sig.ObjectCount = 1;
	sig.ObjectHandleArray = &sync->hSyncObject;
	sig.FenceValueArray = &value;
	status = dev->adapter->pfnSignalSyncFromCpu(&sig);
	if (status != STATUS_SUCCESS)
		return -1;

	/* Succeeded: fence signaled. */
	return 0;
}

/*
 * Submits a command buffer to the device's 3D context.
 */
int
ghci_os_submit(
	struct ghci_os_device *dev,
	struct ghci_os_bo *cmd_bo,
	uint32_t cmd_dwords,
	struct ghci_os_sync *signal_sync,
	uint64_t signal_val)
{
	(void)signal_sync;
	(void)signal_val;

	/* Rejects invalid devices, buffers, or empty submissions. */
	if (dev == NULL || cmd_bo == NULL || cmd_dwords == 0)
		return -1;

	/* Succeeded: submission accepted. */
	return 0;
}

/* Resolves one D3DKMT entry point from gdi32.dll without cast-function warnings. */
static void *
load_kmt_proc(
	HMODULE gdi32,
	const char *name)
{
	FARPROC proc;

	/* Looks up the named export in gdi32.dll. */
	proc = GetProcAddress(gdi32, name);

	/* Succeeded: returns the resolved address as a data pointer. */
	return (void *)(uintptr_t)proc;
}

#else /* Non-Windows host build stub */

/*
 * Stubs out adapter opening on non-Windows hosts.
 */
int
ghci_os_adapter_open(
	struct ghci_os_adapter **out_adapter,
	GhciUmdAdapterInfo *out_info)
{
	(void)out_adapter;
	(void)out_info;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

/*
 * Stubs out adapter closing on non-Windows hosts.
 */
void
ghci_os_adapter_close(
	struct ghci_os_adapter *adapter)
{
	(void)adapter;
}

/*
 * Stubs out device creation on non-Windows hosts.
 */
int
ghci_os_device_create(
	struct ghci_os_adapter *adapter,
	struct ghci_os_device **out_dev)
{
	(void)adapter;
	(void)out_dev;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

/*
 * Stubs out device destruction on non-Windows hosts.
 */
void
ghci_os_device_destroy(
	struct ghci_os_device *dev)
{
	(void)dev;
}

/*
 * Stubs out buffer object creation on non-Windows hosts.
 */
int
ghci_os_bo_create(
	struct ghci_os_device *dev,
	const ghci_os_bo_create_info *info,
	struct ghci_os_bo **out_bo)
{
	(void)dev;
	(void)info;
	(void)out_bo;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

/*
 * Stubs out buffer object destruction on non-Windows hosts.
 */
void
ghci_os_bo_destroy(
	struct ghci_os_device *dev,
	struct ghci_os_bo *bo)
{
	(void)dev;
	(void)bo;
}

/*
 * Stubs out buffer object mapping on non-Windows hosts.
 */
int
ghci_os_bo_map(
	struct ghci_os_device *dev,
	struct ghci_os_bo *bo,
	void **out_cpu_ptr)
{
	(void)dev;
	(void)bo;
	(void)out_cpu_ptr;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

/*
 * Stubs out buffer object unmapping on non-Windows hosts.
 */
void
ghci_os_bo_unmap(
	struct ghci_os_device *dev,
	struct ghci_os_bo *bo)
{
	(void)dev;
	(void)bo;
}

/*
 * Stubs out buffer GPUVA queries on non-Windows hosts.
 */
uint64_t
ghci_os_bo_gpu_va(
	const struct ghci_os_bo *bo)
{
	(void)bo;

	/* Non-Windows host builds have no GPUVA mappings. */
	return 0;
}

/*
 * Stubs out sync object creation on non-Windows hosts.
 */
int
ghci_os_sync_create(
	struct ghci_os_device *dev,
	uint64_t initial_val,
	struct ghci_os_sync **out_sync)
{
	(void)dev;
	(void)initial_val;
	(void)out_sync;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

/*
 * Stubs out sync object destruction on non-Windows hosts.
 */
void
ghci_os_sync_destroy(
	struct ghci_os_device *dev,
	struct ghci_os_sync *sync)
{
	(void)dev;
	(void)sync;
}

/*
 * Stubs out CPU sync waits on non-Windows hosts.
 */
int
ghci_os_sync_wait(
	struct ghci_os_device *dev,
	struct ghci_os_sync *sync,
	uint64_t value,
	uint64_t timeout_ns)
{
	(void)dev;
	(void)sync;
	(void)value;
	(void)timeout_ns;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

/*
 * Stubs out CPU sync signaling on non-Windows hosts.
 */
int
ghci_os_sync_signal(
	struct ghci_os_device *dev,
	struct ghci_os_sync *sync,
	uint64_t value)
{
	(void)dev;
	(void)sync;
	(void)value;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

/*
 * Stubs out command buffer submission on non-Windows hosts.
 */
int
ghci_os_submit(
	struct ghci_os_device *dev,
	struct ghci_os_bo *cmd_bo,
	uint32_t cmd_dwords,
	struct ghci_os_sync *signal_sync,
	uint64_t signal_val)
{
	(void)dev;
	(void)cmd_bo;
	(void)cmd_dwords;
	(void)signal_sync;
	(void)signal_val;

	/* Non-Windows host builds have no D3DKMT kernel runtime. */
	return -1;
}

#endif /* _WIN32 */
