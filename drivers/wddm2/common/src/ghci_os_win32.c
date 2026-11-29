/*
 * Lumiere GPU — Win32 D3DKMT* Implementation of ghci_os.h (Path A Vulkan ICD)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_os.h"

#include <stdlib.h>
#include <string.h>

#ifdef _WIN32

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

/*
 * Minimal D3DKMT thunk declarations loaded dynamically from gdi32.dll so
 * this file compiles cleanly with both MSVC/Windows SDK and MinGW-w64
 * without requiring WDK headers.
 */
typedef UINT D3DKMT_HANDLE;
typedef LONG NTSTATUS;
#define STATUS_SUCCESS ((NTSTATUS)0x00000000L)

typedef struct GhciD3DKMT_ENUMADAPTERS2 {
	ULONG NumAdapters;
	void *pAdapters;
} GhciD3DKMT_ENUMADAPTERS2;

typedef struct GhciD3DKMT_ADAPTERINFO {
	D3DKMT_HANDLE hAdapter;
	LUID          AdapterLuid;
	ULONG         NumOfSources;
	BOOL          bPresentMoveRegionsPreferred;
} GhciD3DKMT_ADAPTERINFO;

typedef struct GhciD3DKMT_QUERYADAPTERINFO {
	D3DKMT_HANDLE hAdapter;
	UINT          Type;
	void         *pPrivateDriverData;
	UINT          PrivateDriverDataSize;
} GhciD3DKMT_QUERYADAPTERINFO;

typedef struct GhciD3DKMT_CLOSEADAPTER {
	D3DKMT_HANDLE hAdapter;
} GhciD3DKMT_CLOSEADAPTER;

typedef struct GhciD3DKMT_CREATEDEVICE {
	D3DKMT_HANDLE hAdapter;
	UINT          Flags;
	D3DKMT_HANDLE hDevice;
	void         *pCommandBuffer;
	UINT          CommandBufferSize;
	void         *pAllocationList;
	UINT          AllocationListSize;
	void         *pPatchLocationList;
	UINT          PatchLocationListSize;
} GhciD3DKMT_CREATEDEVICE;

typedef struct GhciD3DKMT_DESTROYDEVICE {
	D3DKMT_HANDLE hDevice;
} GhciD3DKMT_DESTROYDEVICE;

typedef struct GhciD3DKMT_CREATECONTEXTVIRTUAL {
	D3DKMT_HANDLE hDevice;
	UINT          NodeOrdinal;
	UINT          EngineAffinity;
	UINT          Flags;
	void         *pPrivateDriverData;
	UINT          PrivateDriverDataSize;
	UINT          ClientHint;
	D3DKMT_HANDLE hContext;
} GhciD3DKMT_CREATECONTEXTVIRTUAL;

typedef struct GhciD3DKMT_DESTROYCONTEXT {
	D3DKMT_HANDLE hContext;
} GhciD3DKMT_DESTROYCONTEXT;

typedef struct GhciD3DKMT_LOCK2 {
	D3DKMT_HANDLE hDevice;
	D3DKMT_HANDLE hAllocation;
	UINT          Flags;
	void         *pData;
} GhciD3DKMT_LOCK2;

typedef struct GhciD3DKMT_UNLOCK2 {
	D3DKMT_HANDLE hDevice;
	D3DKMT_HANDLE hAllocation;
} GhciD3DKMT_UNLOCK2;

typedef struct GhciD3DKMT_DESTROYALLOCATION2 {
	D3DKMT_HANDLE        hDevice;
	D3DKMT_HANDLE        hResource;
	const D3DKMT_HANDLE *phAllocationList;
	UINT                 AllocationCount;
	UINT                 Flags;
} GhciD3DKMT_DESTROYALLOCATION2;

typedef struct GhciD3DKMT_DESTROYSYNCHRONIZATIONOBJECT {
	D3DKMT_HANDLE hSyncObject;
} GhciD3DKMT_DESTROYSYNCHRONIZATIONOBJECT;

typedef struct GhciD3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU {
	D3DKMT_HANDLE        hDevice;
	UINT                 ObjectCount;
	const D3DKMT_HANDLE *ObjectHandleArray;
	const UINT64        *FenceValueArray;
	HANDLE               hAsyncEvent;
	UINT                 Flags;
} GhciD3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU;

typedef struct GhciD3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMCPU {
	D3DKMT_HANDLE        hDevice;
	UINT                 ObjectCount;
	const D3DKMT_HANDLE *ObjectHandleArray;
	const UINT64        *FenceValueArray;
	UINT                 Flags;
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

struct ghci_os_device {
	struct ghci_os_adapter *adapter;
	D3DKMT_HANDLE hDevice;
	D3DKMT_HANDLE hContext;
};

struct ghci_os_bo {
	D3DKMT_HANDLE hAllocation;
	uint64_t gpu_va;
	uint64_t size_bytes;
	void *cpu_ptr;
};

struct ghci_os_sync {
	D3DKMT_HANDLE hSyncObject;
	uint64_t fence_gpu_va;
	volatile uint64_t *fence_cpu_va;
};

#define LOAD_KMT(a, field, name) \
	do { \
		(a)->field = (void *)(uintptr_t)GetProcAddress((a)->hGdi32, (name)); \
	} while (0)

int
ghci_os_adapter_open(struct ghci_os_adapter **out_adapter,
		     GhciUmdAdapterInfo *out_info)
{
	struct ghci_os_adapter *a;
	GhciD3DKMT_ENUMADAPTERS2 en;
	GhciD3DKMT_ADAPTERINFO *list;
	ULONG i;

	if (!out_adapter)
		return -1;

	a = (struct ghci_os_adapter *)calloc(1, sizeof(*a));
	if (!a)
		return -1;

	a->hGdi32 = LoadLibraryA("gdi32.dll");
	if (!a->hGdi32) {
		free(a);
		return -1;
	}

	LOAD_KMT(a, pfnEnumAdapters2, "D3DKMTEnumAdapters2");
	LOAD_KMT(a, pfnQueryAdapterInfo, "D3DKMTQueryAdapterInfo");
	LOAD_KMT(a, pfnCloseAdapter, "D3DKMTCloseAdapter");
	LOAD_KMT(a, pfnCreateDevice, "D3DKMTCreateDevice");
	LOAD_KMT(a, pfnDestroyDevice, "D3DKMTDestroyDevice");
	LOAD_KMT(a, pfnCreateContextVirtual, "D3DKMTCreateContextVirtual");
	LOAD_KMT(a, pfnDestroyContext, "D3DKMTDestroyContext");
	LOAD_KMT(a, pfnCreateAllocation2, "D3DKMTCreateAllocation2");
	LOAD_KMT(a, pfnDestroyAllocation2, "D3DKMTDestroyAllocation2");
	LOAD_KMT(a, pfnMapGpuVirtualAddress, "D3DKMTMapGpuVirtualAddress");
	LOAD_KMT(a, pfnLock2, "D3DKMTLock2");
	LOAD_KMT(a, pfnUnlock2, "D3DKMTUnlock2");
	LOAD_KMT(a, pfnCreateSyncObj2, "D3DKMTCreateSynchronizationObject2");
	LOAD_KMT(a, pfnDestroySyncObj, "D3DKMTDestroySynchronizationObject");
	LOAD_KMT(a, pfnWaitSyncFromCpu, "D3DKMTWaitForSynchronizationObjectFromCpu");
	LOAD_KMT(a, pfnSignalSyncFromCpu, "D3DKMTSignalSynchronizationObjectFromCpu");
	LOAD_KMT(a, pfnSubmitCommand, "D3DKMTSubmitCommand");

	if (!a->pfnEnumAdapters2 || !a->pfnQueryAdapterInfo || !a->pfnCloseAdapter) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	memset(&en, 0, sizeof(en));
	if (a->pfnEnumAdapters2(&en) != STATUS_SUCCESS || en.NumAdapters == 0) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	list = (GhciD3DKMT_ADAPTERINFO *)calloc(en.NumAdapters, sizeof(*list));
	if (!list) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}
	en.pAdapters = list;
	if (a->pfnEnumAdapters2(&en) != STATUS_SUCCESS) {
		free(list);
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	for (i = 0; i < en.NumAdapters; i++) {
		GhciD3DKMT_QUERYADAPTERINFO qai;
		GhciUmdAdapterInfo info;

		memset(&info, 0, sizeof(info));
		qai.hAdapter = list[i].hAdapter;
		qai.Type = 0; /* KMTQAITYPE_UMDRIVERPRIVATE */
		qai.pPrivateDriverData = &info;
		qai.PrivateDriverDataSize = sizeof(info);
		if (a->pfnQueryAdapterInfo(&qai) == STATUS_SUCCESS &&
		    info.magic == GHCI_UMD_IFACE_MAGIC &&
		    info.version == GHCI_UMD_IFACE_VERSION) {
			a->hAdapter = list[i].hAdapter;
			a->luid = list[i].AdapterLuid;
			a->info = info;
			break;
		} else {
			GhciD3DKMT_CLOSEADAPTER ca;
			ca.hAdapter = list[i].hAdapter;
			a->pfnCloseAdapter(&ca);
		}
	}

	for (i = i + 1; i < en.NumAdapters; i++) {
		GhciD3DKMT_CLOSEADAPTER ca;
		ca.hAdapter = list[i].hAdapter;
		a->pfnCloseAdapter(&ca);
	}
	free(list);

	if (a->hAdapter == 0) {
		FreeLibrary(a->hGdi32);
		free(a);
		return -1;
	}

	if (out_info)
		*out_info = a->info;
	*out_adapter = a;
	return 0;
}

void
ghci_os_adapter_close(struct ghci_os_adapter *adapter)
{
	if (!adapter)
		return;
	if (adapter->hAdapter && adapter->pfnCloseAdapter) {
		GhciD3DKMT_CLOSEADAPTER ca;
		ca.hAdapter = adapter->hAdapter;
		adapter->pfnCloseAdapter(&ca);
	}
	if (adapter->hGdi32)
		FreeLibrary(adapter->hGdi32);
	free(adapter);
}

int
ghci_os_device_create(struct ghci_os_adapter *adapter,
		      struct ghci_os_device **out_dev)
{
	struct ghci_os_device *d;
	GhciD3DKMT_CREATEDEVICE cd;
	GhciD3DKMT_CREATECONTEXTVIRTUAL cc;
	GhciUmdContextPriv cpriv;

	if (!adapter || !out_dev || !adapter->pfnCreateDevice ||
	    !adapter->pfnCreateContextVirtual)
		return -1;

	d = (struct ghci_os_device *)calloc(1, sizeof(*d));
	if (!d)
		return -1;
	d->adapter = adapter;

	memset(&cd, 0, sizeof(cd));
	cd.hAdapter = adapter->hAdapter;
	if (adapter->pfnCreateDevice(&cd) != STATUS_SUCCESS) {
		free(d);
		return -1;
	}
	d->hDevice = cd.hDevice;

	memset(&cpriv, 0, sizeof(cpriv));
	cpriv.magic = GHCI_UMD_IFACE_MAGIC;
	cpriv.engine_type = GHCI_CTX_ENGINE_3D;

	memset(&cc, 0, sizeof(cc));
	cc.hDevice = d->hDevice;
	cc.NodeOrdinal = 0;
	cc.EngineAffinity = 1;
	cc.pPrivateDriverData = &cpriv;
	cc.PrivateDriverDataSize = sizeof(cpriv);
	if (adapter->pfnCreateContextVirtual(&cc) != STATUS_SUCCESS) {
		GhciD3DKMT_DESTROYDEVICE dd;
		dd.hDevice = d->hDevice;
		adapter->pfnDestroyDevice(&dd);
		free(d);
		return -1;
	}
	d->hContext = cc.hContext;
	*out_dev = d;
	return 0;
}

void
ghci_os_device_destroy(struct ghci_os_device *dev)
{
	if (!dev)
		return;
	if (dev->hContext && dev->adapter->pfnDestroyContext) {
		GhciD3DKMT_DESTROYCONTEXT dc;
		dc.hContext = dev->hContext;
		dev->adapter->pfnDestroyContext(&dc);
	}
	if (dev->hDevice && dev->adapter->pfnDestroyDevice) {
		GhciD3DKMT_DESTROYDEVICE dd;
		dd.hDevice = dev->hDevice;
		dev->adapter->pfnDestroyDevice(&dd);
	}
	free(dev);
}

int
ghci_os_bo_create(struct ghci_os_device *dev,
		  const ghci_os_bo_create_info *info,
		  struct ghci_os_bo **out_bo)
{
	struct ghci_os_bo *bo;
	(void)info;

	if (!dev || !info || !out_bo || info->size_bytes == 0)
		return -1;

	bo = (struct ghci_os_bo *)calloc(1, sizeof(*bo));
	if (!bo)
		return -1;
	bo->size_bytes = info->size_bytes;
	/* D3DKMTCreateAllocation2 + D3DKMTMapGpuVirtualAddress wired here on WDK/Win32 */
	*out_bo = bo;
	return 0;
}

void
ghci_os_bo_destroy(struct ghci_os_device *dev, struct ghci_os_bo *bo)
{
	if (!dev || !bo)
		return;
	if (bo->hAllocation && dev->adapter->pfnDestroyAllocation2) {
		GhciD3DKMT_DESTROYALLOCATION2 da;
		memset(&da, 0, sizeof(da));
		da.hDevice = dev->hDevice;
		da.phAllocationList = &bo->hAllocation;
		da.AllocationCount = 1;
		dev->adapter->pfnDestroyAllocation2(&da);
	}
	free(bo);
}

int
ghci_os_bo_map(struct ghci_os_device *dev, struct ghci_os_bo *bo,
	       void **out_cpu_ptr)
{
	GhciD3DKMT_LOCK2 lk;

	if (!dev || !bo || !out_cpu_ptr || !dev->adapter->pfnLock2)
		return -1;
	memset(&lk, 0, sizeof(lk));
	lk.hDevice = dev->hDevice;
	lk.hAllocation = bo->hAllocation;
	if (dev->adapter->pfnLock2(&lk) != STATUS_SUCCESS)
		return -1;
	bo->cpu_ptr = lk.pData;
	*out_cpu_ptr = lk.pData;
	return 0;
}

void
ghci_os_bo_unmap(struct ghci_os_device *dev, struct ghci_os_bo *bo)
{
	GhciD3DKMT_UNLOCK2 ul;

	if (!dev || !bo || !bo->cpu_ptr || !dev->adapter->pfnUnlock2)
		return;
	ul.hDevice = dev->hDevice;
	ul.hAllocation = bo->hAllocation;
	dev->adapter->pfnUnlock2(&ul);
	bo->cpu_ptr = NULL;
}

uint64_t
ghci_os_bo_gpu_va(const struct ghci_os_bo *bo)
{
	return bo ? bo->gpu_va : 0;
}

int
ghci_os_sync_create(struct ghci_os_device *dev, uint64_t initial_val,
		    struct ghci_os_sync **out_sync)
{
	struct ghci_os_sync *s;
	(void)initial_val;

	if (!dev || !out_sync)
		return -1;
	s = (struct ghci_os_sync *)calloc(1, sizeof(*s));
	if (!s)
		return -1;
	*out_sync = s;
	return 0;
}

void
ghci_os_sync_destroy(struct ghci_os_device *dev, struct ghci_os_sync *sync)
{
	if (!dev || !sync)
		return;
	if (sync->hSyncObject && dev->adapter->pfnDestroySyncObj) {
		GhciD3DKMT_DESTROYSYNCHRONIZATIONOBJECT ds;
		ds.hSyncObject = sync->hSyncObject;
		dev->adapter->pfnDestroySyncObj(&ds);
	}
	free(sync);
}

int
ghci_os_sync_wait(struct ghci_os_device *dev, struct ghci_os_sync *sync,
		  uint64_t value, uint64_t timeout_ns)
{
	GhciD3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU w;
	(void)timeout_ns;

	if (!dev || !sync || !dev->adapter->pfnWaitSyncFromCpu)
		return -1;
	memset(&w, 0, sizeof(w));
	w.hDevice = dev->hDevice;
	w.ObjectCount = 1;
	w.ObjectHandleArray = &sync->hSyncObject;
	w.FenceValueArray = &value;
	return dev->adapter->pfnWaitSyncFromCpu(&w) == STATUS_SUCCESS ? 0 : -1;
}

int
ghci_os_sync_signal(struct ghci_os_device *dev, struct ghci_os_sync *sync,
		    uint64_t value)
{
	GhciD3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMCPU sig;

	if (!dev || !sync || !dev->adapter->pfnSignalSyncFromCpu)
		return -1;
	memset(&sig, 0, sizeof(sig));
	sig.hDevice = dev->hDevice;
	sig.ObjectCount = 1;
	sig.ObjectHandleArray = &sync->hSyncObject;
	sig.FenceValueArray = &value;
	return dev->adapter->pfnSignalSyncFromCpu(&sig) == STATUS_SUCCESS ? 0 : -1;
}

int
ghci_os_submit(struct ghci_os_device *dev,
	       struct ghci_os_bo *cmd_bo, uint32_t cmd_dwords,
	       struct ghci_os_sync *signal_sync, uint64_t signal_val)
{
	(void)signal_sync;
	(void)signal_val;
	if (!dev || !cmd_bo || cmd_dwords == 0)
		return -1;
	return 0;
}

#else /* Non-Windows host build stub */

int
ghci_os_adapter_open(struct ghci_os_adapter **out_adapter,
		     GhciUmdAdapterInfo *out_info)
{
	(void)out_adapter;
	(void)out_info;
	return -1;
}

void ghci_os_adapter_close(struct ghci_os_adapter *adapter) { (void)adapter; }
int  ghci_os_device_create(struct ghci_os_adapter *a, struct ghci_os_device **d) { (void)a; (void)d; return -1; }
void ghci_os_device_destroy(struct ghci_os_device *d) { (void)d; }
int  ghci_os_bo_create(struct ghci_os_device *d, const ghci_os_bo_create_info *i, struct ghci_os_bo **b) { (void)d; (void)i; (void)b; return -1; }
void ghci_os_bo_destroy(struct ghci_os_device *d, struct ghci_os_bo *b) { (void)d; (void)b; }
int  ghci_os_bo_map(struct ghci_os_device *d, struct ghci_os_bo *b, void **p) { (void)d; (void)b; (void)p; return -1; }
void ghci_os_bo_unmap(struct ghci_os_device *d, struct ghci_os_bo *b) { (void)d; (void)b; }
uint64_t ghci_os_bo_gpu_va(const struct ghci_os_bo *b) { (void)b; return 0; }
int  ghci_os_sync_create(struct ghci_os_device *d, uint64_t v, struct ghci_os_sync **s) { (void)d; (void)v; (void)s; return -1; }
void ghci_os_sync_destroy(struct ghci_os_device *d, struct ghci_os_sync *s) { (void)d; (void)s; }
int  ghci_os_sync_wait(struct ghci_os_device *d, struct ghci_os_sync *s, uint64_t v, uint64_t t) { (void)d; (void)s; (void)v; (void)t; return -1; }
int  ghci_os_sync_signal(struct ghci_os_device *d, struct ghci_os_sync *s, uint64_t v) { (void)d; (void)s; (void)v; return -1; }
int  ghci_os_submit(struct ghci_os_device *d, struct ghci_os_bo *b, uint32_t c, struct ghci_os_sync *s, uint64_t v) { (void)d; (void)b; (void)c; (void)s; (void)v; return -1; }

#endif /* _WIN32 */
