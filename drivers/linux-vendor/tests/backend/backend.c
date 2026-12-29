/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Software GPU test backend compiled in the mirrored driver world.
 *
 * Implements drv_gpu_ops with physical-memory backed resources, asynchronous
 * worker-completed jobs, recovery hooks, image/allocation sharing, fence
 * capability advertisement, and minimal display event counters so the Linux
 * shim can be exercised end-to-end inside QEMU without GPU hardware.
 */

#include <stddef.h>
#include <stdint.h>
#include <uapi/errno.h>
#include <uapi/gpu.h>
#include <uapi/gpu-allocation.h>
#include <uapi/gpu-display.h>
#include <uapi/gpu-fence.h>
#include <uapi/gpu-job.h>
#include <drivers/gpu/gpu.h>
#include <drivers/kapi/atomic.h>
#include <drivers/kapi/clock.h>
#include <drivers/kapi/kcrt.h>
#include <drivers/kapi/kmem.h>
#include <drivers/kapi/lock.h>
#include <drivers/kapi/page.h>
#include <drivers/kapi/pmem.h>
#include <drivers/kapi/sched-priority.h>
#include <drivers/kapi/thread.h>
#include <drivers/kapi/waitq.h>

#include "test-bridge.h"

/* Maximum number of resources allowed per open test session. */
#define TEST_GPU_MAX_RESOURCES		256U

/* Maximum single resource size in bytes (16 MiB). */
#define TEST_GPU_MAX_RESOURCE_BYTES	(16ULL * 1024ULL * 1024ULL)

/* Maximum worker stop polling wait on backend teardown (ms). */
#define TEST_GPU_STOP_WAIT_MS		5000U

/*
 * Reference-counted physical memory backing shared between session resources
 * and exported capabilities.  Freed via kern_pmem_free() when refs drops to 0.
 */
struct test_backing {
	refcount_t refs;
	struct kern_pmem run;
	void *view;
	size_t bytes;
	size_t alloc_bytes;
};

/*
 * One resource owned by an open GPU session.
 */
struct test_resource {
	struct test_backing *backing;
	uint32_t resource_id;
	uint32_t flags;
};

/*
 * One reserved or queued asynchronous job tracked by the worker thread.
 */
struct test_job {
	struct test_job *next;
	struct test_session *session;
	struct drv_gpu_completion *completion;
	uint64_t due_ticks;
	unsigned queued;
};

/*
 * Per-open backend session state.  Protected by device->lock where read by
 * the completion worker thread.
 */
struct test_session {
	struct test_device *device;
	unsigned draining;
	unsigned stopping;
};

/*
 * Singleton software GPU device registered with drv_gpu_register().
 *
 * device->lock protects jobs_head, worker_stop, job_delay_ms, job_hold,
 * faulted, next_resource_id, display_sequence, and display_events_calls.
 */
struct test_device {
	struct drv_gpu_device *gpu;
	struct spinlock lock;
	struct wait_queue work_wq;
	struct thread *worker;
	unsigned worker_stop;
	unsigned job_delay_ms;
	unsigned job_hold;
	unsigned faulted;
	struct test_job *jobs_head;
	uint64_t dma_max_address;
	uint32_t next_resource_id;
	uint64_t display_sequence;
	uint64_t display_events_calls;
};

static int test_open(void *priv, void **session_out);
static void test_close(void *priv, void *session_ptr);
static int test_get_info(void *priv, void *session_ptr, struct gpu_info *info);
static int test_alloc_backing(struct test_device *dev, uint64_t bytes, struct test_backing **result);
static void test_backing_put(struct test_backing *backing);
static int test_resource_create(void *priv, void *session_ptr, const struct gpu_resource_create *req, void **obj_out);
static int test_blob_create(void *priv, void *session_ptr, const struct gpu_blob_create *req, void **obj_out, uint32_t *id_out);
static void test_resource_destroy(void *priv, void *session_ptr, void *obj);
static int test_resource_read(void *priv, void *session_ptr, void *obj, uint64_t offset, void *dst, uint32_t bytes);
static int test_resource_write(void *priv, void *session_ptr, void *obj, uint64_t offset, const void *src, uint32_t bytes);
static int test_command(void *priv, void *session_ptr, const void *data, uint32_t bytes);
static int test_resource_map(void *priv, void *session_ptr, void *obj, struct drv_gpu_mapping *mapping);
static int test_cmd_submit(void *priv, void *session_ptr, const void *data, uint32_t bytes, uint32_t flags, uint32_t timeline, struct drv_gpu_completion *completion);
static void test_cmd_drain(void *priv, void *session_ptr);
static int test_job_reserve(void *priv, void *session_ptr, uint32_t timeline, struct drv_gpu_completion *completion, void **token_out);
static int test_job_commit(void *priv, void *session_ptr, void *token, struct drv_gpu_completion *completion);
static int test_job_cancel(void *priv, void *session_ptr, void *token, struct drv_gpu_completion *completion, unsigned fault);
static int test_stop_begin(void *priv, void *session_ptr, int reason);
static int test_stop_poll(void *priv, void *session_ptr);
static void test_fault(void *priv, int reason);
static int test_reset(void *priv);
static int test_share_export(void *priv, void *session_ptr, void *obj, const struct gpu_image_descriptor *image, void **shared_out);
static void test_share_release(void *priv, void *shared_obj);
static int test_share_import(void *priv, void *session_ptr, void *shared_obj, uint32_t flags, void **obj_out, uint32_t *id_out);
static int test_disp_query(void *priv, void *session_ptr, struct gpu_display_info *info);
static int test_disp_mode(void *priv, void *session_ptr, struct gpu_display_mode *mode);
static int test_disp_claim(void *priv, void *session_ptr, struct gpu_display_claim *claim);
static int test_disp_release(void *priv, void *session_ptr, const struct gpu_display_release *rel);
static int test_disp_present(void *priv, void *session_ptr, void *obj, struct gpu_display_present *pres);
static int test_disp_wait(void *priv, void *session_ptr, struct gpu_display_wait *wait);
static int test_disp_events(void *priv, void *session_ptr, uint64_t *sequence);
static void test_worker_main(void *arg);

/* Singleton active test device instance; set in start and cleared in stop. */
static struct test_device *g_test_dev;

/* Command submission and drain callbacks for asynchronous completion tests. */
static const struct drv_gpu_command_ops test_command_ops = {
	.submit = test_cmd_submit,
	.drain = test_cmd_drain
};

/* Supervised job reservation, commit, and cancel callbacks. */
static const struct drv_gpu_job_ops test_job_ops = {
	.reserve = test_job_reserve,
	.commit = test_job_commit,
	.cancel = test_job_cancel,
	.capacity = NULL,
	.command = NULL
};

/* Hardware recovery callbacks so close exercises monitor start and drain. */
static const struct drv_gpu_recovery_ops test_recovery_ops = {
	.stop_begin = test_stop_begin,
	.stop_poll = test_stop_poll,
	.fault = test_fault,
	.reset = test_reset,
	.isolate = NULL
};

/* Image and allocation capability sharing callbacks. */
static const struct drv_gpu_share_ops test_share_ops = {
	.export_resource = test_share_export,
	.release = test_share_release,
	.import_resource = test_share_import,
	.get_scanout_backing = NULL,
	.get_allocation_backing = NULL
};

/* Minimal display operations exposing events() for POLLPRI tests. */
static const struct drv_gpu_display_ops test_display_ops = {
	.query = test_disp_query,
	.mode = test_disp_mode,
	.claim = test_disp_claim,
	.release = test_disp_release,
	.present = test_disp_present,
	.wait = test_disp_wait,
	.events = test_disp_events
};

/* Complete drv_gpu_ops table registered with ikvf core. */
static const struct drv_gpu_ops test_gpu_ops = {
	.version = DRV_GPU_INTERFACE_VERSION,
	.size = sizeof(struct drv_gpu_ops),
	.capabilities = GPU_CAP_RESOURCE |
			GPU_CAP_BLOB |
			GPU_CAP_TRANSFER |
			GPU_CAP_COMMAND |
			GPU_CAP_MAPPING |
			GPU_CAP_NOTIFICATION |
			GPU_CAP_JOB |
			GPU_CAP_SHARE |
			GPU_CAP_ALLOCATION_SHARE |
			GPU_CAP_FENCE |
			GPU_CAP_DISPLAY |
			GPU_CAP_DISPLAY_EVENTS,
	.reserved = 0U,
	.open = test_open,
	.close = test_close,
	.get_info = test_get_info,
	.resource_create = test_resource_create,
	.resource_destroy = test_resource_destroy,
	.get_capset = NULL,
	.blob_create = test_blob_create,
	.resource_read = test_resource_read,
	.resource_write = test_resource_write,
	.command = test_command,
	.present = NULL,
	.resource_map = test_resource_map,
	.blob_create_placed = NULL,
	.display = &test_display_ops,
	.share = &test_share_ops,
	.commands = &test_command_ops,
	.scanout = NULL,
	.jobs = &test_job_ops,
	.recovery = &test_recovery_ops,
	.layouts = NULL,
	.service = NULL
};

/*
 * Allocates the software GPU device, starts its job completion worker thread,
 * and registers /dev/gpu0 with the IKVF core.
 */
int
ikvf_test_backend_start(
	unsigned long long dma_max_address)
{
	struct test_device *dev;
	unsigned long irq;
	int error;
	int reap;
	uint64_t deadline;

	/* Refuses a second concurrent test device instance. */
	if (g_test_dev != NULL)
		return EBUSY;

	/* Allocates and initializes device state. */
	dev = kern_calloc(1U, sizeof(*dev));
	if (dev == NULL)
		return ENOMEM;

	spin_init(&dev->lock, LOCK_RANK_DEVICE, "ikvf-test-dev");
	waitq_init(&dev->work_wq, "ikvf-test-work");
	dev->dma_max_address = (uint64_t)dma_max_address;
	dev->job_delay_ms = 2U;
	dev->next_resource_id = 1U;
	dev->display_sequence = 1U;

	/* Creates the asynchronous job completion worker thread. */
	error = kthread_create(test_worker_main,
			       dev,
			       SCHED_PRIORITY_DEFAULT,
			       &dev->worker);
	if (error != 0) {
		kern_free(dev);
		return error;
	}

	thread_start(dev->worker);

	/* Registers the software backend with the GPU framework. */
	error = drv_gpu_register(&test_gpu_ops, dev, &dev->gpu);
	if (error != 0) {
		irq = spin_lock_irqsave(&dev->lock);

		dev->worker_stop = 1U;
		waitq_wake_all(&dev->work_wq);

		spin_unlock_irqrestore(&dev->lock, irq);

		deadline = clock_ticks() + kern_ms_to_ticks(TEST_GPU_STOP_WAIT_MS);
		for (;;) {
			reap = thread_wait(dev->worker, NULL);
			if (reap != EBUSY)
				break;
			if (clock_ticks() >= deadline)
				break;
			kern_thread_sleep_until(clock_ticks() + kern_ms_to_ticks(1U));
		}

		kern_free(dev);
		return error;
	}

	g_test_dev = dev;

	/* Succeeded: /dev/gpu0 is live and backed by the test device. */
	return 0;
}

/*
 * Unregisters /dev/gpu0, stops the completion worker thread, and frees the
 * software GPU device.  Returns EBUSY if opens or shared handles remain.
 */
int
ikvf_test_backend_stop(void)
{
	struct test_device *dev;
	unsigned long irq;
	uint64_t deadline;
	int error;
	int reap;

	/* Ignores stop when no device is registered. */
	dev = g_test_dev;
	if (dev == NULL)
		return 0;

	/* Releases /dev/gpu0 first; returns EBUSY while sessions remain open. */
	error = drv_gpu_unregister(dev->gpu);
	if (error != 0)
		return error;

	g_test_dev = NULL;

	/* Signals the worker thread to stop and waits for it to exit. */
	irq = spin_lock_irqsave(&dev->lock);

	dev->worker_stop = 1U;
	dev->job_hold = 0U;
	waitq_wake_all(&dev->work_wq);

	spin_unlock_irqrestore(&dev->lock, irq);

	deadline = clock_ticks() + kern_ms_to_ticks(TEST_GPU_STOP_WAIT_MS);
	for (;;) {
		reap = thread_wait(dev->worker, NULL);
		if (reap != EBUSY)
			break;
		if (clock_ticks() >= deadline)
			break;
		kern_thread_sleep_until(clock_ticks() + kern_ms_to_ticks(1U));
	}

	kern_free(dev);

	/* Succeeded: backend device and worker are fully retired. */
	return 0;
}

/*
 * Publishes a device-wide error to all open sessions via drv_gpu_report_error().
 */
void
ikvf_test_backend_report_error(
	int error)
{
	struct test_device *dev;
	unsigned long irq;

	dev = g_test_dev;
	if (dev == NULL || dev->gpu == NULL)
		return;

	/* Marks the backend faulted so pending jobs terminate promptly. */
	irq = spin_lock_irqsave(&dev->lock);

	dev->faulted = 1U;
	dev->job_hold = 0U;
	waitq_wake_all(&dev->work_wq);

	spin_unlock_irqrestore(&dev->lock, irq);

	drv_gpu_report_error(dev->gpu, error);
}

/*
 * Configures the simulated job completion delay in milliseconds.
 */
void
ikvf_test_backend_set_job_delay_ms(
	unsigned int milliseconds)
{
	struct test_device *dev;
	unsigned long irq;

	dev = g_test_dev;
	if (dev == NULL)
		return;

	/* Updates job latency under the device lock. */
	irq = spin_lock_irqsave(&dev->lock);

	dev->job_delay_ms = milliseconds;

	spin_unlock_irqrestore(&dev->lock, irq);
}

/*
 * Holds or releases worker job completions for deterministic timing tests.
 */
void
ikvf_test_backend_set_job_hold(
	int hold)
{
	struct test_device *dev;
	unsigned long irq;

	dev = g_test_dev;
	if (dev == NULL)
		return;

	/* Toggles job hold state and wakes the worker when releasing. */
	irq = spin_lock_irqsave(&dev->lock);

	dev->job_hold = hold != 0 ? 1U : 0U;
	if (dev->job_hold == 0U)
		waitq_wake_all(&dev->work_wq);

	spin_unlock_irqrestore(&dev->lock, irq);
}

/*
 * Returns how many times display->events() was invoked by gpu_poll() or ioctls.
 */
unsigned long long
ikvf_test_backend_display_events_count(void)
{
	struct test_device *dev;
	unsigned long irq;
	uint64_t count;

	dev = g_test_dev;
	if (dev == NULL)
		return 0ULL;

	/* Reads the invocation counter under the device lock. */
	irq = spin_lock_irqsave(&dev->lock);

	count = dev->display_events_calls;

	spin_unlock_irqrestore(&dev->lock, irq);

	/* Reports the observed call count. */
	return (unsigned long long)count;
}

/*
 * Increments the display topology sequence and notifies listeners via
 * drv_gpu_display_changed().
 */
unsigned long long
ikvf_test_backend_bump_display_seq(void)
{
	struct test_device *dev;
	unsigned long irq;
	uint64_t seq;

	dev = g_test_dev;
	if (dev == NULL || dev->gpu == NULL)
		return 0ULL;

	/* Advances the sequence before notifying outside the lock. */
	irq = spin_lock_irqsave(&dev->lock);

	dev->display_sequence++;
	seq = dev->display_sequence;

	spin_unlock_irqrestore(&dev->lock, irq);

	drv_gpu_display_changed(dev->gpu, seq);

	/* Reports the new display topology sequence. */
	return (unsigned long long)seq;
}

/* Allocates one per-open session record. */
static int
test_open(
	void *priv,
	void **session_out)
{
	struct test_session *session;

	session = kern_calloc(1U, sizeof(*session));
	if (session == NULL)
		return ENOMEM;

	session->device = (struct test_device *)priv;
	*session_out = session;

	/* Succeeded: new session is ready. */
	return 0;
}

/* Frees one session record after core drain and resource destruction. */
static void
test_close(
	void *priv,
	void *session_ptr)
{
	(void)priv;

	kern_free(session_ptr);
}

/* Populates GPU_GET_INFO metadata for the software test backend. */
static int
test_get_info(
	void *priv,
	void *session_ptr,
	struct gpu_info *info)
{
	(void)priv;
	(void)session_ptr;

	info->capabilities = test_gpu_ops.capabilities;
	info->max_resources = TEST_GPU_MAX_RESOURCES;
	info->max_resource_bytes = TEST_GPU_MAX_RESOURCE_BYTES;
	kern_snprintf(info->driver_name, sizeof(info->driver_name), "ikvf-test");

	/* Succeeded: info populated. */
	return 0;
}

/* Allocates one reference-counted physical-memory backing for a resource. */
static int
test_alloc_backing(
	struct test_device *dev,
	uint64_t bytes,
	struct test_backing **result)
{
	struct test_backing *backing;
	size_t alloc_bytes;
	int error;

	*result = NULL;
	if (bytes == 0U || bytes > TEST_GPU_MAX_RESOURCE_BYTES)
		return EINVAL;

	alloc_bytes = (size_t)((bytes + (KERN_PAGE_SIZE - 1U)) &
			       ~(uint64_t)(KERN_PAGE_SIZE - 1U));

	backing = kern_calloc(1U, sizeof(*backing));
	if (backing == NULL)
		return ENOMEM;

	error = kern_pmem_alloc_limited(alloc_bytes,
					KERN_PAGE_SIZE,
					dev->dma_max_address,
					0U,
					&backing->run);
	if (error != 0) {
		kern_free(backing);
		return error;
	}

	backing->view = kern_pmem_to_kernel(backing->run.paddr);
	if (backing->view == NULL) {
		(void)kern_pmem_free(&backing->run);
		kern_free(backing);
		return EIO;
	}

	kern_memset(backing->view, 0, alloc_bytes);
	refcount_init(&backing->refs, 1U);
	backing->bytes = (size_t)bytes;
	backing->alloc_bytes = alloc_bytes;
	*result = backing;

	/* Succeeded: physical memory backing is zeroed and ready. */
	return 0;
}

/* Releases one reference on backing and frees its DMA run on the final put. */
static void
test_backing_put(
	struct test_backing *backing)
{
	int last;

	if (backing == NULL)
		return;

	last = refcount_put(&backing->refs);
	if (last == 0)
		return;

	(void)kern_pmem_free(&backing->run);
	kern_free(backing);
}

/* Allocates one storage resource backed by kern_pmem. */
static int
test_resource_create(
	void *priv,
	void *session_ptr,
	const struct gpu_resource_create *req,
	void **obj_out)
{
	struct test_device *dev;
	struct test_backing *backing;
	struct test_resource *res;
	unsigned long irq;
	int error;

	(void)session_ptr;
	dev = (struct test_device *)priv;

	error = test_alloc_backing(dev, req->bytes, &backing);
	if (error != 0)
		return error;

	res = kern_calloc(1U, sizeof(*res));
	if (res == NULL) {
		test_backing_put(backing);
		return ENOMEM;
	}

	irq = spin_lock_irqsave(&dev->lock);

	res->resource_id = dev->next_resource_id++;

	spin_unlock_irqrestore(&dev->lock, irq);

	res->backing = backing;
	res->flags = req->flags;
	*obj_out = res;

	/* Succeeded: storage resource created. */
	return 0;
}

/* Allocates one shareable/mappable blob resource backed by kern_pmem. */
static int
test_blob_create(
	void *priv,
	void *session_ptr,
	const struct gpu_blob_create *req,
	void **obj_out,
	uint32_t *id_out)
{
	struct test_device *dev;
	struct test_backing *backing;
	struct test_resource *res;
	unsigned long irq;
	int error;

	(void)session_ptr;
	dev = (struct test_device *)priv;

	error = test_alloc_backing(dev, req->bytes, &backing);
	if (error != 0)
		return error;

	res = kern_calloc(1U, sizeof(*res));
	if (res == NULL) {
		test_backing_put(backing);
		return ENOMEM;
	}

	irq = spin_lock_irqsave(&dev->lock);

	res->resource_id = dev->next_resource_id++;

	spin_unlock_irqrestore(&dev->lock, irq);

	res->backing = backing;
	res->flags = req->flags;
	*obj_out = res;
	*id_out = res->resource_id;

	/* Succeeded: blob resource created. */
	return 0;
}

/* Destroys a session resource and drops its backing reference. */
static void
test_resource_destroy(
	void *priv,
	void *session_ptr,
	void *obj)
{
	struct test_resource *res;

	(void)priv;
	(void)session_ptr;

	res = (struct test_resource *)obj;
	if (res == NULL)
		return;

	test_backing_put(res->backing);
	kern_free(res);
}

/* Copies bytes from a resource's physical backing into dst. */
static int
test_resource_read(
	void *priv,
	void *session_ptr,
	void *obj,
	uint64_t offset,
	void *dst,
	uint32_t bytes)
{
	struct test_resource *res;
	uint8_t *base;

	(void)priv;
	(void)session_ptr;

	res = (struct test_resource *)obj;
	if (offset > res->backing->alloc_bytes ||
	    (uint64_t)bytes > res->backing->alloc_bytes - offset)
		return EINVAL;

	base = (uint8_t *)kern_pmem_to_kernel(res->backing->run.paddr + (kern_physaddr_t)offset);
	if (base == NULL)
		return EIO;

	kern_memcpy(dst, base, bytes);

	/* Succeeded: bytes read from resource backing. */
	return 0;
}

/* Copies bytes from src into a resource's physical backing. */
static int
test_resource_write(
	void *priv,
	void *session_ptr,
	void *obj,
	uint64_t offset,
	const void *src,
	uint32_t bytes)
{
	struct test_resource *res;
	uint8_t *base;

	(void)priv;
	(void)session_ptr;

	res = (struct test_resource *)obj;
	if (offset > res->backing->alloc_bytes ||
	    (uint64_t)bytes > res->backing->alloc_bytes - offset)
		return EINVAL;

	base = (uint8_t *)kern_pmem_to_kernel(res->backing->run.paddr + (kern_physaddr_t)offset);
	if (base == NULL)
		return EIO;

	kern_memcpy(base, src, bytes);

	/* Succeeded: bytes written into resource backing. */
	return 0;
}

/* Accepts a synchronous command payload as a no-op. */
static int
test_command(
	void *priv,
	void *session_ptr,
	const void *data,
	uint32_t bytes)
{
	(void)priv;
	(void)session_ptr;
	(void)data;
	(void)bytes;

	/* Succeeded: test command accepted. */
	return 0;
}

/* Returns the physical bus address, kernel view, and page-aligned size of obj. */
static int
test_resource_map(
	void *priv,
	void *session_ptr,
	void *obj,
	struct drv_gpu_mapping *mapping)
{
	struct test_resource *res;

	(void)priv;
	(void)session_ptr;

	res = (struct test_resource *)obj;
	mapping->physical = (uint64_t)res->backing->run.paddr;
	mapping->address = res->backing->view;
	mapping->bytes = (uint64_t)res->backing->alloc_bytes;
	mapping->attributes = 0U;

	/* Succeeded: stable RAM mapping view populated. */
	return 0;
}

/* Queues one asynchronous command completion for the worker thread. */
static int
test_cmd_submit(
	void *priv,
	void *session_ptr,
	const void *data,
	uint32_t bytes,
	uint32_t flags,
	uint32_t timeline,
	struct drv_gpu_completion *completion)
{
	struct test_device *dev;
	struct test_session *session;
	struct test_job *job;
	unsigned long irq;
	uint64_t delay_ticks;

	(void)data;
	(void)bytes;
	(void)flags;
	(void)timeline;

	dev = (struct test_device *)priv;
	session = (struct test_session *)session_ptr;

	job = kern_calloc(1U, sizeof(*job));
	if (job == NULL)
		return ENOMEM;

	job->session = session;
	job->completion = completion;
	job->queued = 1U;

	irq = spin_lock_irqsave(&dev->lock);

	delay_ticks = kern_ms_to_ticks(dev->job_delay_ms);
	job->due_ticks = clock_ticks() + delay_ticks;
	job->next = dev->jobs_head;
	dev->jobs_head = job;
	waitq_wake_all(&dev->work_wq);

	spin_unlock_irqrestore(&dev->lock, irq);

	/* Succeeded: completion queued for worker delivery. */
	return 0;
}

/* Waits until every queued job for session has completed. */
static void
test_cmd_drain(
	void *priv,
	void *session_ptr)
{
	struct test_device *dev;
	struct test_session *session;
	struct test_job *cursor;
	unsigned long irq;
	uint64_t seq;
	unsigned pending;

	dev = (struct test_device *)priv;
	session = (struct test_session *)session_ptr;

	irq = spin_lock_irqsave(&dev->lock);

	session->draining = 1U;
	waitq_wake_all(&dev->work_wq);

	for (;;) {
		pending = 0U;
		for (cursor = dev->jobs_head; cursor != NULL; cursor = cursor->next) {
			if (cursor->session == session) {
				pending = 1U;
				break;
			}
		}

		if (pending == 0U)
			break;

		seq = waitq_sequence(&dev->work_wq);
		(void)waitq_sleep(&dev->work_wq, &dev->lock, seq, 0ULL, 0U);
	}

	spin_unlock_irqrestore(&dev->lock, irq);
}

/* Reserves storage for one supervised GPU job before submission. */
static int
test_job_reserve(
	void *priv,
	void *session_ptr,
	uint32_t timeline,
	struct drv_gpu_completion *completion,
	void **token_out)
{
	struct test_job *job;

	(void)priv;
	(void)timeline;

	job = kern_calloc(1U, sizeof(*job));
	if (job == NULL)
		return ENOMEM;

	job->session = (struct test_session *)session_ptr;
	job->completion = completion;
	job->queued = 0U;
	*token_out = job;

	/* Succeeded: job reservation allocated. */
	return 0;
}

/* Commits a reserved job into the worker queue. */
static int
test_job_commit(
	void *priv,
	void *session_ptr,
	void *token,
	struct drv_gpu_completion *completion)
{
	struct test_device *dev;
	struct test_job *job;
	unsigned long irq;
	uint64_t delay_ticks;

	(void)session_ptr;
	dev = (struct test_device *)priv;
	job = (struct test_job *)token;

	if (job == NULL || job->completion != completion || job->queued != 0U)
		return EINVAL;

	irq = spin_lock_irqsave(&dev->lock);

	delay_ticks = kern_ms_to_ticks(dev->job_delay_ms);
	job->due_ticks = clock_ticks() + delay_ticks;
	job->queued = 1U;
	job->next = dev->jobs_head;
	dev->jobs_head = job;
	waitq_wake_all(&dev->work_wq);

	spin_unlock_irqrestore(&dev->lock, irq);

	/* Succeeded: reserved job committed to worker queue. */
	return 0;
}

/* Cancels a reserved job normally or with fault completion. */
static int
test_job_cancel(
	void *priv,
	void *session_ptr,
	void *token,
	struct drv_gpu_completion *completion,
	unsigned fault)
{
	struct test_job *job;

	(void)priv;
	(void)session_ptr;

	job = (struct test_job *)token;
	if (job == NULL || job->completion != completion || job->queued != 0U)
		return EINVAL;

	if (fault != 0U)
		drv_gpu_complete(completion, EIO);

	kern_free(job);

	/* Succeeded: reservation canceled. */
	return 0;
}

/* Begins asynchronous stop of any remaining work owned by session. */
static int
test_stop_begin(
	void *priv,
	void *session_ptr,
	int reason)
{
	struct test_device *dev;
	struct test_session *session;
	unsigned long irq;

	(void)reason;
	dev = (struct test_device *)priv;
	session = (struct test_session *)session_ptr;

	irq = spin_lock_irqsave(&dev->lock);

	session->stopping = 1U;
	waitq_wake_all(&dev->work_wq);

	spin_unlock_irqrestore(&dev->lock, irq);

	/* Succeeded: stop requested for session. */
	return 0;
}

/* Polls whether all queued jobs belonging to session have retired. */
static int
test_stop_poll(
	void *priv,
	void *session_ptr)
{
	struct test_device *dev;
	struct test_session *session;
	struct test_job *cursor;
	unsigned long irq;
	int pending;

	dev = (struct test_device *)priv;
	session = (struct test_session *)session_ptr;
	pending = 0;

	irq = spin_lock_irqsave(&dev->lock);

	for (cursor = dev->jobs_head; cursor != NULL; cursor = cursor->next) {
		if (cursor->session == session) {
			pending = 1;
			break;
		}
	}

	spin_unlock_irqrestore(&dev->lock, irq);

	if (pending != 0)
		return EAGAIN;

	/* Succeeded: no queued work remains for session. */
	return 0;
}

/* Arms device-wide fault quarantine so pending work ends promptly. */
static void
test_fault(
	void *priv,
	int reason)
{
	struct test_device *dev;
	unsigned long irq;

	(void)reason;
	dev = (struct test_device *)priv;

	irq = spin_lock_irqsave(&dev->lock);

	dev->faulted = 1U;
	dev->job_hold = 0U;
	waitq_wake_all(&dev->work_wq);

	spin_unlock_irqrestore(&dev->lock, irq);
}

/* Resets the software test device back to healthy state. */
static int
test_reset(
	void *priv)
{
	struct test_device *dev;
	unsigned long irq;

	dev = (struct test_device *)priv;

	irq = spin_lock_irqsave(&dev->lock);

	dev->faulted = 0U;

	spin_unlock_irqrestore(&dev->lock, irq);

	/* Succeeded: software device reset complete. */
	return 0;
}

/* Exports an independent backing reference for image or allocation sharing. */
static int
test_share_export(
	void *priv,
	void *session_ptr,
	void *obj,
	const struct gpu_image_descriptor *image,
	void **shared_out)
{
	struct test_resource *res;

	(void)priv;
	(void)session_ptr;
	(void)image;

	res = (struct test_resource *)obj;
	if (res == NULL || res->backing == NULL)
		return EINVAL;

	refcount_get(&res->backing->refs);
	*shared_out = res->backing;

	/* Succeeded: exported capability owns an independent backing reference. */
	return 0;
}

/* Drops the backing reference held by an exported capability. */
static void
test_share_release(
	void *priv,
	void *shared_obj)
{
	(void)priv;

	test_backing_put((struct test_backing *)shared_obj);
}

/* Imports an exported backing into a new resource owned by session_ptr. */
static int
test_share_import(
	void *priv,
	void *session_ptr,
	void *shared_obj,
	uint32_t flags,
	void **obj_out,
	uint32_t *id_out)
{
	struct test_device *dev;
	struct test_backing *backing;
	struct test_resource *res;
	unsigned long irq;

	(void)session_ptr;
	(void)flags;

	dev = (struct test_device *)priv;
	backing = (struct test_backing *)shared_obj;
	if (backing == NULL)
		return EINVAL;

	res = kern_calloc(1U, sizeof(*res));
	if (res == NULL)
		return ENOMEM;

	refcount_get(&backing->refs);
	res->backing = backing;

	irq = spin_lock_irqsave(&dev->lock);

	res->resource_id = dev->next_resource_id++;

	spin_unlock_irqrestore(&dev->lock, irq);

	*obj_out = res;
	*id_out = res->resource_id;

	/* Succeeded: imported resource retains the shared backing. */
	return 0;
}

/* Reports one virtual display output for minimal display-event testing. */
static int
test_disp_query(
	void *priv,
	void *session_ptr,
	struct gpu_display_info *info)
{
	(void)priv;
	(void)session_ptr;

	info->count = 1U;
	if (info->index == GPU_DISPLAY_COUNT_ONLY)
		return 0;

	if (info->index != 0U)
		return ENOENT;

	info->display_id = 1U;
	info->flags = GPU_DISPLAY_CONNECTED;
	info->plane_count = 1U;
	info->formats = GPU_DISPLAY_FORMAT_BGRA8888;
	info->generation = 1U;
	info->max_frame_bytes = 640U * 480U * 4U;
	info->current_width = 640U;
	info->current_height = 480U;
	info->preferred_width = 640U;
	info->preferred_height = 480U;
	info->max_width = 640U;
	info->max_height = 480U;
	info->refresh_millihz = 60000U;
	kern_snprintf(info->name, sizeof(info->name), "ikvf-test-0");

	/* Succeeded: virtual display snapshot filled. */
	return 0;
}

/* Rejects display mode enumeration/validation on the minimal test display. */
static int
test_disp_mode(
	void *priv,
	void *session_ptr,
	struct gpu_display_mode *mode)
{
	(void)priv;
	(void)session_ptr;
	(void)mode;

	return EOPNOTSUPP;
}

/* Rejects display plane claims on the minimal test display. */
static int
test_disp_claim(
	void *priv,
	void *session_ptr,
	struct gpu_display_claim *claim)
{
	(void)priv;
	(void)session_ptr;
	(void)claim;

	return EOPNOTSUPP;
}

/* Rejects display lease releases on the minimal test display. */
static int
test_disp_release(
	void *priv,
	void *session_ptr,
	const struct gpu_display_release *rel)
{
	(void)priv;
	(void)session_ptr;
	(void)rel;

	return EOPNOTSUPP;
}

/* Rejects display presentation on the minimal test display. */
static int
test_disp_present(
	void *priv,
	void *session_ptr,
	void *obj,
	struct gpu_display_present *pres)
{
	(void)priv;
	(void)session_ptr;
	(void)obj;
	(void)pres;

	return EOPNOTSUPP;
}

/* Rejects display wait on the minimal test display. */
static int
test_disp_wait(
	void *priv,
	void *session_ptr,
	struct gpu_display_wait *wait)
{
	(void)priv;
	(void)session_ptr;
	(void)wait;

	return EOPNOTSUPP;
}

/* Returns the current display topology sequence and increments the call counter. */
static int
test_disp_events(
	void *priv,
	void *session_ptr,
	uint64_t *sequence)
{
	struct test_device *dev;
	unsigned long irq;

	(void)session_ptr;
	dev = (struct test_device *)priv;

	irq = spin_lock_irqsave(&dev->lock);

	dev->display_events_calls++;
	*sequence = dev->display_sequence;

	spin_unlock_irqrestore(&dev->lock, irq);

	/* Succeeded: nonblocking topology sequence sampled. */
	return 0;
}

/* Worker thread delivering asynchronous job completions after due_ticks. */
static void
test_worker_main(
	void *arg)
{
	struct test_device *dev;
	struct test_job **link;
	struct test_job *job;
	struct test_job *ready_head;
	struct test_job *next;
	unsigned long irq;
	uint64_t now;
	uint64_t earliest;
	uint64_t seq;
	int status;
	unsigned due_now;

	dev = (struct test_device *)arg;

	/* Loops until worker_stop is set and no queued jobs remain. */
	for (;;) {
		ready_head = NULL;
		earliest = 0ULL;

		irq = spin_lock_irqsave(&dev->lock);

		now = clock_ticks();
		link = &dev->jobs_head;
		while (*link != NULL) {
			job = *link;
			due_now = 0U;

			if (dev->faulted != 0U ||
			    dev->worker_stop != 0U ||
			    job->session->stopping != 0U) {
				due_now = 1U;
			} else if (job->session->draining != 0U ||
				   (dev->job_hold == 0U && now >= job->due_ticks)) {
				due_now = 1U;
			}

			if (due_now != 0U) {
				*link = job->next;
				job->next = ready_head;
				ready_head = job;
			} else {
				if (dev->job_hold == 0U) {
					if (earliest == 0ULL || job->due_ticks < earliest)
						earliest = job->due_ticks;
				}
				link = &job->next;
			}
		}

		if (ready_head == NULL) {
			if (dev->worker_stop != 0U) {
				spin_unlock_irqrestore(&dev->lock, irq);
				break;
			}

			seq = waitq_sequence(&dev->work_wq);
			(void)waitq_sleep(&dev->work_wq, &dev->lock, seq, earliest, 0U);
			spin_unlock_irqrestore(&dev->lock, irq);
			continue;
		}

		spin_unlock_irqrestore(&dev->lock, irq);

		/* Delivers completions outside dev->lock. */
		while (ready_head != NULL) {
			next = ready_head->next;
			status = 0;
			if (dev->faulted != 0U || ready_head->session->stopping != 0U)
				status = ECANCELED;

			drv_gpu_complete(ready_head->completion, status);
			kern_free(ready_head);
			ready_head = next;
		}

		/* Wakes any session draining its completions. */
		irq = spin_lock_irqsave(&dev->lock);

		waitq_wake_all(&dev->work_wq);

		spin_unlock_irqrestore(&dev->lock, irq);
	}
}
