// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_sched.c: drm_gpu_scheduler backend, polled fence completion timer,
 * fault handling, and GPU halt/reset recovery (ghci.md 3.3, 5.2, 10).
 */

#include <linux/slab.h>

#include <drm/drm_print.h>

#include "ghci_drv.h"

#define GHCI_POLL_INTERVAL_NS	(500ULL * NSEC_PER_USEC)
#define GHCI_JOB_TIMEOUT_MS	5000u

static const char *ghci_stub_get_driver_name(struct dma_fence *fence)
{
	return DRM_GHCI_DRIVER_NAME;
}

static const char *ghci_stub_get_timeline_name(struct dma_fence *fence)
{
	return "ghci_aborted";
}

static const struct dma_fence_ops ghci_stub_fence_ops = {
	.get_driver_name = ghci_stub_get_driver_name,
	.get_timeline_name = ghci_stub_get_timeline_name,
};

static struct dma_fence *ghci_make_aborted_fence(struct ghci_device *gdev,
						 int err)
{
	struct dma_fence *fence;

	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return ERR_PTR(-ENOMEM);

	dma_fence_init(fence, &ghci_stub_fence_ops, &gdev->fence_lock,
		       gdev->fence_context, 0);
	dma_fence_set_error(fence, err);
	dma_fence_signal(fence);
	return fence;
}

static struct dma_fence *ghci_sched_run_job(struct drm_sched_job *sched_job)
{
	struct ghci_job *job = to_ghci_job(sched_job);
	struct ghci_device *gdev = job->gdev;
	struct ghci_vm *vm = job->vm;
	struct ghci_hw_fence *hf;
	struct dma_fence *fence;
	bool emitted_any = false;
	u64 reset_epoch;
	u32 i;
	int ret = 0;

	if (!READ_ONCE(gdev->running) ||
	    READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE)
		return ghci_make_aborted_fence(gdev, -ECANCELED);

	/* Pre-allocate hardware fence before taking ring_lock or emitting any
	 * packet so we can never fail ENOMEM after packets enter the ring. */
	hf = ghci_hw_fence_alloc();
	if (!hf)
		return ghci_make_aborted_fence(gdev, -ENOMEM);

	mutex_lock(&gdev->ring_lock);
	if (!READ_ONCE(gdev->running) ||
	    READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
		mutex_unlock(&gdev->ring_lock);
		kfree(hf);
		return ghci_make_aborted_fence(gdev, -ECANCELED);
	}
	reset_epoch = atomic64_read(&gdev->reset_epoch);

	if (job->type == GHCI_JOB_VM_BIND) {
		ret = ghci_vm_emit_bind_locked(gdev, job, &emitted_any);
		if (ret && ret != -ETIMEDOUT && ret != -ECANCELED &&
		    ret != -ENODEV)
			WRITE_ONCE(vm->state, DRM_GHCI_VM_GUILTY);
	} else {
		bool use_sec = ghci_use_secondary_ring(gdev);
		bool need_bind = ghci_has_sessions(gdev) && job->num_chunks &&
				 gdev->active_session != vm->session_id;
		u64 est_dwords = (need_bind ? 2ULL : 0ULL) + 6ULL;

		if (use_sec) {
			est_dwords += (u64)job->num_chunks * 4ULL;
		} else {
			for (i = 0; i < job->num_chunks; i++)
				est_dwords += job->chunks[i].dwords;
		}

		/*
		 * Reserve full job + fence + worst-case wrap padding upfront
		 * whenever it fits in the ring so the entire job is atomic
		 * (all-or-nothing, L-02).
		 */
		if (est_dwords + 256ULL < gdev->ring_dwords) {
			ret = ghci_ring_wait_room_locked(gdev,
							 (u32)(est_dwords + 256ULL));
		}

		if (!ret && need_bind) {
			u32 p[2] = {
				GHCI_MAKE_HEADER(GHCI_CMD_BIND_SESSION, 2, 0),
				vm->session_id,
			};

			ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
			if (!ret) {
				gdev->active_session = vm->session_id;
				emitted_any = true;
			}
		}

		if (use_sec) {
			for (i = 0; !ret && i < job->num_chunks; i++) {
				u32 p[4] = {
					GHCI_MAKE_HEADER(GHCI_CMD_EXECUTE_COMMANDS, 4, 0),
					lower_32_bits(job->chunks[i].addr),
					upper_32_bits(job->chunks[i].addr),
					job->chunks[i].dwords,
				};

				ret = ghci_ring_emit_locked(gdev, p, ARRAY_SIZE(p));
				if (!ret)
					emitted_any = true;
			}
		} else {
			for (i = 0; !ret && i < job->num_chunks; i++) {
				/* Streaming chunks may publish packets before a
				 * later timeout; mark emitted_any conservatively
				 * when the chunk exceeds the ring size. */
				if (job->chunks[i].dwords >= gdev->ring_dwords)
					emitted_any = true;
				ret = ghci_ring_emit_locked(gdev,
							    job->chunks[i].kbuf,
							    job->chunks[i].dwords);
				if (!ret)
					emitted_any = true;
			}
		}
	}

	if (ret) {
		/*
		 * L-02: if any packet of this job entered the ring and the GPU
		 * has not been reset yet, NEVER return an already-signaled
		 * aborted fence (which would let free_job drop BOs/unref_vmas
		 * while the GPU may still touch them). Queue a reset-gated
		 * unsignaled fence and escalate to whole-device reset instead.
		 */
		if (emitted_any && READ_ONCE(gdev->running) &&
		    atomic64_read(&gdev->reset_epoch) == reset_epoch) {
			fence = ghci_ring_queue_reset_fence_locked(gdev, hf, ret);
			mutex_unlock(&gdev->ring_lock);
			WRITE_ONCE(gdev->force_reset, true);
			ghci_sched_queue_fault(gdev);
			return fence;
		}
		mutex_unlock(&gdev->ring_lock);
		kfree(hf);
		return ghci_make_aborted_fence(gdev, ret);
	}

	fence = ghci_ring_submit_fence_prealloc_locked(gdev, hf);
	if (IS_ERR(fence)) {
		int ferr = PTR_ERR(fence);

		if (emitted_any && READ_ONCE(gdev->running) &&
		    atomic64_read(&gdev->reset_epoch) == reset_epoch) {
			struct ghci_hw_fence *rhf = ghci_hw_fence_alloc();

			if (rhf) {
				fence = ghci_ring_queue_reset_fence_locked(gdev, rhf,
									   ferr);
				mutex_unlock(&gdev->ring_lock);
				WRITE_ONCE(gdev->force_reset, true);
				ghci_sched_queue_fault(gdev);
				return fence;
			}
		}
		mutex_unlock(&gdev->ring_lock);
		return ghci_make_aborted_fence(gdev, ferr);
	}
	mutex_unlock(&gdev->ring_lock);

	return fence;
}

static void ghci_recover(struct ghci_device *gdev,
			 struct drm_sched_job *bad_job)
{
	struct ghci_vm *offending_vm = NULL;
	struct drm_sched_job *s_job;
	u32 fault_info, fault_session;
	unsigned long flags;
	int ret;

	mutex_lock(&gdev->reset_lock);

	/* L-03: pass bad_job so drm_sched returns it to pending_list for free_job. */
	drm_sched_stop(&gdev->sched, bad_job);
	hrtimer_cancel(&gdev->poll_timer);

	fault_info = ghci_read(gdev, GHCI_REG_FAULT_INFO);
	fault_session = GHCI_FAULT_SESSION_ID(ghci_read(gdev, GHCI_REG_FAULT_SESSION));

	if (GHCI_FAULT_KIND(fault_info) != GHCI_FAULT_KIND_NONE &&
	    fault_session >= 1)
		offending_vm = ghci_vm_lookup_session(gdev, fault_session);

	if (!offending_vm && bad_job)
		offending_vm = ghci_vm_get(to_ghci_job(bad_job)->vm);

	spin_lock_irqsave(&gdev->sched.job_list_lock, flags);
	if (!offending_vm) {
		s_job = list_first_entry_or_null(&gdev->sched.pending_list,
						 struct drm_sched_job, list);
		if (s_job)
			offending_vm = ghci_vm_get(to_ghci_job(s_job)->vm);
	}
	list_for_each_entry(s_job, &gdev->sched.pending_list, list) {
		struct ghci_vm *vm = to_ghci_job(s_job)->vm;

		if (vm && vm != offending_vm)
			ghci_vm_mark_innocent(vm);
	}
	spin_unlock_irqrestore(&gdev->sched.job_list_lock, flags);

	if (offending_vm) {
		ghci_vm_mark_guilty(offending_vm);
		offending_vm->session_closed = true;
	}

	ghci_hw_log_fault(gdev, bad_job ? "job timeout" : "device fault");

	ret = ghci_hw_reset_and_restart(gdev);
	if (ret) {
		drm_err(&gdev->drm, "GPU recovery reset failed (%d)\n", ret);
	} else {
		ghci_vm_reap_zombies(gdev);
		ghci_vm_replay_all(gdev);
	}

	ghci_fence_abort_all(gdev, -EIO);
	wake_up_all(&gdev->fence_wq);

	ghci_vm_put(offending_vm);

	drm_sched_start(&gdev->sched);
	mutex_unlock(&gdev->reset_lock);
}

void ghci_sched_recover(struct ghci_device *gdev)
{
	ghci_recover(gdev, NULL);
}

static enum drm_gpu_sched_stat ghci_sched_timedout_job(struct drm_sched_job *sched_job)
{
	struct ghci_job *job = to_ghci_job(sched_job);
	struct ghci_device *gdev = job->gdev;

	/*
	 * In polled mode a job might have actually completed just before the
	 * timeout fired; advance fences before declaring a hang.
	 * L-03: re-attach sched_job to pending_list via stop/start before
	 * returning NOMINAL so free_job still runs and drops job->vm.
	 */
	ghci_fence_process(gdev);
	if (sched_job->s_fence->parent &&
	    dma_fence_is_signaled(sched_job->s_fence->parent)) {
		mutex_lock(&gdev->reset_lock);
		drm_sched_stop(&gdev->sched, sched_job);
		drm_sched_start(&gdev->sched);
		mutex_unlock(&gdev->reset_lock);
		return DRM_GPU_SCHED_STAT_NOMINAL;
	}

	ghci_recover(gdev, sched_job);

	return READ_ONCE(gdev->running) ? DRM_GPU_SCHED_STAT_NOMINAL :
					  DRM_GPU_SCHED_STAT_ENODEV;
}

static void ghci_job_cleanup_payload(struct ghci_job *job)
{
	u32 i;

	/* Release L-05 protected-map reservations if VM_BIND failed pre-commit. */
	if (job->type == GHCI_JOB_VM_BIND && !job->bind_committed &&
	    job->bos && job->bind_ops) {
		u32 map_idx = 0;

		for (i = 0; i < job->num_bind_ops && map_idx < job->num_bos; i++) {
			if (job->bind_ops[i].op == DRM_GHCI_VM_BIND_OP_MAP) {
				ghci_bo_map_unref(to_ghci_bo(job->bos[map_idx++]),
						  !!(job->bind_ops[i].vm_flags &
						     GHCI_VM_FLAG_PROTECTED));
			}
		}
	}

	for (i = 0; i < job->num_bos; i++)
		drm_gem_object_put(job->bos[i]);
	kfree(job->bos);

	for (i = 0; i < job->num_chunks; i++)
		kvfree(job->chunks[i].kbuf);
	kfree(job->chunks);
	if (job->inline_bytes && job->vm) {
		atomic64_sub(job->inline_bytes, &job->vm->inline_queued_bytes);
		job->inline_bytes = 0;
	}

	for (i = 0; i < job->num_bind_ops; i++)
		kfree(job->bind_ops[i].segs);
	kfree(job->bind_ops);

	ghci_vm_free_unref_vmas(job);
}

static void ghci_sched_free_job(struct drm_sched_job *sched_job)
{
	struct ghci_job *job = to_ghci_job(sched_job);

	drm_sched_job_cleanup(sched_job);
	ghci_job_cleanup_payload(job);
	ghci_vm_put(job->vm);
	kfree(job);
}

static const struct drm_sched_backend_ops ghci_sched_ops = {
	.run_job = ghci_sched_run_job,
	.timedout_job = ghci_sched_timedout_job,
	.free_job = ghci_sched_free_job,
};

void ghci_sched_process_fault(struct ghci_device *gdev)
{
	DECLARE_BITMAP(faulted_sids, GHCI_TOTAL_SESSIONS);
	u32 status, fault_info, sid;
	unsigned long s;

	if (!READ_ONCE(gdev->running))
		return;

	if (xchg(&gdev->force_reset, false)) {
		ghci_recover(gdev, NULL);
		return;
	}

	bitmap_zero(faulted_sids, GHCI_TOTAL_SESSIONS);

	mutex_lock(&gdev->reset_lock);
	status = ghci_read(gdev, GHCI_REG_STATUS);
	fault_info = ghci_read(gdev, GHCI_REG_FAULT_INFO);
	sid = GHCI_FAULT_SESSION_ID(ghci_read(gdev, GHCI_REG_FAULT_SESSION));

	if (gdev->fault_ring) {
		u32 taken;

		for (taken = 0; taken < GHCI_FAULT_RING_ENTRIES; taken++) {
			u32 slot = (u32)((gdev->fault_seq - 1) %
					 GHCI_FAULT_RING_ENTRIES);
			const GhciFaultRecord *rec = &gdev->fault_ring[slot];
			u64 seq = le64_to_cpu(READ_ONCE(rec->seq));
			u32 rsid;
			u32 rfi;

			if (seq != gdev->fault_seq)
				break;
			rmb();
			rsid = le32_to_cpu(rec->session_id) & 0xFFFFu;
			rfi = le32_to_cpu(rec->fault_info_word);
			drm_err(&gdev->drm,
				"fault record %llu: session %u fault %08x at %llx\n",
				(unsigned long long)seq, rsid, rfi,
				(unsigned long long)le64_to_cpu(rec->fault_addr));
			if (rsid >= 1 && rsid < GHCI_TOTAL_SESSIONS)
				__set_bit(rsid, faulted_sids);
			gdev->fault_seq++;
		}
	}

	if (!(status & GHCI_STATUS_FAULTED) &&
	    (ghci_has_prot(gdev) || ghci_has_walker(gdev)) &&
	    GHCI_FAULT_KIND(fault_info) != GHCI_FAULT_KIND_NONE &&
	    sid >= 1 && sid < GHCI_TOTAL_SESSIONS) {
		ghci_hw_log_fault(gdev, "session fault");
		ghci_write(gdev, GHCI_REG_FAULT_INFO, fault_info);
		__set_bit(sid, faulted_sids);
	}

	if (!(status & GHCI_STATUS_FAULTED) &&
	    !bitmap_empty(faulted_sids, GHCI_TOTAL_SESSIONS)) {
		mutex_unlock(&gdev->reset_lock);

		for_each_set_bit(s, faulted_sids, GHCI_TOTAL_SESSIONS) {
			struct ghci_vm *vm = ghci_vm_lookup_session(gdev, s);

			if (vm) {
				ghci_vm_mark_guilty(vm);
				ghci_vm_close_hw_session(gdev, vm);
				ghci_vm_put(vm);
			}
		}

		ghci_fence_process(gdev);
		wake_up_all(&gdev->fence_wq);
		return;
	}
	mutex_unlock(&gdev->reset_lock);

	if ((status & GHCI_STATUS_FAULTED) ||
	    (GHCI_FAULT_KIND(fault_info) != GHCI_FAULT_KIND_NONE &&
	     (!(ghci_has_prot(gdev) || ghci_has_walker(gdev)) || sid == 0))) {
		ghci_recover(gdev, NULL);
	}
}

static void ghci_fault_work_fn(struct work_struct *work)
{
	struct ghci_device *gdev = container_of(work, struct ghci_device,
						fault_work);

	ghci_sched_process_fault(gdev);
}

void ghci_sched_queue_fault(struct ghci_device *gdev)
{
	if (gdev->sched_ready)
		queue_work(system_wq, &gdev->fault_work);
}

static enum hrtimer_restart ghci_poll_timer_fn(struct hrtimer *timer)
{
	struct ghci_device *gdev = container_of(timer, struct ghci_device,
						poll_timer);
	unsigned long flags;
	u32 irq_stat;
	bool keep_polling;

	ghci_fence_process(gdev);

	irq_stat = ghci_read(gdev, GHCI_REG_IRQ_STATUS);
	if (irq_stat & GHCI_IRQ_FENCE) {
		ghci_write(gdev, GHCI_REG_IRQ_STATUS, GHCI_IRQ_FENCE);
		wake_up_all(&gdev->fence_wq);
	}
	if (irq_stat & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG)) {
		ghci_write(gdev, GHCI_REG_IRQ_STATUS,
			   irq_stat & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG));
		wake_up_all(&gdev->fence_wq);
		ghci_sched_queue_fault(gdev);
	}

	spin_lock_irqsave(&gdev->fence_lock, flags);
	keep_polling = !list_empty(&gdev->pending_fences) &&
		       READ_ONCE(gdev->running);
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	if (!keep_polling)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(timer, ns_to_ktime(GHCI_POLL_INTERVAL_NS));
	return HRTIMER_RESTART;
}

void ghci_sched_kick_poll(struct ghci_device *gdev)
{
	if (gdev->polled && gdev->sched_ready &&
	    !hrtimer_active(&gdev->poll_timer))
		hrtimer_start(&gdev->poll_timer,
			      ns_to_ktime(GHCI_POLL_INTERVAL_NS),
			      HRTIMER_MODE_REL);
}

struct ghci_job *ghci_job_alloc(struct ghci_vm *vm, struct drm_file *file,
				enum ghci_job_type type)
{
	struct ghci_job *job;
	int ret;

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job)
		return ERR_PTR(-ENOMEM);

	job->gdev = vm->gdev;
	job->vm = ghci_vm_get(vm);
	if (!job->vm) {
		kfree(job);
		return ERR_PTR(-ENOENT);
	}
	job->type = type;
	INIT_LIST_HEAD(&job->unref_vmas);

	ret = drm_sched_job_init(&job->base, &vm->entity, 1, vm,
				 file->client_id);
	if (ret) {
		ghci_vm_put(job->vm);
		kfree(job);
		return ERR_PTR(ret);
	}

	return job;
}

void ghci_job_free_partial(struct ghci_job *job)
{
	if (!job)
		return;

	drm_sched_job_cleanup(&job->base);
	ghci_job_cleanup_payload(job);
	ghci_vm_put(job->vm);
	kfree(job);
}

int ghci_sched_init(struct ghci_device *gdev)
{
	unsigned int timeout_ms = max(gdev->halt_wait_ms * 2,
				      GHCI_JOB_TIMEOUT_MS);
	struct drm_sched_init_args args = {
		.ops = &ghci_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = 64,
		.hang_limit = 0,
		.timeout = msecs_to_jiffies(timeout_ms),
		.name = DRM_GHCI_DRIVER_NAME,
		.dev = gdev->drm.dev,
	};
	int ret;

	INIT_WORK(&gdev->fault_work, ghci_fault_work_fn);
	hrtimer_init(&gdev->poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	gdev->poll_timer.function = ghci_poll_timer_fn;

	gdev->submit_wq = alloc_ordered_workqueue("ghci_sched", 0);
	if (!gdev->submit_wq)
		return -ENOMEM;

	args.submit_wq = gdev->submit_wq;

	ret = drm_sched_init(&gdev->sched, &args);
	if (ret) {
		destroy_workqueue(gdev->submit_wq);
		gdev->submit_wq = NULL;
		return ret;
	}

	gdev->sched_ready = true;
	return 0;
}

void ghci_sched_fini(struct ghci_device *gdev)
{
	if (!gdev->sched_ready)
		return;

	gdev->sched_ready = false;
	hrtimer_cancel(&gdev->poll_timer);
	cancel_work_sync(&gdev->fault_work);

	drm_sched_wqueue_stop(&gdev->sched);
	ghci_fence_abort_all(gdev, -ENODEV);
	drm_sched_wqueue_start(&gdev->sched);

	if (gdev->submit_wq)
		flush_workqueue(gdev->submit_wq);

	ghci_vm_drain_entities(gdev);
	drm_sched_fini(&gdev->sched);

	if (gdev->submit_wq) {
		destroy_workqueue(gdev->submit_wq);
		gdev->submit_wq = NULL;
	}
}
