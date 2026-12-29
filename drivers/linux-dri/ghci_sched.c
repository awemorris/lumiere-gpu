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
#include <linux/version.h>

#include <drm/drm_print.h>

#include "ghci_drv.h"

#define GHCI_POLL_INTERVAL_NS	(500ULL * NSEC_PER_USEC)
#define GHCI_JOB_TIMEOUT_MS	5000u

/* What timedout_job returns for a hang it dealt with. */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 17, 0)
#define GHCI_SCHED_STAT_HANDLED	DRM_GPU_SCHED_STAT_RESET
#else
#define GHCI_SCHED_STAT_HANDLED	DRM_GPU_SCHED_STAT_NOMINAL
#endif

static const char *ghci_stub_get_driver_name(struct dma_fence *fence)
{
	return DRM_GHCI_DRIVER_NAME;
}

static const char *ghci_stub_get_timeline_name(struct dma_fence *fence)
{
	return "ghci_aborted";
}

static void ghci_stub_fence_release(struct dma_fence *fence)
{
	struct ghci_hw_fence *hf = container_of(fence, struct ghci_hw_fence, base);

	kfree_rcu(hf, base.rcu);
}

static const struct dma_fence_ops ghci_stub_fence_ops = {
	.get_driver_name = ghci_stub_get_driver_name,
	.get_timeline_name = ghci_stub_get_timeline_name,
	.release = ghci_stub_fence_release,
};

/*
 * KMS-3: Initialize a caller-preallocated ghci_hw_fence as an already-signaled
 * error fence with zero memory allocation inside the dma_fence signalling path.
 */
static struct dma_fence *ghci_init_aborted_fence(struct ghci_device *gdev,
						 struct ghci_hw_fence *hf,
						 int err)
{
	if (!hf)
		return ERR_PTR(err ? err : -ENOMEM);

	dma_fence_init(&hf->base, &ghci_stub_fence_ops, &gdev->fence_lock,
		       gdev->fence_context, 0);
	dma_fence_set_error(&hf->base, err);
	dma_fence_signal(&hf->base);
	return &hf->base;
}

static struct dma_fence *ghci_sched_run_job(struct drm_sched_job *sched_job)
{
	struct ghci_job *job = to_ghci_job(sched_job);
	struct ghci_device *gdev = job->gdev;
	struct ghci_vm *vm = job->vm;
	struct ghci_hw_fence *hf;
	struct dma_fence *fence;
	bool is_bind = (job->type == GHCI_JOB_VM_BIND);
	bool unretired_on_ring = false;
	u64 reset_epoch;
	u32 i;
	int ret = 0;

	/* KMS-3: Consume the hw_fence pre-allocated in ghci_job_alloc() so
	 * run_job() performs zero GFP_KERNEL allocations on any path. */
	hf = job->hw_fence;
	job->hw_fence = NULL;
	if (WARN_ON_ONCE(!hf))
		return ERR_PTR(-ENOMEM);

	if (!READ_ONCE(gdev->running)) {
		if (is_bind)
			job->bind_failed = true;
		return ghci_init_aborted_fence(gdev, hf, -ENODEV);
	}

	if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
		if (is_bind)
			job->bind_failed = true;
		return ghci_init_aborted_fence(gdev, hf, -ECANCELED);
	}

	/* Lock order is vm_comp_lock -> ring_lock so vm_comp_buf is
	 * serialized across fence waits against concurrent VRAM clears. */
	if (is_bind)
		mutex_lock(&gdev->vm_comp_lock);

	mutex_lock(&gdev->ring_lock);
	if (!READ_ONCE(gdev->running)) {
		if (is_bind)
			job->bind_failed = true;
		mutex_unlock(&gdev->ring_lock);
		if (is_bind)
			mutex_unlock(&gdev->vm_comp_lock);
		return ghci_init_aborted_fence(gdev, hf, -ENODEV);
	}
	if (READ_ONCE(vm->state) != DRM_GHCI_VM_USABLE) {
		if (is_bind)
			job->bind_failed = true;
		mutex_unlock(&gdev->ring_lock);
		if (is_bind)
			mutex_unlock(&gdev->vm_comp_lock);
		return ghci_init_aborted_fence(gdev, hf, -ECANCELED);
	}
	reset_epoch = atomic64_read(&gdev->reset_epoch);

	if (is_bind) {
		ret = ghci_vm_emit_bind_locked(gdev, job, &unretired_on_ring);
		if (ret) {
			job->bind_failed = true;
			/* do not blame VM GUILTY for transient or
			 * non-client errors (-ETIMEDOUT/-ECANCELED/-ENODEV/-ENOMEM). */
			if (ret != -ETIMEDOUT && ret != -ECANCELED &&
			    ret != -ENODEV && ret != -ENOMEM && ret != -ENOSPC)
				WRITE_ONCE(vm->state, DRM_GHCI_VM_GUILTY);
		}
	} else {
		bool use_sec = ghci_use_secondary_ring(gdev);
		bool need_bind = ghci_has_sessions(gdev) && job->num_chunks &&
				 gdev->active_session != vm->session_id;
		bool need_end_rp = need_bind && gdev->active_session != 0;
		bool pending_inval = job->num_chunks &&
				     READ_ONCE(vm->needs_cache_inval);
		bool need_inval = pending_inval &&
				  (!need_bind || !ghci_is_v11(gdev));
		bool need_v10_tail = !ghci_is_v11(gdev) &&
				     ghci_has_sessions(gdev) &&
				     job->num_chunks && gdev->cp_heap;
		u64 est_dwords = (need_end_rp ? 1ULL : 0ULL) +
				 (need_bind ? 2ULL : 0ULL) +
				 (need_inval ? 4ULL : 0ULL) +
				 (need_v10_tail ? 8ULL : 0ULL) + 6ULL;

		if (use_sec) {
			est_dwords += (u64)job->num_chunks * 4ULL;
		} else {
			for (i = 0; i < job->num_chunks; i++)
				est_dwords += job->chunks[i].dwords;
		}

		/*
		 * Reserve full job + fence + worst-case wrap padding upfront
		 * whenever it fits in the ring so the entire job is atomic
		 * (all-or-nothing).
		 */
		if (est_dwords + 256ULL < gdev->ring_dwords) {
			ret = ghci_ring_wait_room_locked(gdev,
							 (u32)(est_dwords + 256ULL));
		}

		if (!ret && need_bind) {
			u32 p[3];
			u32 plen = 0;

			/* GHCI 1.0 rule 6 requires CMD_END_RENDER_PASS
			 * before leaving a client session (no-op if no RP open). */
			if (need_end_rp)
				p[plen++] = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1, 0);
			p[plen++] = GHCI_MAKE_HEADER(GHCI_CMD_BIND_SESSION, 2, 0);
			p[plen++] = vm->session_id;

			ret = ghci_ring_emit_locked(gdev, p, plen);
			if (!ret) {
				gdev->active_session = vm->session_id;
				unretired_on_ring = true;
				/* On GHCI 1.1, CMD_BIND_SESSION already invalidates unit caches. */
				if (pending_inval && ghci_is_v11(gdev))
					WRITE_ONCE(vm->needs_cache_inval, false);
			}
		}

		/*
		 * Invalidate the 4 VA-tagged unit
		 * caches after any VM_BIND unmap without forcing a disruptive
		 * CMD_BIND_SESSION that would reset client state.
		 */
		if (!ret && need_inval) {
			u32 stages = GHCI_STAGE_VF | GHCI_STAGE_VS |
				     GHCI_STAGE_FS | GHCI_STAGE_CS |
				     GHCI_STAGE_ROP | GHCI_STAGE_BLT;
			u32 bar[4];

			if (ghci_is_v11(gdev))
				stages |= GHCI_STAGE_TCS | GHCI_STAGE_TES |
					  GHCI_STAGE_GS | GHCI_STAGE_MS;

			bar[0] = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4, 0);
			bar[1] = stages;
			bar[2] = stages;
			bar[3] = GHCI_BARRIER_FLAG_WAIT_IDLE |
				 GHCI_BARRIER_FLAG_INVAL_ICACHE |
				 GHCI_BARRIER_FLAG_INVAL_TEX |
				 GHCI_BARRIER_FLAG_INVAL_L1_DATA |
				 GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR;

			ret = ghci_ring_emit_locked(gdev, bar, ARRAY_SIZE(bar));
			if (!ret) {
				unretired_on_ring = true;
				/* Clear only after barrier is actually emitted (addendum). */
				WRITE_ONCE(vm->needs_cache_inval, false);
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
					unretired_on_ring = true;
			}
		} else {
			for (i = 0; !ret && i < job->num_chunks; i++) {
				/* Streaming chunks may publish packets before a
				 * later timeout; mark unretired conservatively
				 * when the chunk exceeds the ring size. */
				if (job->chunks[i].dwords >= gdev->ring_dwords)
					unretired_on_ring = true;
				ret = ghci_ring_emit_locked(gdev,
							    job->chunks[i].kbuf,
							    job->chunks[i].dwords);
				if (!ret)
					unretired_on_ring = true;
			}
		}

		/*
		 * GHCI 1.0 fault-vs-fence sequence (§10 l.2388):
		 * emit BOTTOM-of-pipe (stage = 2) then TOP-of-pipe (stage = 0)
		 * host-PA CMD_WRITE_TIMESTAMP packets before the job fence so
		 * rendering drains and asynchronous faults latch before fence.
		 */
		if (!ret && need_v10_tail) {
			u64 ts_pa = gdev->cp_heap_dma + 128u;
			u32 ts[8] = {
				GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4,
						 GHCI_TIMESTAMP_FLAG_HOST_PA),
				lower_32_bits(ts_pa),
				upper_32_bits(ts_pa),
				GHCI_TIMESTAMP_STAGE_BOTTOM,
				GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4,
						 GHCI_TIMESTAMP_FLAG_HOST_PA),
				lower_32_bits(ts_pa + 8u),
				upper_32_bits(ts_pa + 8u),
				GHCI_TIMESTAMP_STAGE_TOP,
			};

			ret = ghci_ring_emit_locked(gdev, ts, ARRAY_SIZE(ts));
			if (!ret)
				unretired_on_ring = true;
		}
	}

	if (ret) {
		/*
		 * & escalate to whole-device reset ONLY if unretired
		 * packets remain in the ring (e.g. timed-out wait or mid-stream
		 * failure). Clean non-OK VM_BIND completion statuses (INVALID_SESSION,
		 * COLLISION, NO_GRANT, PROTECTED_MISMATCH) leave the ring clean
		 * and fail ONLY this client VM's fence without resetting the GPU.
		 */
		if (unretired_on_ring && READ_ONCE(gdev->running) &&
		    atomic64_read(&gdev->reset_epoch) == (s64)reset_epoch) {
			fence = ghci_ring_queue_reset_fence_locked(gdev, hf, ret);
			mutex_unlock(&gdev->ring_lock);
			if (is_bind)
				mutex_unlock(&gdev->vm_comp_lock);
			ghci_request_reset(gdev, reset_epoch);
			return fence;
		}
		mutex_unlock(&gdev->ring_lock);
		if (is_bind)
			mutex_unlock(&gdev->vm_comp_lock);
		return ghci_init_aborted_fence(gdev, hf, ret);
	}

	fence = ghci_ring_submit_fence_prealloc_locked(gdev, hf);
	if (IS_ERR(fence)) {
		int ferr = PTR_ERR(fence);

		/* KMS-3: On error, ghci_ring_submit_fence_prealloc_locked()
		 * leaves hf untouched and owned by us — reuse hf directly. */
		if (unretired_on_ring && READ_ONCE(gdev->running) &&
		    atomic64_read(&gdev->reset_epoch) == (s64)reset_epoch) {
			fence = ghci_ring_queue_reset_fence_locked(gdev, hf,
								   ferr);
			mutex_unlock(&gdev->ring_lock);
			if (is_bind)
				mutex_unlock(&gdev->vm_comp_lock);
			ghci_request_reset(gdev, reset_epoch);
			return fence;
		}
		mutex_unlock(&gdev->ring_lock);
		if (is_bind)
			mutex_unlock(&gdev->vm_comp_lock);
		return ghci_init_aborted_fence(gdev, hf, ferr);
	}
	mutex_unlock(&gdev->ring_lock);
	if (is_bind)
		mutex_unlock(&gdev->vm_comp_lock);

	return fence;
}

static void ghci_sched_stop_poll(struct ghci_device *gdev)
{
	unsigned long flags;

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_stopped = true;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	hrtimer_cancel(&gdev->poll_timer);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_running = false;
	gdev->poll_requested = false;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);
}

static void ghci_sched_resume_poll(struct ghci_device *gdev)
{
	unsigned long flags;

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_stopped = false;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);
}

/*
 * Waits for any running poll_timer callback to finish so display teardown knows
 * no tick still reads display state after has_display becomes false.
 * Caller holds reset_lock so poll_stopped cannot race with recovery.
 */
void ghci_sched_sync_poll(struct ghci_device *gdev)
{
	unsigned long flags;
	bool was_stopped;

	lockdep_assert_held(&gdev->reset_lock);

	if (!gdev->polled || !READ_ONCE(gdev->sched_ready))
		return;

	spin_lock_irqsave(&gdev->fence_lock, flags);
	was_stopped = gdev->poll_stopped;
	gdev->poll_stopped = true;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	hrtimer_cancel(&gdev->poll_timer);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_running = false;
	gdev->poll_requested = false;
	if (!was_stopped)
		gdev->poll_stopped = false;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	if (!was_stopped && READ_ONCE(gdev->running))
		ghci_sched_kick_poll(gdev);
}

static void ghci_recover_impl(struct ghci_device *gdev,
			      struct drm_sched_job *bad_job,
			      bool check_epoch, u64 expected_epoch)
{
	struct ghci_vm *offending_vm = NULL;
	struct drm_sched_job *s_job;
	u32 fault_info, fault_session;
	unsigned long flags;
	int ret;

	mutex_lock(&gdev->reset_lock);
	if (check_epoch &&
	    atomic64_read(&gdev->reset_epoch) != (s64)expected_epoch) {
		mutex_unlock(&gdev->reset_lock);
		return;
	}
	/* Mark recovery active so ghci_vm_release called from free_job
	 * during drm_sched_stop() defers straight to zombie_vm_list without
	 * stalling on CMD_SESSION_CLOSE or queueing a duplicate second reset. */
	WRITE_ONCE(gdev->in_recovery, true);

	/* pass bad_job so drm_sched returns it to pending_list for free_job. */
	drm_sched_stop(&gdev->sched, bad_job);
	ghci_sched_stop_poll(gdev);

	fault_info = ghci_read(gdev, GHCI_REG_FAULT_INFO);
	fault_session = GHCI_FAULT_SESSION_ID(ghci_read(gdev, GHCI_REG_FAULT_SESSION));

	if (GHCI_FAULT_KIND(fault_info) != GHCI_FAULT_KIND_NONE &&
	    fault_session >= 1)
		offending_vm = ghci_vm_lookup_session(gdev, fault_session);

	if (!offending_vm && bad_job)
		offending_vm = ghci_vm_get(to_ghci_job(bad_job)->vm);

	spin_lock_irqsave(&gdev->sched.job_list_lock, flags);
	/*
	 * for a Session 0 fault with no timed-out bad_job, do NOT
	 * arbitrarily blame the first job in pending_list as GUILTY; mark
	 * affected in-flight VMs INNOCENT unless fault_session or bad_job
	 * positively identifies the guilty VM.
	 */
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
	/* Clear any reset request targeting the now-superseded epoch. */
	atomic64_set(&gdev->force_reset_epoch, -1);

	/*
	 * Abort/signal all pre-reset fences immediately after CTRL.RESET
	 * completes (BEFORE ghci_vm_replay_all's GFP_KERNEL allocations) so
	 * memory reclaim during replay can never block waiting on an old fence
	 * while preserving (fences signal only after CTRL.RESET finishes).
	 */
	ghci_fence_abort_all(gdev, -EIO);
	wake_up_all(&gdev->fence_wq);

	if (ret) {
		drm_err(&gdev->drm, "GPU recovery reset failed (%d)\n", ret);
	} else {
		ghci_vm_reap_zombies(gdev);
		ghci_vm_replay_all(gdev);
	}

	ghci_vm_put(offending_vm);

	WRITE_ONCE(gdev->in_recovery, false);
	if (READ_ONCE(gdev->running)) {
		ghci_sched_resume_poll(gdev);
		ghci_sched_kick_poll(gdev);
	}
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
	drm_sched_start(&gdev->sched, 0);
#else
	drm_sched_start(&gdev->sched);
#endif
	mutex_unlock(&gdev->reset_lock);
}

static void ghci_recover(struct ghci_device *gdev,
			 struct drm_sched_job *bad_job)
{
	ghci_recover_impl(gdev, bad_job, false, 0);
}

void ghci_sched_recover(struct ghci_device *gdev)
{
	ghci_recover_impl(gdev, NULL, false, 0);
}

void ghci_sched_recover_epoch(struct ghci_device *gdev, u64 epoch)
{
	/* Skip redundant recovery if another path already reset past epoch. */
	ghci_recover_impl(gdev, NULL, true, epoch);
}

static enum drm_gpu_sched_stat ghci_sched_timedout_job(struct drm_sched_job *sched_job)
{
	struct ghci_job *job = to_ghci_job(sched_job);
	struct ghci_device *gdev = job->gdev;

	/*
	 * In polled mode a job might have actually completed just before the
	 * timeout fired; advance fences before declaring a hang.
	 * NEVER call drm_sched_stop/drm_sched_start without a hardware
	 * reset (that cancels all other in-flight jobs while GPU still uses
	 * their BOs/VMAs!). Simply re-insert the completed job at the head of
	 * pending_list and restart the scheduler wqueue so free_job runs.
	 */
	ghci_fence_process(gdev);
	if (sched_job->s_fence->parent &&
	    dma_fence_is_signaled(sched_job->s_fence->parent)) {
		unsigned long flags;

		spin_lock_irqsave(&gdev->sched.job_list_lock, flags);
		list_add(&sched_job->list, &gdev->sched.pending_list);
		spin_unlock_irqrestore(&gdev->sched.job_list_lock, flags);
		drm_sched_wqueue_start(&gdev->sched);
		return GHCI_SCHED_STAT_HANDLED;
	}

	ghci_recover(gdev, sched_job);

	return READ_ONCE(gdev->running) ? GHCI_SCHED_STAT_HANDLED :
					  DRM_GPU_SCHED_STAT_ENODEV;
}

static void ghci_job_cleanup_payload(struct ghci_job *job)
{
	u32 i;

	/* if a committed VM_BIND job failed on HW, roll back added VMAs;
	 * otherwise unlink added_vmas so future VMA frees never dangle. */
	if (job->type == GHCI_JOB_VM_BIND && job->bind_committed && job->vm) {
		if (job->bind_failed)
			ghci_vm_bind_rollback(job->vm, job);
		else
			ghci_vm_bind_detach_added(job->vm, job);
	}

	/* Release protected-map reservations if VM_BIND failed pre-commit. */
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

	kfree(job->hw_fence);
	job->hw_fence = NULL;

	if (job->gdev)
		ghci_vm_release_job_resources(job->gdev, job);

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
	u64 fault_max_seq[GHCI_TOTAL_SESSIONS];
	u32 status, fault_info, sid;
	unsigned long s;

	if (!READ_ONCE(gdev->running))
		return;

	{
		s64 req_epoch = atomic64_xchg(&gdev->force_reset_epoch, -1);

		/* Ignore stale reset requests from a superseded epoch. */
		if (req_epoch >= 0 &&
		    req_epoch == atomic64_read(&gdev->reset_epoch)) {
			ghci_recover(gdev, NULL);
			return;
		}
	}

	bitmap_zero(faulted_sids, GHCI_TOTAL_SESSIONS);
	memset(fault_max_seq, 0, sizeof(fault_max_seq));

	mutex_lock(&gdev->reset_lock);
	status = ghci_read(gdev, GHCI_REG_STATUS);
	fault_info = ghci_read(gdev, GHCI_REG_FAULT_INFO);
	sid = GHCI_FAULT_SESSION_ID(ghci_read(gdev, GHCI_REG_FAULT_SESSION));

	if (gdev->fault_ring) {
		u64 base_seq = gdev->fault_setup_seq ? gdev->fault_setup_seq : 1u;
		u32 taken;

		for (taken = 0; taken < GHCI_FAULT_RING_ENTRIES; taken++) {
			u32 slot = (u32)((gdev->fault_seq - base_seq) %
					 GHCI_FAULT_RING_ENTRIES);
			const GhciFaultRecord *rec = &gdev->fault_ring[slot];
			u64 seq = le64_to_cpu(READ_ONCE(rec->seq));
			u32 rsid;
			u32 rfi;

			if (seq != gdev->fault_seq) {
				/* resync fault ring if entries overwrote fault_seq. */
				if (seq > gdev->fault_seq) {
					u64 max_seq = seq;
					u32 k;

					for (k = 0; k < GHCI_FAULT_RING_ENTRIES; k++) {
						u64 s = le64_to_cpu(READ_ONCE(
							gdev->fault_ring[k].seq));
						if (s > max_seq)
							max_seq = s;
					}
					dev_warn_ratelimited(gdev->drm.dev,
							     "fault ring overflow (%llu -> %llu)\n",
							     (unsigned long long)gdev->fault_seq,
							     (unsigned long long)max_seq);
					gdev->fault_seq = max_seq + 1u;
				}
				break;
			}
			rmb();
			rsid = le32_to_cpu(rec->session_id) & 0xFFFFu;
			rfi = le32_to_cpu(rec->fault_info_word);
			drm_err(&gdev->drm,
				"fault record %llu: session %u fault %08x at %llx\n",
				(unsigned long long)seq, rsid, rfi,
				(unsigned long long)le64_to_cpu(rec->fault_addr));
			if (rsid >= 1 && rsid < GHCI_TOTAL_SESSIONS) {
				__set_bit(rsid, faulted_sids);
				if (seq > fault_max_seq[rsid])
					fault_max_seq[rsid] = seq;
			}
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
		fault_max_seq[sid] = U64_MAX;
	}

	if (!(status & GHCI_STATUS_FAULTED) &&
	    !bitmap_empty(faulted_sids, GHCI_TOTAL_SESSIONS)) {
		mutex_unlock(&gdev->reset_lock);

		for_each_set_bit(s, faulted_sids, GHCI_TOTAL_SESSIONS) {
			struct ghci_vm *vm = ghci_vm_lookup_session(gdev, s);

			if (vm) {
				/* ignore stale ATG1 duplicate records
				 * written before this VM opened its session. */
				if (fault_max_seq[s] == U64_MAX ||
				    fault_max_seq[s] > READ_ONCE(vm->min_fault_seq)) {
					ghci_vm_mark_guilty(vm);
					ghci_vm_close_hw_session(gdev, vm);
				}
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
	bool disp_poll;
	bool has_fences;

	/* KMS-2: Clear poll_requested before draining so any concurrent kick
	 * arriving during this tick keeps the timer armed. */
	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->poll_requested = false;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	ghci_fence_process(gdev);

	irq_stat = ghci_read(gdev, GHCI_REG_IRQ_STATUS);
	if (irq_stat) {
		ghci_write(gdev, GHCI_REG_IRQ_STATUS, irq_stat);
		(void)ghci_read(gdev, GHCI_REG_IRQ_STATUS);
	}
	if (irq_stat & GHCI_IRQ_FENCE) {
		ghci_fence_process(gdev);
		wake_up_all(&gdev->fence_wq);
	}
	if ((irq_stat & (GHCI_IRQ_DISPLAY | GHCI_IRQ_FENCE)) ||
	    READ_ONCE(gdev->has_display))
		ghci_disp_irq(gdev);
	if (irq_stat & (GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG)) {
		wake_up_all(&gdev->fence_wq);
		ghci_sched_queue_fault(gdev);
	}

	/* Read display poll demand before taking fence_lock to keep lock order. */
	disp_poll = ghci_disp_needs_poll(gdev);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	has_fences = !list_empty(&gdev->pending_fences);
	keep_polling = !gdev->poll_stopped &&
		       READ_ONCE(gdev->running) &&
		       (has_fences || disp_poll || gdev->poll_requested);
	if (!keep_polling)
		gdev->poll_running = false;
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	if (!keep_polling)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(timer,
			    ns_to_ktime(has_fences ? GHCI_POLL_INTERVAL_NS :
					(1000ULL * NSEC_PER_USEC)));
	return HRTIMER_RESTART;
}

void ghci_sched_kick_poll(struct ghci_device *gdev)
{
	unsigned long flags;

	if (!gdev->polled || !READ_ONCE(gdev->sched_ready))
		return;

	/*
	 * KMS-2: Coordinate start/stop strictly under fence_lock so a fence
	 * added after ghci_poll_timer_fn() unlocks fence_lock and before it
	 * returns HRTIMER_NORESTART never leaves the timer stopped.
	 */
	spin_lock_irqsave(&gdev->fence_lock, flags);
	if (!gdev->poll_stopped && READ_ONCE(gdev->running)) {
		gdev->poll_requested = true;
		if (!gdev->poll_running) {
			gdev->poll_running = true;
			hrtimer_start(&gdev->poll_timer,
				      ns_to_ktime(GHCI_POLL_INTERVAL_NS),
				      HRTIMER_MODE_REL);
		}
	}
	spin_unlock_irqrestore(&gdev->fence_lock, flags);
}

struct ghci_job *ghci_job_alloc(struct ghci_vm *vm, struct drm_file *file,
				enum ghci_job_type type)
{
	struct ghci_job *job;
	int ret;

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job)
		return ERR_PTR(-ENOMEM);

	/* KMS-3: Pre-allocate hw_fence in syscall context before run_job(). */
	job->hw_fence = ghci_hw_fence_alloc();
	if (!job->hw_fence) {
		kfree(job);
		return ERR_PTR(-ENOMEM);
	}

	job->gdev = vm->gdev;
	job->vm = ghci_vm_get(vm);
	if (!job->vm) {
		kfree(job->hw_fence);
		kfree(job);
		return ERR_PTR(-ENOENT);
	}
	job->type = type;
	INIT_LIST_HEAD(&job->added_vmas);
	INIT_LIST_HEAD(&job->unref_vmas);

	ret = drm_sched_job_init(&job->base, &vm->entity, 1, vm,
				 file->client_id);
	if (ret) {
		ghci_vm_put(job->vm);
		kfree(job->hw_fence);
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
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
	hrtimer_setup(&gdev->poll_timer, ghci_poll_timer_fn, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
#else
	hrtimer_init(&gdev->poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	gdev->poll_timer.function = ghci_poll_timer_fn;
#endif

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

	WRITE_ONCE(gdev->sched_ready, false);
	ghci_sched_stop_poll(gdev);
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
