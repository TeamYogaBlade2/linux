// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * prismrv_irq.c — interrupt handling.
 *
 * Mirrors the vendor SGX_ISRHandler flow:
 *   1. read EUR_CR_EVENT_STATUS and mask with EUR_CR_EVENT_HOST_ENABLE
 *   2. write the matching bits plus MASTER_INTERRUPT to
 *      EUR_CR_EVENT_HOST_CLEAR
 *   3. on render-completion events (TA_FINISHED, PIXELBE_END_RENDER),
 *     signal the pending submission fence and schedule recovery if the
 *     uKernel stopped making progress
 */
#include <linux/interrupt.h>
#include <linux/pm_runtime.h>
#include <linux/rwsem.h>
#include <drm/drm_gem.h>

#include "prismrv_device.h"

#define PRISMRV_IRQ_COMPLETION_EVENTS \
	(EUR_CR_EVENT_STATUS_TA_FINISHED_MASK | \
	 EUR_CR_EVENT_STATUS_PIXELBE_END_RENDER_MASK)

/* consecutive completion events that retire no fence trigger a reset */
#define PRISMRV_RECOVERY_THRESHOLD	3
#define PRISMRV_HANG_TIMEOUT_MS		4000

/*
 * Release the GEM object references that submit_ioctl() transferred
 * into the fence.  Called from handle_completion() (normal path) and
 * from hw_fini() forced-retirement path.
 *
 * Must be called AFTER dma_fence_signal() so that any waiter waking
 * up cannot observe a fence that is signalled but whose BOs are still
 * being referenced.
 */
void prismrv_fence_release_bos(struct prismrv_fence *pf)
{
	u32 i;

	if (!pf->bos)
		return;
	for (i = 0; i < pf->num_bos; i++)
		if (pf->bos[i])
			drm_gem_object_put(pf->bos[i]);
	kvfree(pf->bos);
	pf->bos = NULL;
	pf->num_bos = 0;
}

/*
 * CCB retirement uses a 32-bit monotonic command counter instead of the
 * raw 8-bit ring offsets.
 *
 * The hardware only exposes read_offset modulo 256.  Comparing ring
 * distances with a half-range test (>= 128) breaks as soon as more than
 * 128 commands are outstanding, although prismrv_ccb_full() allows up
 * to 255.  Instead the driver extends read_offset to a 32-bit
 * "commands consumed" counter: because at most 255 commands can be
 * outstanding, the forward distance between the previously observed and
 * the current read_offset is unambiguous.  Every fence remembers the
 * counter value of its command (ccb_seq) and is retired once that value
 * is below the consumed counter.
 *
 * Returns the number of fences retired.
 */
/*
 * Extend the 8-bit hardware read_offset into the 32-bit consumed counter.
 * Must be called with event_lock held.
 *
 * The extension is unambiguous only if the hardware cannot have consumed
 * 256 or more commands since the previous sync.  It cannot consume more
 * than are outstanding (<= 255), and every submit calls this before
 * publishing a new command (prismrv_ccb_schedule()), so the number of
 * unobserved consumptions never exceeds the outstanding count even when
 * interrupt handling is delayed.
 *
 * Returns true if the counter advanced.
 */
/*
 * Ask for a GPU reset because the uKernel has stopped consuming commands.
 * The request records how many commands had been consumed; recovery_work
 * only resets if that number is still current, so a request made for a
 * job that has meanwhile finished cannot reset an unrelated job that was
 * submitted before the worker ran.
 */
void prismrv_request_recovery(struct prismrv_device *pv)
{
	unsigned long flags;

	spin_lock_irqsave(&pv->event_lock, flags);
	prismrv_ccb_sync_locked(pv);
	WRITE_ONCE(pv->recovery_req_completed, pv->ccb_completed);
	spin_unlock_irqrestore(&pv->event_lock, flags);
	schedule_work(&pv->recovery_work);
}

bool prismrv_ccb_sync_locked(struct prismrv_device *pv)
{
	u8 read_off = le32_to_cpu(READ_ONCE(pv->ccb_ctl->read_offset)) & 255;
	u8 delta = read_off - pv->ccb_last_read;

	pv->ccb_last_read = read_off;
	pv->ccb_completed += delta;
	return delta != 0;
}

static unsigned int prismrv_handle_completion(struct prismrv_device *pv)
{
	LIST_HEAD(signalled);
	unsigned int retired = 0;
	unsigned long flags;
	bool advanced;

	if (!pv->ccb)
		return 0;

	spin_lock_irqsave(&pv->event_lock, flags);
	advanced = prismrv_ccb_sync_locked(pv);
	while (!list_empty(&pv->pending_fences)) {
		struct prismrv_fence *pf =
			list_first_entry(&pv->pending_fences,
					 struct prismrv_fence, node);

		/*
		 * Vendor-ABI kicks complete when the uKernel has written the sequence number into the
		 * completion page (TA counter, or the 3D counter for the last kick of a scene); the CCB
		 * read offset only says the command was consumed.
		 */
		if (pf->vendor) {
			u32 done = pv->vfence ?
				   le32_to_cpu(READ_ONCE(pv->vfence[pf->v3d ? 1 : 0])) : 0;

			if ((s32)(done - pf->vseq) < 0)
				break;
		} else if ((s32)(pf->ccb_seq - pv->ccb_completed) >= 0)
			break;

		list_move_tail(&pf->node, &signalled);
	}
	spin_unlock_irqrestore(&pv->event_lock, flags);

	while (!list_empty(&signalled)) {
		struct prismrv_fence *pf =
			list_first_entry(&signalled, struct prismrv_fence, node);
		list_del_init(&pf->node);

		/*
		 * The GPU may have written any BO of the job (render
		 * targets) through its own non-coherent path: make the
		 * results visible to the CPU BEFORE anyone is told the job
		 * is done.
		 */
		for (unsigned int i = 0; i < pf->num_bos; i++)
			prismrv_bo_sync_for_cpu(pf->bos[i]);

		dma_fence_signal(&pf->base);
		/*
		 * Release the BO references AFTER signalling: waiters that
		 * wake up on the fence will see all BOs still referenced
		 * until we are done here.
		 */
		prismrv_fence_release_bos(pf);
		dma_fence_put(&pf->base);
		atomic_dec(&pv->busy_count);
		retired++;

		pm_runtime_mark_last_busy(pv->drm.dev);
		pm_runtime_put_autosuspend(pv->drm.dev);
	}

	if (retired || advanced) {
		wake_up(&pv->ccb_wq);
		WRITE_ONCE(pv->last_progress, jiffies);
		atomic_set(&pv->missed_completions, 0);
	}
	return retired;
}

static void prismrv_check_recovery(struct prismrv_device *pv)
{
	if (atomic_inc_return(&pv->missed_completions) <
	    PRISMRV_RECOVERY_THRESHOLD)
		return;

	atomic_set(&pv->missed_completions, 0);
	dev_err(pv->drm.dev,
		"%d completions without progress, resetting GPU\n",
		PRISMRV_RECOVERY_THRESHOLD);

	/* HWRecoveryResetSGX equivalent: soft reset + re-run the init
	 * sequence from a work item (sleeping allocations are not legal
	 * in IRQ context). */
	prismrv_request_recovery(pv);
}

void prismrv_recovery_work(struct work_struct *work)
{
	struct prismrv_device *pv =
		container_of(work, struct prismrv_device, recovery_work);
	int ret;

	/*
	 * Recovery only matters while work is outstanding, and outstanding
	 * work holds a runtime-PM reference, so the device cannot be
	 * suspended then.  A stale request that runs after the last fence
	 * retired (or after suspend) has nothing to recover and must not
	 * wake the GPU up just to reset it.
	 */
	if (!atomic_read(&pv->busy_count))
		return;

	ret = pm_runtime_resume_and_get(pv->drm.dev);
	if (ret) {
		dev_err(pv->drm.dev, "recovery: resume failed (%d)\n", ret);
		return;
	}

	/*
	 * Step 1: take the submit write-lock FIRST.
	 *
	 * down_write() waits until every concurrent submit_ioctl() has
	 * released its read-lock.  Only after all in-flight submits have
	 * returned from CCB/MMU operations do we reset the GPU.
	 *
	 * The previous order (soft_reset then down_write) allowed a
	 * submit that already held the read-lock to touch CCB/MMU after
	 * the GPU had been reset, corrupting whatever re-init followed.
	 */
	down_write(&pv->submit_rwsem);
	mutex_lock(&pv->init_mutex);

	{
		unsigned long flags;
		bool progressed;

		spin_lock_irqsave(&pv->event_lock, flags);
		prismrv_ccb_sync_locked(pv);
		progressed = pv->ccb_completed !=
			     READ_ONCE(pv->recovery_req_completed);
		spin_unlock_irqrestore(&pv->event_lock, flags);

		if (progressed) {
			dev_dbg(pv->drm.dev,
				"stale recovery request (GPU made progress)\n");
			mutex_unlock(&pv->init_mutex);
			up_write(&pv->submit_rwsem);
			pm_runtime_put_autosuspend(pv->drm.dev);
			return;
		}
	}

	if (!READ_ONCE(pv->hw_ready) || !atomic_read(&pv->busy_count)) {
		/* retired or torn down while we waited for the locks */
		mutex_unlock(&pv->init_mutex);
		up_write(&pv->submit_rwsem);
		pm_runtime_put_autosuspend(pv->drm.dev);
		return;
	}

	WRITE_ONCE(pv->hw_ready, false);

	/*
	 * Step 2: GPU soft-reset.
	 *
	 * Now that no submit can be in-flight (write-lock is held), it
	 * is safe to stop the GPU.  This halts all DMA so subsequent
	 * teardown of CCB/MMU memory cannot race live GPU accesses.
	 */
	prismrv_devfreq_pause(pv);
	prismrv_soft_reset(pv, true);
	pv->hw_recovery = true;

	/*
	 * Step 3: invalidate all BO GPU VAs under mmu_lock.
	 */
	mutex_lock(&pv->mmu_lock);
	prismrv_mmu_invalidate_all_bos(pv);
	mutex_unlock(&pv->mmu_lock);

	/*
	 * Step 4: tear down old HW state and reinitialise.
	 */
	/* DVFS was paused before the soft reset above */
	prismrv_hw_fini(pv);
	ret = prismrv_hw_init(pv);
	if (!ret)
		prismrv_devfreq_resume(pv);
	if (ret) {
		/*
		 * hw_ready stays false.  The runtime-PM core still thinks
		 * the device is active, so nothing would ever re-run the
		 * resume path; the next submit retries through
		 * prismrv_hw_reinit() instead of failing with -ENODEV
		 * forever.
		 */
		dev_err(pv->drm.dev,
			"recovery: re-initialisation failed (%d); will retry on next submit\n",
			ret);
	}

	mutex_unlock(&pv->init_mutex);
	up_write(&pv->submit_rwsem);
	atomic_inc(&pv->recovery_count);

	pm_runtime_mark_last_busy(pv->drm.dev);
	pm_runtime_put_autosuspend(pv->drm.dev);
}

/*
 * Hang watchdog: armed by every submit.  If work is outstanding and no
 * fence has retired for PRISMRV_HANG_TIMEOUT_MS, the uKernel is wedged
 * without raising any interrupt; schedule a reset.
 */
void prismrv_hang_work(struct work_struct *work)
{
	struct prismrv_device *pv =
		container_of(work, struct prismrv_device, hang_work.work);
	unsigned long last = READ_ONCE(pv->last_progress);

	if (!atomic_read(&pv->busy_count) || !READ_ONCE(pv->hw_ready))
		return;

	if (time_after(jiffies, last + msecs_to_jiffies(PRISMRV_HANG_TIMEOUT_MS))) {
		dev_err(pv->drm.dev, "no progress for %dms, resetting GPU\n",
			PRISMRV_HANG_TIMEOUT_MS);
		/* keep the registers the reset is about to wipe: they are the post-mortem of the wedged uKernel (DRM_PRISMRV_REG_READ, HANG_SNAPSHOT) */
		if (pv->hang_regs && pm_runtime_active(pv->drm.dev)) {
			u32 i;

			for (i = 0; i < pv->regs_size / 4; i++)
				pv->hang_regs[i] = readl(pv->regs + i * 4);
			WRITE_ONCE(pv->hang_regs_valid, true);
		}
		atomic_inc(&pv->hang_count);
		WRITE_ONCE(pv->last_progress, jiffies);
		prismrv_request_recovery(pv);
	}
	schedule_delayed_work(&pv->hang_work,
			      msecs_to_jiffies(PRISMRV_HANG_TIMEOUT_MS / 2));
}

/*
 * Hard IRQ: latch and acknowledge the event bits, then wake the thread.
 *
 * Retiring a fence has to do cache maintenance for every BO of the job
 * (dma_sync_sgtable_for_cpu(), potentially large) before the fence may
 * be signalled, so the real work runs in the IRQ thread.  Completion
 * itself is judged from the CCB read_offset in memory, not from the
 * status bits, so acknowledging first loses nothing.
 */
irqreturn_t prismrv_irq_handler(int irq, void *data)
{
	struct prismrv_device *pv = data;
	u32 status, enable, clear;

	/*
	 * The line is IRQF_SHARED and stays enabled while the GPU is
	 * powered down (its source is masked, not the line).  Touching the
	 * registers with the clocks off or the block in reset would hang
	 * the bus, so only look at them while the device is powered.
	 */
	if (!READ_ONCE(pv->hw_powered))
		return IRQ_NONE;

	status = readl(pv->regs + EUR_CR_EVENT_STATUS);
	enable = readl(pv->regs + EUR_CR_EVENT_HOST_ENABLE);
	status &= enable;

	/*
	 * Acknowledge EVERY enabled event, not just the ones this driver
	 * knows: an enabled-but-unacknowledged source would re-raise the
	 * line forever.  (The stock init script enables only SW_EVENT in
	 * EVENT_HOST_ENABLE and nothing in ENABLE2; the generic mask keeps
	 * working if a different script enables more.)
	 */
	clear = status & ~EUR_CR_EVENT_STATUS_MASTER_INTERRUPT_MASK;
	if (!clear)
		return IRQ_NONE;

	atomic_or(status, &pv->irq_events);
	writel(clear | EUR_CR_EVENT_HOST_CLEAR_MASTER_INTERRUPT_MASK,
	       pv->regs + EUR_CR_EVENT_HOST_CLEAR);
	return IRQ_WAKE_THREAD;
}

irqreturn_t prismrv_irq_thread(int irq, void *data)
{
	struct prismrv_device *pv = data;
	u32 status = atomic_xchg(&pv->irq_events, 0);

	/*
	 * A completion event that does not advance read_offset (no fence
	 * retired) while work is outstanding counts towards recovery.
	 * Events that are not completion events (SW housekeeping raised
	 * by the uKernel) say nothing about progress and are ignored;
	 * a silent hang is caught by the hang watchdog instead.
	 */
	/*
	 * The stock init script enables only EUR_CR_EVENT_SW_EVENT towards
	 * the host: the uKernel reports completions by raising a software
	 * event (and setting HostCtl.ui32InterruptFlags), NOT through the
	 * TA_FINISHED / PIXELBE_END_RENDER bits.  A SW event is therefore
	 * the normal completion trigger and must run the retirement scan.
	 * It is only an *indication*, so a scan that retires nothing says
	 * nothing about a hang; only the hardware completion bits (should a
	 * different script enable them) count towards recovery.
	 */
	if (status & (PRISMRV_IRQ_COMPLETION_EVENTS |
		      EUR_CR_EVENT_STATUS_SW_EVENT_MASK)) {
		if (!prismrv_handle_completion(pv) &&
		    (status & PRISMRV_IRQ_COMPLETION_EVENTS) &&
		    atomic_read(&pv->busy_count) > 0)
			prismrv_check_recovery(pv);
	}

	/*
	 * HostCtl flag path (vendor SGXMKIF_HOST_CTL convention): the uKernel
	 * raises bits in ui32InterruptFlags to request host-side services and
	 * the host acknowledges a bit by OR-ing it into ui32InterruptClearFlags
	 * once it has done the work.
	 *   HWR          the uKernel detected a lockup and asks for a hardware
	 *                recovery: start it and do NOT acknowledge here (the
	 *                reinit starts the uKernel from a fresh HostCtl);
	 *   IDLE, ACTIVE_POWER  informational / active-PM requests; active PM
	 *                is disabled (ActivePowManSampleRate = 0) so there is
	 *                nothing to do but acknowledge.
	 */
	if (READ_ONCE(pv->hw_ready) && pv->hostctl) {
		u32 flags = le32_to_cpu(READ_ONCE(pv->hostctl->ui32InterruptFlags));
		u32 clear = le32_to_cpu(READ_ONCE(pv->hostctl->ui32InterruptClearFlags));

		if ((flags & PRISMRV_EDM_INTERRUPT_HWR) &&
		    !(clear & PRISMRV_EDM_INTERRUPT_HWR)) {
			dev_warn(pv->drm.dev,
				 "uKernel requested hardware recovery (HostCtl flags 0x%x)\n",
				 flags);
			prismrv_request_recovery(pv);
		}
		flags &= ~(u32)PRISMRV_EDM_INTERRUPT_HWR;
		flags &= ~clear;			/* already acknowledged */
		if (flags) {
			WRITE_ONCE(pv->hostctl->ui32InterruptClearFlags,
				   cpu_to_le32(clear | flags));
			wmb();
			prismrv_kick_ukernel(pv);
		}
	}
	return IRQ_HANDLED;
}

/**
 * prismrv_hw_reinit() - bring a device whose hw_ready is false back up.
 *
 * Called from submit with a runtime-PM reference held (clocks are on).
 * hw_ready is false either because probe/resume could not initialise the
 * hardware or because a recovery failed half way; both leave the PM core
 * believing the device is active, so the resume callback would not run.
 */
int prismrv_hw_reinit(struct prismrv_device *pv)
{
	int ret = 0;

	down_write(&pv->submit_rwsem);
	mutex_lock(&pv->init_mutex);
	if (!READ_ONCE(pv->hw_ready)) {
		mutex_lock(&pv->mmu_lock);
		prismrv_mmu_invalidate_all_bos(pv);
		mutex_unlock(&pv->mmu_lock);
		prismrv_devfreq_pause(pv);
		prismrv_hw_fini(pv);
		pv->hw_recovery = true;
		ret = prismrv_hw_init(pv);
		if (!ret)
			prismrv_devfreq_resume(pv);
	}
	mutex_unlock(&pv->init_mutex);
	up_write(&pv->submit_rwsem);
	return ret;
}

/**
 * prismrv_hw_irq_quiesce() - stop the GPU raising host interrupts and wait
 * for any running handler / IRQ thread.  Leaves the line disabled
 * (disable_irq() depth +1); the caller must balance it with enable_irq().
 * Shared by hw_fini() and the failure path of hw_init(), which both free
 * the CCB and HostCtl block the handler dereferences.
 */
void prismrv_hw_irq_quiesce(struct prismrv_device *pv)
{
	if (pv->regs && READ_ONCE(pv->hw_powered)) {
		writel(0, pv->regs + EUR_CR_EVENT_HOST_ENABLE);
		writel(0, pv->regs + EUR_CR_EVENT_HOST_ENABLE2);
	}
	if (pv->irq >= 0)
		disable_irq(pv->irq);
	atomic_set(&pv->irq_events, 0);
}

/**
 * prismrv_power_down_irq() - mark the registers off-limits and wait until
 * no handler can still be reading them.  Call before the reset line is
 * asserted / the clocks are gated.
 */
void prismrv_power_down_irq(struct prismrv_device *pv)
{
	WRITE_ONCE(pv->hw_powered, false);
	if (pv->irq >= 0)
		synchronize_irq(pv->irq);
}
