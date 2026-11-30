/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * prismrv_device.h — core device state for the PrismRV SGX driver.
 */
#ifndef _PRISMRV_DEVICE_H_
#define _PRISMRV_DEVICE_H_

#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/firmware.h>
#include <linux/stddef.h>
#include <linux/platform_device.h>
#include <linux/devfreq.h>
#include <linux/reset.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/io.h>
#include <drm/drm_device.h>
#include <drm/drm_mm.h>
#include <drm/gpu_scheduler.h>
#include "prismrv_regs.h"

/* SGX core types (matches EUR_CR_CORE_REVISION designer/major fields) */
#define PRISMRV_CORE_SGX530	0x0130
#define PRISMRV_CORE_SGX531	0x0131
#define PRISMRV_CORE_SGX535	0x0135
#define PRISMRV_CORE_SGX540	0x0140
#define PRISMRV_CORE_SGX543	0x0143
#define PRISMRV_CORE_SGX544	0x0144
#define PRISMRV_CORE_SGX545	0x0145

/*
 * The uKernel and every device object the vendor loader (libsrv_init
 * SetupuKernel) creates are described by a "PRVUKFW1" firmware container
 * (mainline-tools/gen_ukernel_fw.py in the prismrv repo): the loader is run
 * once, offline, against the real SGX544 heap map, so each object arrives
 * with its final GPU VA and fully patched contents.  The kernel only maps
 * and copies them; it has no uKernel patch logic of its own.
 */
#define PRISMRV_UKFW_MAGIC	"PRVUKFW1"
#define PRISMRV_UKFW_MAX_OBJS	64

enum prismrv_uk_role {
	PRISMRV_UKR_CCB		= 1,	/* 256 x struct prismrv_ccb_cmd */
	PRISMRV_UKR_CCBCTL	= 2,	/* struct prismrv_ccb_ctl */
	PRISMRV_UKR_EVENTKICKER	= 3,
	PRISMRV_UKR_HOSTCTL	= 4,
	PRISMRV_UKR_TA3DCTL	= 5,
	PRISMRV_UKR_PTLAWB	= 6,
	PRISMRV_UKR_MISC	= 7,
	PRISMRV_UKR_EDMSTATUS	= 8,
	PRISMRV_UKR_UKERNEL	= 16,	/* master part of the stock uKernel */
};

struct prismrv_ukfw_hdr {
	char	magic[8];
	__le32	version;
	__le32	nobj;
} __packed;

struct prismrv_ukfw_obj {
	__le32	heap_id;
	__le32	attr;
	__le32	va;
	__le32	size;
	__le32	data_off;
	__le32	role;
} __packed;

struct prismrv_ukp_obj;
struct prismrv_uk_obj {
	u32		va;
	u32		size;
	u32		role;
	u32		data_off;
	void		*cpu;
	dma_addr_t	dma;
};

/* kernel-owned completion page: {TA done counter, 3D done counter}, written by the uKernel (CMDTA status entries) */
#define PRISMRV_VFENCE_VADDR	0x00c00000u

/* SGXMKIF_CMDTA_SHARED layout (non-generalised syncs, uKernel size table: CMDTA 0x508, CMDTA_SHARED 0x468) */
#define PRISMRV_CMDTA_SIZE		0x508
#define PRISMRV_CMDTA_SHARED_SIZE	0x468
#define PRISMRV_CMDTA_TA_STATUS		0x348	/* CTL_STATUS sCtlTAStatusInfo[32]: {dev addr, value} */
#define PRISMRV_CMDTA_3D_STATUS		0x448	/* CTL_STATUS sCtl3DStatusInfo[4] */
#define PRISMRV_CMDTA_CTRLFLAGS_READY	0x00000001

/* GPU VA of the 2 x HWRTData scratch area (not part of the loader output) */
#define PRISMRV_HWRTDATA_VADDR	0x00a00000u

/* ui32CacheControl bits of a CCB command (SGXMKIF_CC_INVAL_BIF_*) */
#define PRISMRV_CC_INVAL_BIF_PT	BIT(0)	/* page-table cache */
#define PRISMRV_CC_INVAL_BIF_PD	BIT(1)	/* directory cache */

/* kernel CCB: array of commands plus control block (sgx_mkif_km.h) */
struct prismrv_ccb_cmd {
	__le32 service_address;	/* USE handler address inside uKernel */
	__le32 cache_control;
	__le32 data[6];
} __packed;

struct prismrv_ccb_ctl {
	__le32 write_offset;	/* advanced by the kernel */
	__le32 read_offset;	/* consumed by the uKernel */
};

/* HostKickAddr service entry instruction indices in the uKernel image
 * (analysis/ukernel/SERVICE_ROUTINES.md); the CCB service address is the raw index (prismrv_hostkick_addr) */
enum prismrv_cmd_type {
	PRISMRV_CMD_TA = 0,
	PRISMRV_CMD_TRANSFER,
	PRISMRV_CMD_2D,
	PRISMRV_CMD_POWER,
	PRISMRV_CMD_CONTEXTSUSPEND,
	PRISMRV_CMD_CLEANUP,
	PRISMRV_CMD_GETMISCINFO,
	PRISMRV_CMD_PROCESS_QUEUES,
	PRISMRV_CMD_DATABREAKPOINT,
	PRISMRV_CMD_SETHWPERFSTATUS,
	PRISMRV_CMD_FLUSHPDCACHE,
	PRISMRV_CMD_COUNT
};


/*
 * HostCtl block shared with the uKernel: the leading part of the vendor
 * SGXMKIF_HOST_CTL (services4/include/sgx_mkif_km.h) for the MT6589 build
 * options (SUPPORT_HW_RECOVERY, no PVRSRV_USSE_EDM_BREAKPOINTS, no
 * FIX_HW_BRN_28889 on SGX544 rev 115).
 *
 * The layout is not a guess: the stock uKernel image addresses this block
 * through sa1 with dword offsets 0, 1, 2, 3, 8, 9, 12 and 14 (e.g. its first
 * store is [sa1,+14] <- 0xAD002700, the AssertFail code), exactly the dword
 * positions below (analysis/ukernel/ukernel_full_disasm.txt, evidence in
 * prismrv repo, analysis/LINUX_REVIEW_2026_10.md).  An earlier version of this struct
 * had InterruptFlags at 0, ClearFlags at 4, InitStatus at 8 and HostClock at
 * 12, which does not match the uKernel: it would have polled the wrong word
 * for "init complete" and treated InitStatus as interrupt flags.
 */
/* sizeof(SGXMKIF_HOST_CTL): the uKernel reports 0x8c in its struct-size table (Misc[+0x2c]) */
#define PRISMRV_HOST_CTL_SIZE	0x8c

struct prismrv_host_ctl {
	__le32 ui32InitStatus;			/* dword 0: uKernel -> host */
	__le32 ui32PowerStatus;			/* 1 */
	__le32 ui32CleanupStatus;		/* 2 */
	__le32 ui32uKernelDetectedLockups;	/* 3 (SUPPORT_HW_RECOVERY) */
	__le32 ui32HostDetectedLockups;		/* 4 */
	__le32 ui32HWRecoverySampleRate;	/* 5: uKernelFreq / HWRecoveryFreq */
	__le32 ui32uKernelTimerClock;		/* 6: core clock / uKernelFreq */
	__le32 ui32ActivePowManSampleRate;	/* 7: 0 = active PM disabled */
	__le32 ui32InterruptFlags;		/* 8: uKernel -> host requests */
	__le32 ui32InterruptClearFlags;		/* 9: host acknowledges (|=) */
	__le32 ui32BPSetClearSignal;		/* 10 */
	__le32 ui32NumActivePowerEvents;	/* 11 */
	__le32 ui32TimeWraps;			/* 12 */
	__le32 ui32HostClock;			/* 13: host clock at power-up */
	__le32 ui32AssertFail;			/* 14: uKernel assert code */
	/* performance-counter selectors, OpenCL delay, InterruptCount ... */
	u8 pad[PRISMRV_HOST_CTL_SIZE - 15 * 4];
} __packed;
static_assert(offsetof(struct prismrv_host_ctl, ui32InitStatus) == 0);
static_assert(offsetof(struct prismrv_host_ctl, ui32InterruptFlags) == 8 * 4);
static_assert(offsetof(struct prismrv_host_ctl, ui32InterruptClearFlags) == 9 * 4);
static_assert(offsetof(struct prismrv_host_ctl, ui32HostClock) == 13 * 4);
static_assert(offsetof(struct prismrv_host_ctl, ui32AssertFail) == 14 * 4);
static_assert(sizeof(struct prismrv_host_ctl) == PRISMRV_HOST_CTL_SIZE);

/* uKernel timing: vendor sysconfig.h for MT6589 */
#define PRISMRV_UKERNEL_FREQ_HZ		1000	/* SYS_SGX_PDS_TIMER_FREQ */
#define PRISMRV_HWRECOVERY_FREQ_HZ	100	/* SYS_SGX_HWRECOVERY_TIMEOUT_FREQ */
#define PRISMRV_DEFAULT_CORE_HZ		286000000 /* SYS_SGX_CLOCK_SPEED */

/* ui32InterruptFlags / ui32InterruptClearFlags bits (PVRSRV_USSE_EDM_INTERRUPT_*) */
#define PRISMRV_EDM_INTERRUPT_HWR		BIT(0)	/* uKernel asks for HW recovery */
#define PRISMRV_EDM_INTERRUPT_ACTIVE_POWER	BIT(1)
#define PRISMRV_EDM_INTERRUPT_IDLE		BIT(2)
#define PRISMRV_EDM_INIT_COMPLETE	BIT(0)

/* firmware-loaded init script record */
enum {
	PRISMRV_INIT_OP_WRITE = 1,
	PRISMRV_INIT_OP_READ  = 2,
	PRISMRV_INIT_OP_HALT  = 3,
};
struct prismrv_init_rec {
	__le32 op;
	__le32 offset;
	__le32 value;
};

/* per-core feature/errata description, selected by compatible + runtime rev */
struct prismrv_chip_info {
	const char *name;		/* e.g. "sgx544" */
	u32 core_id;			/* PRISMRV_CORE_* */
	unsigned int num_cores;		/* MP cores */
	bool has_isp2;			/* second ISP pipe present */
	bool has_multi_event_kick;	/* EVENT_KICK2 style kick */
	u32 clkgate_defaults;
};

struct prismrv_devfreq {
	struct devfreq *devfreq;
	ktime_t time_last_update;
	u64 busy_time;
	u64 idle_time;
	unsigned long busy_count;
	spinlock_t lock;
};

/* submission fence, signalled by the IRQ handler on completion */
struct prismrv_fence {
	struct dma_fence base;
	spinlock_t lock;
	struct list_head node;
	/*
	 * CCB slot index (0..255) at which this command was written.
	 * prismrv_handle_completion() uses the uKernel's read_offset to
	 * determine which slots have been consumed and signals only those
	 * fences.  Set to 0xFFFF if the slot is not yet known (pre-schedule)
	 * or during hw_fini unconditional retirement.
	 */
	u16 ccb_slot;

	/*
	 * Vendor-ABI kick: retired when the uKernel has written vseq into the
	 * completion page (TA counter, or the 3D counter when v3d), instead of
	 * by CCB read-offset advance.
	 */
	bool vendor;
	bool v3d;
	u32 vseq;

	/*
	 * 32-bit monotonic CCB command counter value of this command
	 * (see prismrv_handle_completion()).  The fence is retired once
	 * the consumed-command counter has advanced past it.
	 */
	u32 ccb_seq;

	/*
	 * GEM object references held for the lifetime of this job.
	 * The submit ioctl drops its own refs from objs[] immediately
	 * after enqueuing; these refs keep the BOs alive (and their GPU
	 * VA / MMU mappings valid) until the GPU has finished.
	 * Released in prismrv_fence_release_bos(), called from both
	 * handle_completion() and hw_fini() forced-retirement paths.
	 */
	struct drm_gem_object **bos;
	u32 num_bos;
};

struct prismrv_device {
	struct drm_device drm;		/* must be first */
	struct platform_device *pdev;
	const struct prismrv_chip_info *info;
	int irq;			/* Linux IRQ number (required) */

	void __iomem *regs;
	resource_size_t regs_size;
	struct reset_control *rstc;

	struct clk_bulk_data *clocks;	/* from devm_clk_bulk_get_all_enabled */
	int nr_clocks;
	struct clk *clk_core;	/* "core" (frequency-scaled) clock */
	struct clk *clk_hyd;	/* "hyd": enabled first, disabled last (vendor order) */

	/* runtime-detected hardware revision */
	u32 core_id;		/* raw EUR_CR_CORE_ID: designer/core fields */
	u32 core_revision;	/* raw EUR_CR_CORE_REVISION: major/minor/maint */
	u32 core_rev_major;
	u32 core_rev_minor;

	/* active BRN workaround bitmask (prismrv_errata.c) */
	u32 errata;

	/* MMU state */
	u32 pd_gpu_addr;		/* page directory in device space */
	u32 *pd_cpu;			/* page directory (kernel shadow) */
	u32 **pd_pts;			/* per-PDE page table cpu pointers */
	dma_addr_t *pd_pt_dma;		/* matching dma addresses */
	dma_addr_t pt_dma_addr;		/* scratch dma addr (PD alloc) */
	/*
	 * Serialises prismrv_mmu_map_locked() / prismrv_mmu_unmap_locked()
	 * and the PDE-allocation critical section within mmu_map_locked().
	 *
	 * Lock discipline:
	 *  - bo_pin_and_map() and bo_free() hold mmu_lock and call the
	 *    _locked() variants directly.
	 *  - hw_init() / errata_apply() / ccb_init() run under
	 *    submit_rwsem (write) + init_mutex, which prevents concurrent
	 *    bo_free(); they use the public prismrv_mmu_map/unmap() which
	 *    acquire mmu_lock internally.
	 *  - hw_fini() → mmu_fini() runs under mmu_lock (see hw_fini()).
	 *
	 * Always acquired AFTER submit_rwsem and init_mutex if those are
	 * needed; never acquire init_mutex or submit_rwsem while holding
	 * mmu_lock.
	 */
	struct mutex mmu_lock;
	/* BIF cache invalidations waiting for the next CCB command (vendor ui32CacheControl) */
	atomic_t cache_control;

	/*
	 * All live prismrv_bo objects, protected by bo_list_lock.
	 * Used by prismrv_mmu_invalidate_all_bos() during recovery /
	 * runtime-resume to clear bo->gpu_va so the next submit
	 * re-maps each BO into the new MMU context.
	 */
	struct list_head bo_list;
	spinlock_t bo_list_lock;

	/* GPU virtual address heap for BOs (prismrv_gem.c) */
	struct drm_mm va_mm;
	struct drm_mm heap_mm[11];		/* per vendor heap (PRISMRV_HEAP_*), index = heap id */
	struct drm_mm_node va_resv[64];	/* firmware objects reserved inside those heaps */
	struct mutex va_lock;

	/* uKernel */
	size_t ukernel_size;		/* master uKernel object size */
	const struct firmware *uk_fw;	/* PRVUKFW1 container, kept for restores */
	struct prismrv_uk_obj *uk_obj;
	struct prismrv_ukp_obj *uk_ukp;	/* same objects as seen by prismrv_ukpatch.c */
	unsigned int uk_nobj;
	/*
	 * Init-script firmware name derived at fw_load time from the
	 * DT "firmware-name" property (or the compile-time default).
	 * prismrv_hw_init() uses this so the file name stays consistent
	 * across runtime-resume calls.
	 */
	char fw_init_name[128];

	/* shared HostCtl block */
	struct prismrv_host_ctl *hostctl;

	/* kernel CCB + HWRTData render contexts */
	struct prismrv_ccb_cmd *ccb;	/* role CCB */
	struct prismrv_ccb_ctl *ccb_ctl;	/* role CCBCTL */
	__le32 *vfence;			/* completion page (see PRISMRV_VFENCE_VADDR) */
	dma_addr_t vfence_dma;
	atomic_t vendor_seq;
	spinlock_t ccb_lock;
	u32 ccb_submitted;	/* commands published; protected by ccb_lock */
	u32 ccb_completed;	/* commands consumed by the uKernel; event_lock */
	u32 recovery_req_completed;	/* ccb_completed when recovery was requested */
	u8 ccb_last_read;	/* read_offset at the last sync; event_lock */

	dma_addr_t hwrt_dma;
	void *hwrt;			/* 2 x 496 bytes (TA, 3D) */

	/* errata work-around allocations (prismrv_errata_apply) */
#define PRISMRV_ERRATA_BUF_PTLA_WB	0	/* BRN_31780 */
#define PRISMRV_ERRATA_BUF_CC_DM	1	/* BRN_36513 clear-clip DM stream */
#define PRISMRV_ERRATA_BUF_CC_INDEX	2
#define PRISMRV_ERRATA_BUF_CC_PDS	3
#define PRISMRV_ERRATA_BUF_CC_USE	4
#define PRISMRV_ERRATA_BUF_CC_PARAM	5
#define PRISMRV_ERRATA_BUF_COUNT	6
	struct {
		void *cpu;
		dma_addr_t dma;
		size_t size;
		u32 vaddr;
	} errata_buf[PRISMRV_ERRATA_BUF_COUNT];

	struct prismrv_devfreq devfreq;

	spinlock_t event_lock;		/* protects kicker + event masks */
	struct list_head pending_fences; /* completed in order by the IRQ */
	atomic_t missed_completions;
	atomic_t busy_count;
	u64 fence_context;		/* one dma_fence timeline: the CCB */
	atomic64_t fence_seqno;		/* assigned under submit_order */
	struct mutex submit_order;	/* seqno order == CCB order */
	bool hw_recovery;		/* next hw_init() follows a recovery (MCI reset) */
	bool hw_inited_once;
	bool hw_powered;		/* clocks on + reset released: registers are safe to touch */
	wait_queue_head_t ccb_wq;	/* woken when CCB slots free up */
	atomic_t devfreq_paused;	/* see prismrv_devfreq_pause() */
	atomic_t irq_events;		/* event bits latched by the hard IRQ */
	struct work_struct recovery_work;
	struct delayed_work hang_work;
	unsigned long last_progress;	/* jiffies of the last fence retirement */
	atomic_t hang_count, recovery_count;	/* UAPI v8 PRISMRV_PARAM_HANG_COUNT / RECOVERY_COUNT */
	u32 *hang_regs;			/* register window captured when the watchdog last expired (regs_size bytes) */
	bool hang_regs_valid;
	struct mutex init_mutex;	/* serialises prismrv_hw_init */
	/*
	 * Prevents concurrent submit and recovery tearing each other's
	 * state.  submit_ioctl() takes this read-side; recovery_work()
	 * takes it write-side (exclusive).  hw_ready is checked under
	 * the read lock so a recovery that clears it is fully visible.
	 */
	struct rw_semaphore submit_rwsem;

	wait_queue_head_t init_wq;
	bool hw_ready;
};

static inline struct prismrv_device *to_prismrv(struct drm_device *d)
{
	return container_of(d, struct prismrv_device, drm);
}

int prismrv_hw_init(struct prismrv_device *pv);
void prismrv_hw_fini(struct prismrv_device *pv);
/* low-level reset helpers, also called from recovery_work() */
/* BRN bit assignments */
#define PRISMRV_BRN_29954	BIT(0)	/* disable regbank split */
#define PRISMRV_BRN_31093	BIT(1)
#define PRISMRV_BRN_31195	BIT(2)
#define PRISMRV_BRN_31272	BIT(3)
#define PRISMRV_BRN_31542	BIT(4)
#define PRISMRV_BRN_31620	BIT(5)
#define PRISMRV_BRN_31671	BIT(6)
#define PRISMRV_BRN_31780	BIT(7)	/* PTLA write-back workaround */
#define PRISMRV_BRN_32044	BIT(8)
#define PRISMRV_BRN_32085	BIT(9)
#define PRISMRV_BRN_33920	BIT(10)
#define PRISMRV_BRN_36513	BIT(11)	/* clear-clip WA: extra buffers */
#define PRISMRV_BRN_31542_BIT	BIT(12)	/* internal: clear-clip family marker */

void prismrv_soft_reset(struct prismrv_device *pv, bool hw_recovery);
void prismrv_init_clocks(struct prismrv_device *pv);
void prismrv_bif_reset(struct prismrv_device *pv);
int  prismrv_fw_load(struct prismrv_device *pv);
int  prismrv_fw_map_objects(struct prismrv_device *pv);
struct prismrv_uk_obj *prismrv_uk_find(struct prismrv_device *pv, u32 role);
int prismrv_fw_init_fixup(struct prismrv_device *pv, u32 reg, u32 *val);
void prismrv_fw_release(struct prismrv_device *pv);
void prismrv_errata_init(struct prismrv_device *pv);
int prismrv_errata_apply(struct prismrv_device *pv);
void prismrv_errata_release(struct prismrv_device *pv);
u32 prismrv_read_revision(struct prismrv_device *pv);

int prismrv_mmu_init(struct prismrv_device *pv);
void prismrv_mmu_fini(struct prismrv_device *pv);
/* public wrappers — acquire pv->mmu_lock internally */
int  prismrv_mmu_map(struct prismrv_device *pv, u32 vaddr,
		     dma_addr_t phys, size_t size);
void prismrv_mmu_unmap(struct prismrv_device *pv, u32 vaddr, size_t size);
/* _locked variants for callers that already hold pv->mmu_lock */
int  prismrv_mmu_map_locked(struct prismrv_device *pv, u32 vaddr,
			     dma_addr_t phys, size_t size);
void prismrv_mmu_unmap_locked(struct prismrv_device *pv, u32 vaddr,
			       size_t size);

irqreturn_t prismrv_irq_handler(int irq, void *data);
irqreturn_t prismrv_irq_thread(int irq, void *data);
int prismrv_hw_reinit(struct prismrv_device *pv);
int prismrv_gem_wait_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file);
int prismrv_gem_prepare(struct drm_gem_object **objs, u32 count);
int prismrv_wait_in_fences(u32 num_fds, const u32 __user *user_fds);
void prismrv_hw_irq_quiesce(struct prismrv_device *pv);
void prismrv_power_down_irq(struct prismrv_device *pv);
void prismrv_devfreq_pause(struct prismrv_device *pv);
void prismrv_devfreq_resume(struct prismrv_device *pv);
void prismrv_bo_sync_for_device(struct drm_gem_object *obj);
int prismrv_bo_write_locked(struct drm_gem_object *bo, u64 off, const void *src, size_t len);
/*
 * USE code banks (analysis/MEMORY_MAP.md).  EUR_CR_USE_CODE_BASE_n = (bank VA >> 6) | DM << 26 (sgx544defs.h: ADDR bits 25:0, DM bits
 * 27:26), one bank per 1 << SGX_USE_CODE_SEGMENT_RANGE_BITS bytes of its code heap (vendor sgxinit.c: heap size = banks << BITS, minus
 * one page).  The stock init script writes banks 0..9 = pixel heap (DM 1), 10..13 = vertex heap (DM 0), 14 untouched, 15 = uKernel (DM 3).
 */
#define PRISMRV_USE_CODE_SEGMENT_BITS	23
#define PRISMRV_USE_CODE_PIXEL_BASE	0xf4000000u
#define PRISMRV_USE_CODE_PIXEL_BANKS	10
#define PRISMRV_USE_CODE_VERTEX_BASE	0xfc000000u
#define PRISMRV_USE_CODE_VERTEX_BANKS	4
#define PRISMRV_USE_CODE_KERNEL_BASE	0xe8000000u

extern bool prismrv_vendor_abi;
extern bool prismrv_legacy_stream;
struct drm_prismrv_submit_vendor;
int prismrv_reg_read_ioctl(struct drm_device *dev, void *data, struct drm_file *file);
int prismrv_hwrc_create_ioctl(struct drm_device *dev, void *data, struct drm_file *file);
int prismrv_submit_vendor_ioctl(struct drm_device *dev, void *data, struct drm_file *file);
void prismrv_bo_sync_for_cpu(struct drm_gem_object *obj);
void prismrv_recovery_work(struct work_struct *work);
bool prismrv_ccb_sync_locked(struct prismrv_device *pv);
void prismrv_request_recovery(struct prismrv_device *pv);
void prismrv_hang_work(struct work_struct *work);

int prismrv_submit_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file);
/* shmem helper callback — must be declared here so prismrv_gem.c sees
 * the prototype before the definition and avoids -Wmissing-prototypes */
struct drm_gem_object *prismrv_gem_create_object(struct drm_device *dev,
						 size_t size);
/* called from handle_completion() and hw_fini() to release BO refs */
void prismrv_fence_release_bos(struct prismrv_fence *pf);

int prismrv_gem_create_ioctl(struct drm_device *dev, void *data,
			     struct drm_file *file);
int prismrv_gem_mmap_offset_ioctl(struct drm_device *dev, void *data,
				  struct drm_file *file);
int prismrv_get_param_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file);

int prismrv_gem_populate(struct prismrv_device *pv,
			 struct drm_gem_object **objs, u32 count);
u32 prismrv_bo_gpuva(struct drm_gem_object *obj);
int prismrv_va_reserve(struct prismrv_device *pv, u32 va, u32 size);
struct drm_gem_object *prismrv_bo_create_heap(struct prismrv_device *pv, size_t size, u32 flags, u32 heap);
struct drm_gem_object *prismrv_bo_create(struct prismrv_device *pv,
					 size_t size, u32 flags);
typedef int (*prismrv_read_bo_fn)(void *ctx, struct drm_gem_object *bo,
				  u64 off, void *dst, size_t len);
int prismrv_validate_stream(struct prismrv_device *pv, const u32 *stream,
			    size_t words, struct drm_gem_object **bos,
			    unsigned int num_bos);
int prismrv_validate_ta(const u32 *ta, size_t words);
bool prismrv_stream_next(const u32 *stream, size_t words, size_t *pos,
			 u32 *op, u32 *n, const u32 **payload);
size_t prismrv_stream_snapshot_size(const u32 *stream, size_t words);
int prismrv_stream_snapshot_fill(const u32 *stream, size_t words,
				 struct drm_gem_object **bos,
				 unsigned int num_bos, u32 snap_va, void *out,
				 prismrv_read_bo_fn read_bo, void *ctx);
int prismrv_va_init(struct prismrv_device *pv);
void prismrv_va_fini(struct prismrv_device *pv);
void prismrv_mmu_invalidate_all_bos(struct prismrv_device *pv);

int prismrv_devfreq_init(struct prismrv_device *pv);
void prismrv_devfreq_fini(struct prismrv_device *pv);

int prismrv_ccb_init(struct prismrv_device *pv);
void prismrv_ccb_fini(struct prismrv_device *pv);


/**
 * prismrv_kick_ukernel() - raise the "new work / host event" kick the uKernel
 * waits for.
 *
 * Mirrors the vendor driver (sgxinit.c, sgxutils.c): the kick is written to
 * the register bank of CORE 0, not to bank 0 where EVENT_STATUS is read, and
 * SGX544 (SGX_FEATURE_MULTI_EVENT_KICK) uses EUR_CR_EVENT_KICK2 rather than
 * EUR_CR_EVENT_KICK:
 *   SGX_MP_CORE_SELECT(EUR_CR_EVENT_KICK2, 0) <- EUR_CR_EVENT_KICK2_NOW_MASK
 * Writing EVENT_KICK in the plain (bank 0) window, as the driver did before,
 * is not what the stock driver ever does.  Callers order their memory writes
 * (CCB, HostCtl) with wmb() before calling this.
 */
static inline void prismrv_kick_ukernel(struct prismrv_device *pv)
{
	if (pv->info->has_multi_event_kick)
		writel(EUR_CR_EVENT_KICK2_NOW_MASK,
		       pv->regs + PRISMRV_MP_CORE_SELECT(EUR_CR_EVENT_KICK2, 0));
	else
		writel(EUR_CR_EVENT_KICK_NOW_MASK,
		       pv->regs + PRISMRV_MP_CORE_SELECT(EUR_CR_EVENT_KICK, 0));
}

#endif /* _PRISMRV_DEVICE_H_ */
