/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note OR MIT */
/*
 * prismrv_drm.h — user API for the PrismRV DRM driver
 * (Imagination PowerVR SGX series GPUs).
 */
#ifndef _UAPI_PRISMRV_DRM_H_
#define _UAPI_PRISMRV_DRM_H_

#include "drm.h"

#include <linux/ioctl.h>
#include <linux/types.h>

/* Incremented when ABI-incompatible changes are made. */
#define PRISMRV_UAPI_VERSION		8

/* GPU virtual addresses are 32-bit (BIF MMU, 4 GiB space). */
typedef __u32 prismrv_dev_addr_t;

struct drm_prismrv_gem_create {
	__u64 size;		/* in bytes, page aligned by the kernel */
	__u32 flags;		/* PRISMRV_BO_* */
	__u32 handle;		/* out: GEM handle */
	__u32 gpu_va;		/* out: fixed GPU virtual address of the BO */
	__u32 heap;		/* PRISMRV_HEAP_* (v6+); 0 = the default window.  Older kernels reject != 0 (-EINVAL) */
};

#define PRISMRV_BO_CACHED	0x0	/* normal cached mapping (default) */
#define PRISMRV_BO_UNCACHED	(1U << 31) /* write-combine */

/*
 * GPU heaps (UAPI v6).  The vendor uKernel path is load-bearing on the heap layout: shader code must lie in the USSE code
 * heap (a PDS binding word is ((va - 0xf4000000) / 8) << 4 | 7), PDS objects in the PDS heaps, the CCB and the HW
 * render-data objects in the kernel-data heap.  Ids and bases are the vendor's (sgxconfig.h, measured in the captures:
 * analysis/GPU_MEMORY_MODEL.md).  A BO created with a heap gets the lowest free page-aligned range inside it; the
 * firmware's own objects are already reserved.  PRISMRV_PARAM_HEAPS reports the usable ids as a bitmask.
 */
#define PRISMRV_HEAP_DEFAULT		0	/* the pre-v6 window */
#define PRISMRV_HEAP_TA_DATA		1	/* 0xd0000000, 0x0cfff000 */
#define PRISMRV_HEAP_KERNEL_DATA	3	/* 0xf0000000, 0x02fff000 */
#define PRISMRV_HEAP_PIXEL_USSE		4	/* 0xf4000000, 0x04fff000 */
#define PRISMRV_HEAP_VERTEX_USSE	5	/* 0xfc000000, 0x01fff000 */
#define PRISMRV_HEAP_PDS_PIXEL		6	/* 0xe4000000, 0x01fff000 */
#define PRISMRV_HEAP_PDS_VERTEX		7	/* 0xec000000, 0x01bff000 */
#define PRISMRV_HEAP_SYNC		8	/* 0xe0000000, 0x00fff000 */
#define PRISMRV_HEAP_3DPARAM_CTX	10	/* 0xc8000000, 0x07fff000 */

struct drm_prismrv_gem_mmap_offset {
	__u32 handle;
	__u32 flags;
	__u64 offset;		/* out: fake mmap offset for drm_mmap() */
};

struct drm_prismrv_submit {
	__u32 cmd_handle;	/* GEM handle holding the command stream */
	__u32 cmd_size;		/* valid bytes in the command buffer */
	__u32 cmd_type;		/* PRISMRV_CMD_* service type */

	__u32 num_in_fences;	/* sync_file fds to wait on before start */
	__u64 in_fences;	/* pointer to __s32 array (not modified) */

	__u32 num_bos;		/* BOs referenced by this submit */
	__u32 pad0;		/* must be zero */
	__u64 bos;		/* pointer to __u32 GEM handle array */

	__s32 out_fence_fd;	/* out: sync_file fd signalling completion */
	__u32 pad1;		/* must be zero */
};

struct drm_prismrv_get_param {
	__u32 param;		/* PRISMRV_PARAM_* */
	__u32 pad;
	__u64 value;		/* out */
};

/*
 * History: UAPI v1 had a combined PRISMRV_PARAM_GPU_ID (value 1) that
 * returned the raw EUR_CR_CORE_REVISION value.  Since UAPI v2 value 1 is
 * PRISMRV_PARAM_CORE_ID (EUR_CR_CORE_ID) and the revision is a separate
 * parameter, because the two are separate hardware registers.  v1
 * userspace that queries "GPU_ID" now silently receives CORE_ID, so it
 * must check PRISMRV_PARAM_UAPI_VERSION (v3+) before trusting values.
 * v3 added GEM_CREATE.gpu_va, PARAM_UAPI_VERSION and PARAM_CMD_ABI.
 * v4 added GEM_WAIT.
 * v5 (ABI break, kernel and Mesa change together): struct drm_prismrv_submit
 *    has no implicit padding any more (cmd_type moved up, explicit pad0/pad1
 *    that must be zero), out_fence_fd is __s32, and the kernel no longer
 *    modifies num_in_fences; GET_PARAM.pad and GEM_MMAP_OFFSET.flags are now
 *    rejected when non-zero.
 */
#define PRISMRV_PARAM_CORE_ID		1 /* raw EUR_CR_CORE_ID register */
#define PRISMRV_PARAM_CORE_REVISION	5 /* raw EUR_CR_CORE_REVISION register */
#define PRISMRV_PARAM_CORE_COUNT	2 /* number of SGX MP cores */
#define PRISMRV_PARAM_UKERNEL_SIZE	3 /* size of the loaded uKernel image */
#define PRISMRV_PARAM_ERRATA		4 /* bitmask of active BRN workarounds */

/*
 * PRISMRV_PARAM_UAPI_VERSION returns PRISMRV_UAPI_VERSION so userspace can
 * detect the kernel ABI with a query instead of a failing ioctl.
 *
 * PRISMRV_PARAM_CMD_ABI describes how the kernel presents a submit to the
 * uKernel:
 *   PRISMRV_CMD_ABI_STREAM_V1: the command BO is opaque to the kernel.
 *     The kernel publishes one CCB entry with
 *       data[0] = GPU VA of the command BO, data[1] = cmd_size,
 *       data[2] = GPU VA of bos[0] (if num_bos >= 1).
 *     Interpreting the stream is the job of the loaded uKernel image
 *     (or the PrismRV emulator).  The stock vendor uKernel does NOT
 *     understand it: real-hardware rendering needs a uKernel that does,
 *     or a userspace that emits vendor TA/3D CCB commands.
 *   PRISMRV_CMD_ABI_VENDOR_TA (default): the loaded uKernel is the unmodified vendor one; the kernel patches its 0xDEADBEEF
 *     immediates itself and accepts only DRM_PRISMRV_SUBMIT_VENDOR (CAP_SYS_RAWIO).  DRM_PRISMRV_SUBMIT fails with
 *     -EOPNOTSUPP because the stock uKernel would read the STREAM_V1 words as a HW render context.
 *     Value 0: vendor_abi=0 and legacy_stream=0 - nothing can be submitted.
 *   All GPU addresses embedded in a command stream must be taken from
 *   drm_prismrv_gem_create.gpu_va; GEM handles mean nothing to the GPU.
 */
#define PRISMRV_PARAM_UAPI_VERSION	6
#define PRISMRV_PARAM_CMD_ABI		7
#define PRISMRV_CMD_ABI_STREAM_V1	1
#define PRISMRV_CMD_ABI_VENDOR_TA	2	/* stock vendor uKernel: DRM_PRISMRV_SUBMIT_VENDOR only; DRM_PRISMRV_SUBMIT returns -EOPNOTSUPP */
#define PRISMRV_PARAM_VENDOR_ABI	8	/* 1: DRM_PRISMRV_SUBMIT_VENDOR is enabled (vendor_abi=1) */
#define PRISMRV_PARAM_HANG_COUNT	10	/* UAPI v8: hang-watchdog expiries since the device probed */
#define PRISMRV_PARAM_RECOVERY_COUNT	11	/* UAPI v8: completed GPU recoveries (reset + re-initialisation) */
#define PRISMRV_PARAM_HEAPS		9	/* UAPI v6: bitmask of PRISMRV_HEAP_* ids GEM_CREATE accepts (bit 0 = default) */

/*
 * Surface formats used by SET_RT / SET_TEXTURE packets of STREAM_V1
 * (driver-independent codes, not DRM fourccs or Gallium pipe_format).
 */
#define PRISMRV_FMT_RGBA8_UNORM	0
#define PRISMRV_FMT_BGRA8_UNORM	1
#define PRISMRV_FMT_RGBA32F	2

/*
 * STREAM_V1 security contract.
 *
 * DRM_IOCTL_PRISMRV_SUBMIT is reachable from a render node, so every
 * caller is untrusted.
 *  - cmd_type must be PRISMRV_CMD_TA; all other values are -EINVAL (the
 *    remaining service routines are driver-internal).
 *  - The kernel copies the command stream and every TA packet block it
 *    references into kernel memory, validates the copies and runs a
 *    kernel-owned snapshot; later writes by userspace have no effect.
 *    Unknown opcodes, malformed packets, out-of-range state values and
 *    any GPU address range outside the BOs listed in
 *    drm_prismrv_submit.bos[] are rejected with -EINVAL.
 *  - SET_PROG_VS/FS carry NUL-terminated text restricted to the
 *    instruction subset mov, vmov, vmul, vmad, frcp, frsq, smp on
 *    r0-r255 / o0-o15 (smp slot < 8).  It has no memory access or
 *    branch instruction.  The executor must implement exactly this
 *    subset; the kernel does not (and cannot) police what a different
 *    uKernel would do with other opcodes.
 *  - Textures and render targets are plain data in listed BOs; the
 *    executor must keep texel and pixel accesses inside the validated
 *    extents (clamp/wrap), because shader coordinates are computed at
 *    run time.
 *  - Total snapshot size is limited to PRISMRV_STREAM_MAX_BYTES and
 *    at most 64 jobs may be in flight per device.
 * Packet layout and opcodes are documented in Mesa's
 * src/gallium/drivers/prismrv/prismrv_context.c.
 */
#define PRISMRV_STREAM_MAX_BYTES	(512 * 1024)

#define DRM_PRISMRV_GEM_CREATE		0x00
#define DRM_PRISMRV_GEM_MMAP_OFFSET	0x01
#define DRM_PRISMRV_SUBMIT		0x02
#define DRM_PRISMRV_GET_PARAM		0x03
#define DRM_PRISMRV_GEM_WAIT		0x04
#define DRM_PRISMRV_SUBMIT_VENDOR	0x05
#define DRM_PRISMRV_HWRC_CREATE		0x06
#define DRM_PRISMRV_REG_READ		0x07

#define DRM_IOCTL_PRISMRV_GEM_CREATE \
	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_GEM_CREATE, struct drm_prismrv_gem_create)
#define DRM_IOCTL_PRISMRV_GEM_MMAP_OFFSET \
	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_GEM_MMAP_OFFSET, struct drm_prismrv_gem_mmap_offset)
#define DRM_IOCTL_PRISMRV_SUBMIT \
	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_SUBMIT, struct drm_prismrv_submit)
/*
 * GEM_WAIT (UAPI v4): wait until the GPU has finished every job that uses
 * the BO, from ANY context or process - the BO's reservation object carries
 * the fences of all of them.  CPU access to a BO the GPU may touch (readback,
 * upload over data still being read) must be preceded by this; waiting for
 * the caller's own last job is not enough once a BO is shared.
 *  timeout_ns: relative; 0 polls.  Returns 0, -ETIME on timeout, -EINTR.
 * The data written by the GPU is CPU-visible once this returns (the kernel
 * does the cache maintenance before it signals).
 */
struct drm_prismrv_gem_wait {
	__u32 handle;
	__u32 flags;		/* must be 0 */
	__u64 timeout_ns;
};

#define DRM_IOCTL_PRISMRV_GEM_WAIT \
	_IOW(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_GEM_WAIT, struct drm_prismrv_gem_wait)
/*
 * Stock-uKernel TA kick.  Userspace builds the whole vendor command (the SGXMKIF_CMDTA block in its
 * client-CCB BO, TA stream, PDS/USSE programs, 3DREGISTERS, HWRTData); the kernel only fills what the
 * vendor kernel module filled (SGXMKIF_CMDTA_SHARED: completion status entries) and the CCB entry
 * (ServiceAddress, CacheControl, ui32Data[6] = {data0, hwrc_va, 0...}).  The GPU address space is
 * shared by all clients and the command can point anywhere in it, so this ioctl is root-only
 * (CAP_SYS_RAWIO) and disabled unless the module is loaded with vendor_abi=1.
 */
#define PRISMRV_VKICK_FIRST		(1U << 0)	/* bFirstKickOrResume */
#define PRISMRV_VKICK_LAST_IN_SCENE	(1U << 1)	/* bLastInScene: a 3D render follows */
#define PRISMRV_VKICK_ALL		(PRISMRV_VKICK_FIRST | PRISMRV_VKICK_LAST_IN_SCENE)

struct drm_prismrv_submit_vendor {
	__u32 ccb_handle;	/* GEM handle of the client CCB holding the CMDTA */
	__u32 ccb_offset;	/* byte offset of the CMDTA in that BO (4-aligned, 0x508 bytes must fit) */
	__u32 data0;		/* sCommand.ui32Data[0], passed through */
	__u32 hwrc_va;		/* sCommand.ui32Data[1]: device VA of the HW render context */
	__u32 flags;		/* PRISMRV_VKICK_* */
	__u32 pad0;		/* must be zero */

	__u32 num_bos;		/* every other BO the GPU will touch (stream, PDS, USSE, RT, textures...) */
	__u32 num_in_fences;
	__u64 bos;		/* pointer to __u32 GEM handle array */
	__u64 in_fences;	/* pointer to __s32 sync_file fd array */

	__s32 out_fence_fd;	/* out: sync_file fd (TA done; the 3D render when LAST_IN_SCENE) */
	__u32 pad1;		/* must be zero */
};

/*
 * UAPI v7: DRM_PRISMRV_HWRC_CREATE - the vendor SGXRegisterHWRenderContextKM (services4 sgxutils.c).  The kernel allocates the HW
 * render context in the kernel-data heap (PRISMRV_HEAP_KERNEL_DATA, 32-byte aligned; this kernel gives page alignment), copies the
 * user-built context image into it and overwrites the dword at pd_offset with the page-directory address in the format the
 * uKernel inserts into the BIF DirList registers.  User space cannot know that address, which is why this is a kernel service.
 * Needs the vendor ABI and CAP_SYS_RAWIO like SUBMIT_VENDOR.  Pass the returned handle in submit_vendor.bos[] so the GPU mapping
 * is populated; pass gpu_va as submit_vendor.hwrc_va.
 */
struct drm_prismrv_hwrc_create {
	__u64 data;		/* user pointer to the context image; 0 = zero-filled */
	__u32 size;		/* image size in bytes: 4-aligned, 8..4096 (vendor: ui32Sizeof_HWRENDERCONTEXT = 0x54) */
	__u32 pd_offset;	/* byte offset of the PD dword (vendor ui32OffsetToPDDevPAddr; 4-aligned, pd_offset + 4 <= size) */
	__u32 handle;		/* out: GEM handle of the context BO */
	__u32 gpu_va;		/* out: device VA of the context (sHWRenderContextDevVAddr) */
};

/*
 * UAPI v8: DRM_PRISMRV_REG_READ - read hardware registers for bring-up.  Needs the vendor ABI and CAP_SYS_RAWIO.  offset is a 4-aligned byte offset into the
 * register window and offset + count * 4 must stay inside it (the window size is PRISMRV_REG_WINDOW_SIZE from the DT resource, reported in `window` on return).
 * flags = 0 reads the live registers (the GPU is woken); PRISMRV_REG_HANG_SNAPSHOT instead returns the window as it was when the hang watchdog last expired,
 * captured before the reset wiped it (-ENODATA if no hang has happened).
 */
#define PRISMRV_REG_HANG_SNAPSHOT	1
#define PRISMRV_REG_MAX_DWORDS		1024
struct drm_prismrv_reg_read {
	__u32 offset;		/* byte offset, 4-aligned */
	__u32 count;		/* dwords, 1..PRISMRV_REG_MAX_DWORDS */
	__u32 flags;		/* PRISMRV_REG_HANG_SNAPSHOT or 0 */
	__u32 window;		/* out: size of the register window in bytes */
	__u64 data;		/* user pointer to __u32[count] */
};

#define DRM_IOCTL_PRISMRV_REG_READ \
	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_REG_READ, struct drm_prismrv_reg_read)
#define DRM_IOCTL_PRISMRV_HWRC_CREATE \
	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_HWRC_CREATE, struct drm_prismrv_hwrc_create)
#define DRM_IOCTL_PRISMRV_SUBMIT_VENDOR \
	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_SUBMIT_VENDOR, struct drm_prismrv_submit_vendor)
#define DRM_IOCTL_PRISMRV_GET_PARAM \
	_IOWR(DRM_IOCTL_BASE, DRM_COMMAND_BASE + DRM_PRISMRV_GET_PARAM, struct drm_prismrv_get_param)

#endif /* _UAPI_PRISMRV_DRM_H_ */
