// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * prismrv_gem.c — GEM buffer objects (drm_gem_shmem_helper backed).
 *
 * Buffers are shmem backed; pages are pinned and DMA-mapped through the
 * shmem helper's sg_table when the object is first mapped into the GPU
 * MMU (at submit time).  Userspace accesses pages via the standard GEM
 * mmap path (drm_gem_shmem_vm_ops).
 */
#include <linux/dma-mapping.h>
#include <linux/pm_runtime.h>
#include <linux/list.h>
#include <linux/sizes.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_prime.h>
#include <drm/drm_file.h>
#include <drm/drm_device.h>
#include <drm/drm_mm.h>

#include <uapi/drm/prismrv_drm.h>
#include "prismrv_device.h"

/*
 * GPU virtual address heap: a drm_mm range in the 32-bit BIF space, above
 * the uKernel region and the fixed firmware carve-outs.  A BO's GPU VA is
 * assigned once at creation and stays fixed for the BO's lifetime (it is
 * returned to userspace by GEM_CREATE so command streams can embed it);
 * only the MMU *mapping* is torn down and rebuilt across runtime suspend
 * and GPU recovery.
 */
#define PRISMRV_VA_BASE		0x10000000u
#define PRISMRV_VA_SIZE		0x30000000u

/* Vendor heap table (sgxconfig.h; measured: analysis/GPU_MEMORY_MODEL.md section 3).  Heap 0 is the pre-v6 window below. */
static const struct { u32 base, size; } prismrv_heaps[11] = {
	[PRISMRV_HEAP_TA_DATA]		= { 0xd0000000u, 0x0cfff000u },
	[PRISMRV_HEAP_KERNEL_DATA]	= { 0xf0000000u, 0x02fff000u },
	[PRISMRV_HEAP_PIXEL_USSE]	= { 0xf4000000u, 0x04fff000u },
	[PRISMRV_HEAP_VERTEX_USSE]	= { 0xfc000000u, 0x01fff000u },
	[PRISMRV_HEAP_PDS_PIXEL]	= { 0xe4000000u, 0x01fff000u },
	[PRISMRV_HEAP_PDS_VERTEX]	= { 0xec000000u, 0x01bff000u },
	[PRISMRV_HEAP_SYNC]		= { 0xe0000000u, 0x00fff000u },
	[PRISMRV_HEAP_3DPARAM_CTX]	= { 0xc8000000u, 0x07fff000u },
};

/* the code heaps are exactly their banks' worth of address space, minus the guard page (vendor sgxinit.c) */
static_assert(0x04fff000u == (PRISMRV_USE_CODE_PIXEL_BANKS << PRISMRV_USE_CODE_SEGMENT_BITS) - 0x1000u);
static_assert(0x01fff000u == (PRISMRV_USE_CODE_VERTEX_BANKS << PRISMRV_USE_CODE_SEGMENT_BITS) - 0x1000u);

static bool prismrv_heap_valid(u32 heap)
{
	return heap == PRISMRV_HEAP_DEFAULT ||
	       (heap < ARRAY_SIZE(prismrv_heaps) && prismrv_heaps[heap].size);
}

struct prismrv_bo {
	struct drm_gem_shmem_object base;
	struct drm_mm_node va_node;	/* GPU VA range, fixed for BO life */
	bool va_allocated;
	bool mapped;			/* PTEs present in the current MMU */
	struct list_head bo_node;	/* prismrv_device.bo_list */
};

int prismrv_va_init(struct prismrv_device *pv)
{
	unsigned int i;

	mutex_init(&pv->va_lock);
	drm_mm_init(&pv->va_mm, PRISMRV_VA_BASE, PRISMRV_VA_SIZE);
	for (i = 0; i < ARRAY_SIZE(prismrv_heaps); i++)
		if (prismrv_heaps[i].size)
			drm_mm_init(&pv->heap_mm[i], prismrv_heaps[i].base, prismrv_heaps[i].size);
	return 0;
}

/*
 * Reserve a firmware object's fixed GPU VA range inside the vendor heap that contains it, so GEM_CREATE never hands it
 * out.  Idempotent (firmware reload).  Ranges outside the heap table (kernel-code heap 2, the 0x0C000000 image) need no
 * reservation: no BO can be allocated there.
 */
int prismrv_va_reserve(struct prismrv_device *pv, u32 va, u32 size)
{
	unsigned int h, i;
	int ret = 0;

	for (h = 1; h < ARRAY_SIZE(prismrv_heaps); h++) {
		if (!prismrv_heaps[h].size || va < prismrv_heaps[h].base ||
		    va - prismrv_heaps[h].base >= prismrv_heaps[h].size)
			continue;
		mutex_lock(&pv->va_lock);
		for (i = 0; i < ARRAY_SIZE(pv->va_resv); i++) {
			if (drm_mm_node_allocated(&pv->va_resv[i])) {
				if (pv->va_resv[i].start == va)
					goto out;	/* already reserved */
				continue;
			}
			pv->va_resv[i].start = va;
			pv->va_resv[i].size = PAGE_ALIGN(size);
			ret = drm_mm_reserve_node(&pv->heap_mm[h], &pv->va_resv[i]);
			goto out;
		}
		ret = -ENOSPC;
out:
		mutex_unlock(&pv->va_lock);
		return ret;
	}
	return 0;
}

void prismrv_va_fini(struct prismrv_device *pv)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pv->va_resv); i++)
		if (drm_mm_node_allocated(&pv->va_resv[i]))
			drm_mm_remove_node(&pv->va_resv[i]);
	for (i = 0; i < ARRAY_SIZE(prismrv_heaps); i++)
		if (prismrv_heaps[i].size)
			drm_mm_takedown(&pv->heap_mm[i]);
	drm_mm_takedown(&pv->va_mm);
}

static inline struct prismrv_bo *to_prbo(struct drm_gem_object *obj)
{
	return container_of(to_drm_gem_shmem_obj(obj), struct prismrv_bo, base);
}

static void prismrv_bo_free(struct drm_gem_object *obj)
{
	struct prismrv_device *pv = to_prismrv(obj->dev);
	struct prismrv_bo *bo = to_prbo(obj);

	/*
	 * Lock order (device-wide): mmu_lock -> bo_list_lock.
	 * prismrv_mmu_invalidate_all_bos() is called with mmu_lock held and
	 * then takes bo_list_lock; taking them in the opposite order here
	 * (as an earlier revision did) is an ABBA deadlock against runtime
	 * suspend / GPU recovery.  The last GEM reference can be dropped at
	 * any time, so nothing else serialises this against them.
	 */
	mutex_lock(&pv->mmu_lock);
	spin_lock(&pv->bo_list_lock);
	list_del(&bo->bo_node);
	spin_unlock(&pv->bo_list_lock);

	/*
	 * If recovery/runtime suspend already tore the MMU down, ->mapped
	 * was cleared by prismrv_mmu_invalidate_all_bos() and there is
	 * nothing to unmap (unmap_locked also tolerates pd_pts == NULL).
	 */
	if (bo->mapped) {
		prismrv_mmu_unmap_locked(pv, bo->va_node.start, obj->size);
		bo->mapped = false;
	}
	mutex_unlock(&pv->mmu_lock);

	if (bo->va_allocated) {
		mutex_lock(&pv->va_lock);
		drm_mm_remove_node(&bo->va_node);
		mutex_unlock(&pv->va_lock);
		bo->va_allocated = false;
	}
	drm_gem_shmem_free(&bo->base);
}

static const struct drm_gem_object_funcs prismrv_gem_funcs = {
	.free = prismrv_bo_free,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

/*
 * shmem helper callback: allocate the driver BO wrapper so that the
 * helper initialises its state inside prismrv_bo (container_of layout).
 * This replaces a previous open-coded drm_gem_object_init() call that
 * left the drm_gem_shmem_object state uninitialised.
 */
struct drm_gem_object *
prismrv_gem_create_object(struct drm_device *dev, size_t size)
{
	struct prismrv_device *pv = to_prismrv(dev);
	struct prismrv_bo *bo;

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	bo->base.base.funcs = &prismrv_gem_funcs;
	INIT_LIST_HEAD(&bo->bo_node);

	spin_lock(&pv->bo_list_lock);
	list_add(&bo->bo_node, &pv->bo_list);
	spin_unlock(&pv->bo_list_lock);

	return &bo->base.base;
}

/**
 * prismrv_bo_create() - allocate a BO with a fixed GPU VA range.
 * @flags: PRISMRV_BO_*
 *
 * Used by the create ioctl and, with no GEM handle, for the kernel-owned
 * command-stream snapshots that userspace can neither map nor modify.
 */
struct drm_gem_object *prismrv_bo_create(struct prismrv_device *pv,
					 size_t size, u32 flags)
{
	return prismrv_bo_create_heap(pv, size, flags, PRISMRV_HEAP_DEFAULT);
}

struct drm_gem_object *prismrv_bo_create_heap(struct prismrv_device *pv,
					      size_t size, u32 flags, u32 heap)
{
	struct drm_gem_shmem_object *shmem;
	struct prismrv_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	shmem = drm_gem_shmem_create(&pv->drm, size);
	if (IS_ERR(shmem))
		return ERR_CAST(shmem);

	bo = to_prbo(&shmem->base);
	mutex_lock(&pv->va_lock);
	if (heap == PRISMRV_HEAP_DEFAULT)
		ret = drm_mm_insert_node_generic(&pv->va_mm, &bo->va_node, size,
						 SZ_4K, 0, DRM_MM_INSERT_BEST);
	else	/* a vendor heap: lowest free range, like the vendor's bump allocator (first object at the bare base) */
		ret = drm_mm_insert_node_generic(&pv->heap_mm[heap], &bo->va_node, size,
						 SZ_4K, 0, DRM_MM_INSERT_LOW);
	mutex_unlock(&pv->va_lock);
	if (ret) {
		drm_gem_object_put(&shmem->base);
		return ERR_PTR(ret);
	}
	bo->va_allocated = true;

	/* write-combine must be set before the first vmap */
	if (flags & PRISMRV_BO_UNCACHED)
		shmem->map_wc = true;
	return &shmem->base;
}

int prismrv_gem_create_ioctl(struct drm_device *dev, void *data,
			     struct drm_file *file)
{
	struct prismrv_device *pv = to_prismrv(dev);
	struct drm_prismrv_gem_create *args = data;
	struct drm_gem_object *obj;
	int ret;

	if (args->flags & ~PRISMRV_BO_UNCACHED || !prismrv_heap_valid(args->heap))
		return -EINVAL;
	if (args->size == 0 || args->size > SZ_256M)
		return -EINVAL;
	args->size = PAGE_ALIGN(args->size);

	obj = prismrv_bo_create_heap(pv, args->size, args->flags, args->heap);
	if (IS_ERR(obj))
		return PTR_ERR(obj);

	args->gpu_va = to_prbo(obj)->va_node.start;
	ret = drm_gem_handle_create(file, obj, &args->handle);
	drm_gem_object_put(obj);
	return ret;
}

int prismrv_gem_mmap_offset_ioctl(struct drm_device *dev, void *data,
				  struct drm_file *file)
{
	struct drm_prismrv_gem_mmap_offset *args = data;
	struct drm_gem_object *obj;
	int ret;

	if (args->flags)		/* reserved */
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	ret = drm_gem_create_mmap_offset(obj);
	if (ret == 0)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);
	drm_gem_object_put(obj);
	return ret;
}

/*
 * Pin the BO's pages and DMA-map them (shmem sg table).  This takes the
 * BO's reservation lock internally, so it must run BEFORE submit_rwsem is
 * taken: a submit that waits for a reservation lock while holding the
 * read side of submit_rwsem can deadlock against recovery, which wants the
 * write side while the lock's owner is itself waiting for the semaphore.
 */
int prismrv_gem_prepare(struct drm_gem_object **objs, u32 count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		struct sg_table *sgt =
			drm_gem_shmem_get_pages_sgt(to_drm_gem_shmem_obj(objs[i]));

		if (IS_ERR(sgt))
			return PTR_ERR(sgt);
	}
	return 0;
}

/*
 * Write the BO's PTEs.  Needs the MMU alive, so it runs under submit_rwsem
 * (read); it uses the sg table prismrv_gem_prepare() created and takes only
 * mmu_lock - no reservation lock, nothing that can sleep for long.
 */
static int prismrv_bo_map(struct prismrv_device *pv, struct prismrv_bo *bo)
{
	struct sg_table *sgt = bo->base.sgt;
	struct scatterlist *sg;
	unsigned int i;
	size_t va_off = 0;
	int ret;

	if (READ_ONCE(bo->mapped))
		return 0;
	if (WARN_ON(!sgt))
		return -EINVAL;

	mutex_lock(&pv->mmu_lock);
	if (bo->mapped) {
		mutex_unlock(&pv->mmu_lock);
		return 0;
	}

	for_each_sgtable_dma_sg(sgt, sg, i) {
		size_t len = sg_dma_len(sg);

		ret = prismrv_mmu_map_locked(pv, bo->va_node.start + va_off,
					     sg_dma_address(sg), len);
		if (ret)
			goto err_unmap;
		va_off += len;
	}

	/* PTEs must be globally visible before ->mapped is published */
	smp_wmb();
	WRITE_ONCE(bo->mapped, true);
	mutex_unlock(&pv->mmu_lock);
	return 0;

err_unmap:
	prismrv_mmu_unmap_locked(pv, bo->va_node.start, va_off);
	mutex_unlock(&pv->mmu_lock);
	return ret;
}

int prismrv_gem_populate(struct prismrv_device *pv, struct drm_gem_object **objs,
			 u32 count)
{
	unsigned int i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = prismrv_bo_map(pv, to_prbo(objs[i]));
		if (ret)
			return ret;
	}
	return 0;
}

/**
 * prismrv_mmu_invalidate_all_bos() - forget every BO's MMU mapping.
 *
 * Called before the MMU page tables are torn down (runtime suspend,
 * recovery).  The GPU VA of a BO is stable, so only ->mapped is cleared;
 * the next submit re-creates the PTEs in the fresh MMU context.
 *
 * Callers hold mmu_lock + init_mutex + submit_rwsem (write).  That
 * excludes pin_and_map(), but NOT the last GEM reference being dropped:
 * bo_free() serialises against this function through mmu_lock (lock
 * order mmu_lock -> bo_list_lock everywhere).
 */
void prismrv_mmu_invalidate_all_bos(struct prismrv_device *pv)
{
	struct prismrv_bo *bo;

	spin_lock(&pv->bo_list_lock);
	list_for_each_entry(bo, &pv->bo_list, bo_node)
		WRITE_ONCE(bo->mapped, false);
	spin_unlock(&pv->bo_list_lock);
}

u32 prismrv_bo_gpuva(struct drm_gem_object *obj)
{
	return to_prbo(obj)->va_node.start;
}

int prismrv_get_param_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file)
{
	struct prismrv_device *pv = to_prismrv(dev);
	struct drm_prismrv_get_param *args = data;

	if (args->pad)			/* reserved, must be zero */
		return -EINVAL;

	switch (args->param) {
	case PRISMRV_PARAM_CORE_ID:
		/* raw EUR_CR_CORE_ID: [31:16] designer, [15:0] core */
		args->value = pv->core_id;
		break;
	case PRISMRV_PARAM_CORE_REVISION:
		/* raw EUR_CR_CORE_REVISION: [23:16] major, [15:8] minor,
		 *                            [7:0] maintenance */
		args->value = pv->core_revision;
		break;
	case PRISMRV_PARAM_CORE_COUNT:
		args->value = pv->info->num_cores;
		break;
	case PRISMRV_PARAM_UKERNEL_SIZE:
		args->value = pv->ukernel_size;
		break;
	case PRISMRV_PARAM_ERRATA:
		args->value = pv->errata;
		break;
	case PRISMRV_PARAM_UAPI_VERSION:
		args->value = PRISMRV_UAPI_VERSION;
		break;
	case PRISMRV_PARAM_VENDOR_ABI:
		args->value = prismrv_vendor_abi ? 1 : 0;
		break;
	case PRISMRV_PARAM_CMD_ABI:
		/* what a submit can actually use: STREAM_V1 only on a custom uKernel; otherwise the stock-uKernel vendor kick */
		args->value = prismrv_legacy_stream ? PRISMRV_CMD_ABI_STREAM_V1 :
			      prismrv_vendor_abi ? PRISMRV_CMD_ABI_VENDOR_TA : 0;
		break;
	case PRISMRV_PARAM_HEAPS: {
		unsigned int h;

		args->value = 1;	/* default window */
		for (h = 1; h < ARRAY_SIZE(prismrv_heaps); h++)
			if (prismrv_heaps[h].size)
				args->value |= 1ull << h;
		break;
	}
	case PRISMRV_PARAM_HANG_COUNT:
		args->value = atomic_read(&pv->hang_count);
		break;
	case PRISMRV_PARAM_RECOVERY_COUNT:
		args->value = atomic_read(&pv->recovery_count);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

/*
 * DRM_PRISMRV_REG_READ: bring-up register access (CAP_SYS_RAWIO, vendor ABI).  Live reads wake the GPU for the duration; the hang snapshot is what the watchdog
 * captured before the reset.
 */
int prismrv_reg_read_ioctl(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct prismrv_device *pv = to_prismrv(dev);
	struct drm_prismrv_reg_read *args = data;
	u32 *buf, i;
	int ret = 0;

	args->window = pv->regs_size;
	if (!args->count || args->count > PRISMRV_REG_MAX_DWORDS || (args->offset & 3) ||
	    args->offset > pv->regs_size || args->count * 4 > pv->regs_size - args->offset || (args->flags & ~PRISMRV_REG_HANG_SNAPSHOT))
		return -EINVAL;
	buf = kmalloc_array(args->count, sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (args->flags & PRISMRV_REG_HANG_SNAPSHOT) {
		if (!READ_ONCE(pv->hang_regs_valid) || !pv->hang_regs) {
			ret = -ENODATA;
			goto out;
		}
		for (i = 0; i < args->count; i++)
			buf[i] = pv->hang_regs[args->offset / 4 + i];
	} else {
		ret = pm_runtime_resume_and_get(pv->drm.dev);
		if (ret < 0)
			goto out;
		for (i = 0; i < args->count; i++)
			buf[i] = readl(pv->regs + args->offset + i * 4);
		pm_runtime_mark_last_busy(pv->drm.dev);
		pm_runtime_put_autosuspend(pv->drm.dev);
	}
	if (copy_to_user(u64_to_user_ptr(args->data), buf, args->count * 4))
		ret = -EFAULT;
out:
	kfree(buf);
	return ret;
}

/*
 * Non-coherent DMA ownership hand-over.  The BO's pages are DMA-mapped
 * once (drm_gem_shmem_get_pages_sgt) and stay mapped for the BO's life,
 * so the CPU/device caches must be synchronised explicitly whenever the
 * owner changes: CPU -> device before a job that may read or write the
 * BO is kicked, device -> CPU before the job's fence is signalled.
 * Write-combined (PRISMRV_BO_UNCACHED) BOs have no CPU cache lines to
 * maintain.  Directions are BIDIRECTIONAL because any BO of a job may be
 * both read and written by the GPU (render targets are textures too).
 */
void prismrv_bo_sync_for_device(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);

	if (shmem->sgt && !shmem->map_wc)
		dma_sync_sgtable_for_device(obj->dev->dev, shmem->sgt,
					    DMA_BIDIRECTIONAL);
}

/*
 * Write into a BO's backing pages.  The caller holds the reservation (drm_exec); used by the
 * vendor kick to fill SGXMKIF_CMDTA_SHARED in the user's client-CCB BO.
 */
int prismrv_bo_write_locked(struct drm_gem_object *bo, u64 off, const void *src, size_t len)
{
	struct iosys_map map;
	int ret;

	if (off > bo->size || len > bo->size - off)
		return -EINVAL;
	dma_resv_assert_held(bo->resv);
	ret = drm_gem_shmem_vmap_locked(to_drm_gem_shmem_obj(bo), &map);
	if (ret)
		return ret;
	iosys_map_memcpy_to(&map, off, src, len);
	drm_gem_shmem_vunmap_locked(to_drm_gem_shmem_obj(bo), &map);
	return 0;
}

/*
 * DRM_PRISMRV_HWRC_CREATE: port of SGXRegisterHWRenderContextKM.  Vendor order: allocate in the kernel-data heap, copy the user
 * image, look up the PD address, shift it into DirList-register format, patch it in at the user-given offset.  Here
 * pv->pd_gpu_addr already is the value programmed into EUR_CR_BIF_DIR_LIST_BASE0, i.e. exactly that format.
 */
int prismrv_hwrc_create_ioctl(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct prismrv_device *pv = to_prismrv(dev);
	struct drm_prismrv_hwrc_create *args = data;
	struct drm_gem_object *obj;
	__le32 pd;
	void *img;
	int ret;

	if (args->size < 8 || args->size > SZ_4K || (args->size & 3) ||
	    (args->pd_offset & 3) || args->pd_offset > args->size - 4)
		return -EINVAL;
	if (!pv->pd_cpu)
		return -ENODEV;

	img = kzalloc(args->size, GFP_KERNEL);
	if (!img)
		return -ENOMEM;
	if (args->data && copy_from_user(img, u64_to_user_ptr(args->data), args->size)) {
		kfree(img);
		return -EFAULT;
	}
	pd = cpu_to_le32(pv->pd_gpu_addr);
	memcpy(img + args->pd_offset, &pd, sizeof(pd));

	obj = prismrv_bo_create_heap(pv, args->size, 0, PRISMRV_HEAP_KERNEL_DATA);
	if (IS_ERR(obj)) {
		kfree(img);
		return PTR_ERR(obj);
	}
	ret = dma_resv_lock_interruptible(obj->resv, NULL);
	if (!ret) {
		ret = prismrv_bo_write_locked(obj, 0, img, args->size);
		dma_resv_unlock(obj->resv);
	}
	kfree(img);
	if (ret) {
		drm_gem_object_put(obj);
		return ret;
	}
	args->gpu_va = to_prbo(obj)->va_node.start;
	ret = drm_gem_handle_create(file, obj, &args->handle);
	drm_gem_object_put(obj);
	return ret;
}

void prismrv_bo_sync_for_cpu(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);

	if (shmem->sgt && !shmem->map_wc)
		dma_sync_sgtable_for_cpu(obj->dev->dev, shmem->sgt,
					 DMA_BIDIRECTIONAL);
}

int prismrv_gem_wait_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file)
{
	struct drm_prismrv_gem_wait *args = data;
	struct drm_gem_object *obj;
	unsigned long timeout;
	long ret;

	if (args->flags)
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	timeout = args->timeout_ns >= (u64)jiffies_to_nsecs(MAX_JIFFY_OFFSET) ?
		  MAX_SCHEDULE_TIMEOUT : nsecs_to_jiffies(args->timeout_ns);
	/*
	 * Every job installs its fence with WRITE usage (see submit), so
	 * waiting for WRITE covers all users of the BO.
	 */
	ret = dma_resv_wait_timeout(obj->resv, DMA_RESV_USAGE_WRITE, true,
				    timeout);
	drm_gem_object_put(obj);
	if (ret < 0)
		return ret == -ERESTARTSYS ? -EINTR : ret;
	return ret ? 0 : -ETIME;
}
