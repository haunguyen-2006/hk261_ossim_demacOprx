/* User/kernel virtual-memory library for the MM64 configuration. */
#include "mm64.h"
#include "syscall.h"
#include "libmem.h"
#include "dma.h"
#include "sysbus.h"
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static pthread_mutex_t mmvm_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t kmm_lock = PTHREAD_MUTEX_INITIALIZER;

/* Frames pinned for transfers that were submitted to the DMA engine.
 * Lock order: mm64_lock -> dma_pin_lock -> memphy lock (never the reverse). */
#define DMA_MAX_PINS 256
static pthread_mutex_t dma_pin_lock = PTHREAD_MUTEX_INITIALIZER;
static struct { struct memphy_struct *ram; addr_t fpn; } dma_pins[DMA_MAX_PINS];
static int dma_pin_count = 0;

/* Wait until every submitted DMA transfer is done, then unpin its frames.
 * Pins are recorded only after their transfer was submitted (both steps under
 * dma_pin_lock), so a pin is never dropped before its transfer completes. */
void dma_quiesce(void)
{
    int i;
    pthread_mutex_lock(&dma_pin_lock);
    sysbus_dma_sync();
    for (i = 0; i < dma_pin_count; ++i)
        (void)MEMPHY_pin(dma_pins[i].ram, dma_pins[i].fpn, -1);
    dma_pin_count = 0;
    pthread_mutex_unlock(&dma_pin_lock);
}

static int valid_region_id(uint32_t id)
{
    return id < PAGING_MAX_SYMTBL_SZ;
}

static int region_is_live(const struct vm_rg_struct *rg)
{
    return rg != NULL && rg->rg_end > rg->rg_start;
}

static int region_contains(const struct vm_rg_struct *rg, addr_t offset,
                           addr_t size, addr_t *address)
{
    addr_t length;
    if (!region_is_live(rg) || offset > rg->rg_end - rg->rg_start)
        return 0;
    length = rg->rg_end - rg->rg_start;
    if (size > length - offset)
        return 0;
    if (address != NULL) {
        if (rg->rg_start > UINT64_MAX - offset)
            return 0;
        *address = rg->rg_start + offset;
    }
    return 1;
}

static struct vm_rg_struct *region_slot(struct mm_struct *mm, uint32_t id,
                                        int kernel)
{
    if (mm == NULL || !valid_region_id(id))
        return NULL;
    return kernel ? &mm->kernel_symrgtbl[id] : &mm->symrgtbl[id];
}

/* Create the five-level page-table path for a user allocation without
 * allocating a physical RAM frame. The MAP operation is handled by the
 * kernel and resolves the process by PID. */
static int map_user_region_pages(struct pcb_t *caller, addr_t address,
                                 addr_t size)
{
    struct sc_regs regs;
    addr_t page_start;
    addr_t page_offset;
    addr_t span;
    addr_t page_count;

    if (caller == NULL || caller->krnl == NULL || size == 0 ||
        address > UINT64_MAX - size)
        return -1;

    page_start = address & ~(PAGING64_PAGESZ - 1ULL);
    page_offset = address - page_start;
    if (size > UINT64_MAX - page_offset)
        return -1;
    span = page_offset + size;
    if (span > UINT64_MAX - (PAGING64_PAGESZ - 1ULL))
        return -1;

    page_count = (span + PAGING64_PAGESZ - 1ULL) / PAGING64_PAGESZ;
    if (page_count == 0 || page_count > INT32_MAX)
        return -1;

    memset(&regs, 0, sizeof(regs));
    regs.a1 = SYSMEM_MAP_OP;
    regs.a2 = (arg_t)page_start;
    regs.a3 = (arg_t)page_count;
    return _syscall(caller->krnl, caller->pid, 17, &regs);
}

static int range_insert_and_merge(struct vm_area_struct *vma,
                                  addr_t start, addr_t end)
{
    struct vm_rg_struct **cursor;
    struct vm_rg_struct *node;
    if (vma == NULL || start >= end)
        return -1;
    node = (struct vm_rg_struct *)calloc(1, sizeof(*node));
    if (node == NULL)
        return -1;
    node->rg_start = start;
    node->rg_end = end;

    cursor = &vma->vm_freerg_list;
    while (*cursor != NULL && (*cursor)->rg_start < start)
        cursor = &(*cursor)->rg_next;
    node->rg_next = *cursor;
    *cursor = node;

    /* Coalesce adjacent and overlapping free intervals. */
    cursor = &vma->vm_freerg_list;
    while (*cursor != NULL && (*cursor)->rg_next != NULL) {
        struct vm_rg_struct *current = *cursor;
        struct vm_rg_struct *next = current->rg_next;
        if (next->rg_start <= current->rg_end) {
            if (next->rg_end > current->rg_end)
                current->rg_end = next->rg_end;
            current->rg_next = next->rg_next;
            free(next);
        } else {
            cursor = &current->rg_next;
        }
    }
    return 0;
}

int enlist_vm_freerg_list(struct mm_struct *mm, struct vm_rg_struct *rg_elmt)
{
    struct vm_area_struct *vma;
    if (mm == NULL || rg_elmt == NULL || rg_elmt->rg_start >= rg_elmt->rg_end)
        return -1;
    vma = mm->mmap;
    if (vma == NULL)
        return -1;
    return range_insert_and_merge(vma, rg_elmt->rg_start, rg_elmt->rg_end);
}

struct vm_rg_struct *get_symrg_byid(struct mm_struct *mm, int rgid)
{
    if (mm == NULL || rgid < 0 || rgid >= PAGING_MAX_SYMTBL_SZ)
        return NULL;
    return &mm->symrgtbl[rgid];
}

static int take_free_region(struct mm_struct *mm, int vmaid, addr_t size,
                             struct vm_rg_struct *newrg, struct pcb_t *kernel_caller)
{
    struct vm_area_struct *vma;
    struct vm_rg_struct **cursor;
    if (mm == NULL || newrg == NULL || size == 0)
        return -1;
    vma = get_vma_by_num(mm, vmaid);
    if (vma == NULL)
        return -1;
    cursor = &vma->vm_freerg_list;
    while (*cursor != NULL) {
        struct vm_rg_struct *free_rg = *cursor;
        addr_t available = free_rg->rg_end - free_rg->rg_start;
        if (available >= size &&
            (kernel_caller == NULL ||
             mm64_map_kernel_contiguous(kernel_caller, free_rg->rg_start, size) == 0)) {
            newrg->rg_start = free_rg->rg_start;
            newrg->rg_end = free_rg->rg_start + size;
            newrg->vmaid = vmaid;
            newrg->rg_next = NULL;
            free_rg->rg_start += size;
            if (free_rg->rg_start == free_rg->rg_end) {
                *cursor = free_rg->rg_next;
                free(free_rg);
            }
            return 0;
        }
        cursor = &free_rg->rg_next;
    }
    return -1;
}

int get_free_vmrg_area(struct pcb_t *caller, int vmaid, addr_t size,
                       struct vm_rg_struct *newrg)
{
    if (caller == NULL || caller->mm == NULL)
        return -1;
    return take_free_region(caller->mm, vmaid, size, newrg, NULL);
}

static int page_is_covered_by_live_region(struct mm_struct *mm, addr_t page_start,
                                          int kernel)
{
    struct vm_rg_struct *table;
    int i;
    if (mm == NULL)
        return 0;
    table = kernel ? mm->kernel_symrgtbl : mm->symrgtbl;
    for (i = 0; i < PAGING_MAX_SYMTBL_SZ; ++i) {
        if (region_is_live(&table[i]) &&
            OVERLAP(page_start, page_start + PAGING64_PAGESZ,
                    table[i].rg_start, table[i].rg_end))
            return 1;
    }
    return 0;
}

static void release_unreferenced_user_pages(struct pcb_t *caller,
                                            addr_t start, addr_t end)
{
    addr_t first, last, pgn;
    if (caller == NULL || caller->mm == NULL || caller->krnl == NULL || start >= end)
        return;
    first = start & ~(PAGING64_PAGESZ - 1ULL);
    last = (end - 1) & ~(PAGING64_PAGESZ - 1ULL);
    for (pgn = PAGING_PGN(first); pgn <= PAGING_PGN(last); ++pgn) {
        addr_t page_start = pgn << PAGING_PAGE_SHIFT;
        if (!page_is_covered_by_live_region(caller->mm, page_start, 0))
            (void)mm64_unmap_page(caller->mm, caller->krnl, pgn);
        if (pgn == UINT64_MAX)
            break;
    }
}

static int allocate_from_mm(struct pcb_t *caller, struct mm_struct *mm,
                            int vmaid, uint32_t rgid, addr_t size,
                            int kernel, addr_t *address)
{
    struct vm_area_struct *vma;
    struct vm_rg_struct allocation;
    addr_t aligned_size;
    addr_t old_break;
    int rc;

    if (caller == NULL || mm == NULL || address == NULL || !valid_region_id(rgid) || size == 0)
        return -1;
    if (size > UINT64_MAX - (PAGING64_PAGESZ - 1ULL))
        return -1;
    vma = get_vma_by_num(mm, vmaid);
    if (vma == NULL)
        return -1;

    pthread_mutex_lock(kernel ? &kmm_lock : &mmvm_lock);
    {
        struct vm_rg_struct *slot = region_slot(caller->mm, rgid, kernel);
        if (slot == NULL || region_is_live(slot)) {
            pthread_mutex_unlock(kernel ? &kmm_lock : &mmvm_lock);
            return -1;
        }
    }

    if (take_free_region(mm, vmaid, size, &allocation, kernel ? caller : NULL) == 0) {
        struct vm_rg_struct *slot = region_slot(caller->mm, rgid, kernel);
        slot->rg_start = allocation.rg_start;
        slot->rg_end = allocation.rg_end;
        slot->vmaid = vmaid;
        slot->rg_next = NULL;

        /* ALLOC reserves virtual pages and creates their page-table paths.
           Physical frames remain lazy and are obtained on first access. */
        if (!kernel && map_user_region_pages(caller, allocation.rg_start, size) != 0) {
            memset(slot, 0, sizeof(*slot));
            (void)range_insert_and_merge(vma, allocation.rg_start,
                                         allocation.rg_end);
            pthread_mutex_unlock(&mmvm_lock);
            return -1;
        }

        *address = allocation.rg_start;
        pthread_mutex_unlock(kernel ? &kmm_lock : &mmvm_lock);
        return 0;
    }

    aligned_size = PAGING64_PAGE_ALIGNSZ(size);
    old_break = vma->sbrk;
    if (kernel) {
        rc = mm_extend_vma(mm, vmaid, aligned_size);
        if (rc == 0 && mm64_map_kernel_contiguous(caller, old_break, size) != 0) {
            vma->sbrk = vma->vm_end = old_break;
            rc = -1;
        }
    } else {
        struct sc_regs regs;
        memset(&regs, 0, sizeof(regs));
        regs.a1 = SYSMEM_INC_OP;
        regs.a2 = (arg_t)vmaid;
        regs.a3 = (arg_t)aligned_size;
        /* User-space requests cross the kernel boundary by PID, not PCB. */
        rc = _syscall(caller->krnl, caller->pid, 17, &regs);
    }
    if (rc != 0 || vma->sbrk < old_break || vma->sbrk - old_break < aligned_size) {
        pthread_mutex_unlock(kernel ? &kmm_lock : &mmvm_lock);
        return -1;
    }

    {
        struct vm_rg_struct *slot = region_slot(caller->mm, rgid, kernel);
        if (slot == NULL) {
            pthread_mutex_unlock(kernel ? &kmm_lock : &mmvm_lock);
            return -1;
        }
        slot->rg_start = old_break;
        slot->rg_end = old_break + size;
        slot->vmaid = vmaid;
        slot->rg_next = NULL;
    }

    /* Map the page-table structure now, but do not assign RAM frames yet. */
    if (!kernel && map_user_region_pages(caller, old_break, size) != 0) {
        struct vm_rg_struct *slot = region_slot(caller->mm, rgid, kernel);
        if (slot != NULL)
            memset(slot, 0, sizeof(*slot));
        /* Return the complete page-aligned extension to the free list. */
        (void)range_insert_and_merge(vma, old_break, old_break + aligned_size);
        pthread_mutex_unlock(&mmvm_lock);
        return -1;
    }

    /* The page-aligned tail of the extension is still free: keep it usable
       instead of wasting it as internal fragmentation. */
    if (aligned_size > size)
        (void)range_insert_and_merge(vma, old_break + size, old_break + aligned_size);

    *address = old_break;
    pthread_mutex_unlock(kernel ? &kmm_lock : &mmvm_lock);
    return 0;
}

int __alloc(struct pcb_t *caller, int vmaid, int rgid, addr_t size,
            addr_t *alloc_addr)
{
    if (rgid < 0 || rgid >= PAGING_MAX_SYMTBL_SZ)
        return -1;
    return allocate_from_mm(caller, caller ? caller->mm : NULL, vmaid,
                            (uint32_t)rgid, size, 0, alloc_addr);
}

/* Kernel pages are shared by all processes, so a page is unmapped only when
 * the whole page lies inside one free interval of the kernel VMA. */
static void release_free_kernel_pages(struct pcb_t *caller, addr_t start, addr_t end)
{
    struct mm_struct *kmm = caller->krnl->mm;
    struct vm_area_struct *vma;
    addr_t ps;
    if (kmm == NULL || start >= end)
        return;
    pthread_mutex_lock(&kmm_lock);
    vma = get_vma_by_num(kmm, 0);
    for (ps = start & ~(PAGING64_PAGESZ - 1ULL); vma != NULL && ps < end;
         ps += PAGING64_PAGESZ) {
        struct vm_rg_struct *rg;
        for (rg = vma->vm_freerg_list; rg != NULL; rg = rg->rg_next) {
            if (rg->rg_start <= ps && rg->rg_end >= ps + PAGING64_PAGESZ) {
                (void)mm64_unmap_page(kmm, caller->krnl, PAGING_PGN(ps));
                break;
            }
        }
    }
    pthread_mutex_unlock(&kmm_lock);
}

static int free_region(struct pcb_t *caller, int rgid, int kernel)
{
    struct mm_struct *mm;
    struct vm_rg_struct *slot;
    struct vm_area_struct *vma;
    addr_t start, end;
    pthread_mutex_t *lock;
    if (caller == NULL || caller->mm == NULL || caller->krnl == NULL ||
        !valid_region_id((uint32_t)rgid))
        return -1;
    mm = kernel ? caller->krnl->mm : caller->mm;
    if (mm == NULL)
        return -1;
    lock = kernel ? &kmm_lock : &mmvm_lock;
    pthread_mutex_lock(lock);
    slot = region_slot(caller->mm, (uint32_t)rgid, kernel);
    if (!region_is_live(slot)) {
        pthread_mutex_unlock(lock);
        return -1;
    }
    start = slot->rg_start;
    end = slot->rg_end;
    vma = get_vma_by_num(mm, slot->vmaid);
    if (vma == NULL || range_insert_and_merge(vma, start, end) != 0) {
        pthread_mutex_unlock(lock);
        return -1;
    }
    memset(slot, 0, sizeof(*slot));
    pthread_mutex_unlock(lock);

    /* User mappings are private to this address space. Kernel mappings are
       shared across processes, so leave their physical pages mapped until the
       shared kernel address-space owner is shut down. */
    if (!kernel)
        release_unreferenced_user_pages(caller, start, end);
    else
        release_free_kernel_pages(caller, start, end);
    return 0;
}

int libkmem_release_all(struct pcb_t *caller)
{
    int i, rc = 0;
    if (caller == NULL || caller->mm == NULL)
        return -1;
    for (i = 0; i < PAGING_MAX_SYMTBL_SZ; ++i)
        if (region_is_live(&caller->mm->kernel_symrgtbl[i]) &&
            free_region(caller, i, 1) != 0)
            rc = -1;
    return rc;
}

int __free(struct pcb_t *caller, int vmaid, int rgid)
{
    (void)vmaid;
    return free_region(caller, rgid, 0);
}

int liballoc(struct pcb_t *proc, addr_t size, uint32_t reg_index)
{
    addr_t address;
    int rc = __alloc(proc, 0, (int)reg_index, size, &address);
    if (rc != 0)
        return rc;
    if (reg_index < sizeof(proc->regs) / sizeof(proc->regs[0]))
        proc->regs[reg_index] = address;
#ifdef IODUMP
#ifdef PAGETBL_DUMP
    (void)print_pgtbl(proc, 0, (addr_t)-1);
#endif
#endif
    return 0;
}

int libfree(struct pcb_t *proc, uint32_t reg_index)
{
    int rc;
    if (!valid_region_id(reg_index))
        return -1;
    dma_quiesce(); /* do not unmap pages while DMA may still use them */
    if (region_is_live(region_slot(proc ? proc->mm : NULL, reg_index, 0)))
        rc = __free(proc, 0, (int)reg_index);
    else
        rc = free_region(proc, (int)reg_index, 1);
#ifdef IODUMP
#ifdef PAGETBL_DUMP
    if (rc == 0 && proc != NULL)
        (void)print_pgtbl(proc, 0, (addr_t)-1);
#endif
#endif
    return rc;
}

int pg_getpage(struct mm_struct *mm, int pgn, int *fpn, struct pcb_t *caller)
{
    addr_t frame;
    if (mm == NULL || caller == NULL || fpn == NULL || pgn < 0)
        return -1;
    if (mm64_get_page_frame_for_mm(caller, mm, (addr_t)pgn, &frame, 0) != 0)
        return -1;
    if (frame > INT32_MAX)
        return -1;
    *fpn = (int)frame;
    return 0;
}

int pg_getval(struct mm_struct *mm, addr_t address, BYTE *data,
              struct pcb_t *caller)
{
    if (mm == NULL || caller == NULL || data == NULL || caller->krnl == NULL ||
        address == UINT64_MAX)
        return -1;
    return mm64_access_byte(caller, mm,
                            (address >> PAGING_PAGE_SHIFT) & (PAGING_MAX_PGN - 1ULL),
                            address & (PAGING64_PAGESZ - 1ULL), 0, data);
}

int pg_setval(struct mm_struct *mm, addr_t address, BYTE value,
              struct pcb_t *caller)
{
    if (mm == NULL || caller == NULL || caller->krnl == NULL ||
        address == UINT64_MAX)
        return -1;
    return mm64_access_byte(caller, mm,
                            (address >> PAGING_PAGE_SHIFT) & (PAGING_MAX_PGN - 1ULL),
                            address & (PAGING64_PAGESZ - 1ULL), 1, &value);
}

int __read(struct pcb_t *caller, int vmaid, int rgid, addr_t offset, BYTE *data)
{
    struct vm_rg_struct *region;
    addr_t address;
    (void)vmaid;
    if (caller == NULL || caller->mm == NULL || data == NULL ||
        rgid < 0 || rgid >= PAGING_MAX_SYMTBL_SZ)
        return -1;
    region = get_symrg_byid(caller->mm, rgid);
    if (!region_contains(region, offset, 1, &address))
        return -1;
    return pg_getval(caller->mm, address, data, caller);
}

int libread(struct pcb_t *proc, uint32_t source, addr_t offset,
            uint32_t *destination)
{
    BYTE data = 0;
    int rc;
    if (destination == NULL || source >= PAGING_MAX_SYMTBL_SZ)
        return -1;
    dma_quiesce();
    rc = __read(proc, 0, (int)source, offset, &data);
    if (rc == 0)
        *destination = (uint32_t)(unsigned char)data;
    return rc;
}

int __write(struct pcb_t *caller, int vmaid, int rgid, addr_t offset,
            BYTE value)
{
    struct vm_rg_struct *region;
    addr_t address;
    (void)vmaid;
    if (caller == NULL || caller->mm == NULL || rgid < 0 ||
        rgid >= PAGING_MAX_SYMTBL_SZ)
        return -1;
    region = get_symrg_byid(caller->mm, rgid);
    if (!region_contains(region, offset, 1, &address))
        return -1;
    return pg_setval(caller->mm, address, value, caller);
}

int libwrite(struct pcb_t *proc, BYTE data, uint32_t destination,
             addr_t offset)
{
    if (destination >= PAGING_MAX_SYMTBL_SZ)
        return -1;
    dma_quiesce();
    return __write(proc, 0, (int)destination, offset, data);
}

addr_t __kmalloc(struct pcb_t *caller, int vmaid, int rgid, addr_t size,
                 addr_t *alloc_addr)
{
    if (caller == NULL || caller->krnl == NULL || caller->krnl->mm == NULL ||
        rgid < 0 || rgid >= PAGING_MAX_SYMTBL_SZ)
        return (addr_t)-1;
    if (allocate_from_mm(caller, caller->krnl->mm, vmaid, (uint32_t)rgid,
                         size, 1, alloc_addr) != 0)
        return (addr_t)-1;
    return 0;
}

int libkmem_malloc(struct pcb_t *caller, addr_t size, uint32_t reg_index)
{
    addr_t address;
    addr_t i;
    if (!valid_region_id(reg_index) ||
        __kmalloc(caller, 0, (int)reg_index, size, &address) != 0)
        return -1;

    /* Return zero-filled kernel memory, including reused virtual ranges. */
    for (i = 0; i < size; ++i) {
        if (pg_setval(caller->krnl->mm, address + i, 0, caller) != 0) {
            (void)free_region(caller, (int)reg_index, 1);
            return -1;
        }
    }
    if (reg_index < sizeof(caller->regs) / sizeof(caller->regs[0]))
        caller->regs[reg_index] = address;
    return 0;
}

static int user_region_address(struct pcb_t *caller, uint32_t id,
                               addr_t offset, addr_t size, addr_t *address)
{
    return caller != NULL && caller->mm != NULL &&
           region_contains(region_slot(caller->mm, id, 0), offset, size, address);
}

static int kernel_region_address(struct pcb_t *caller, uint32_t id,
                                 addr_t offset, addr_t size, addr_t *address)
{
    return caller != NULL && caller->mm != NULL && caller->krnl != NULL &&
           caller->krnl->mm != NULL &&
           region_contains(region_slot(caller->mm, id, 1), offset, size, address);
}

int __read_kernel_mem(struct pcb_t *caller, int vmaid, int rgid,
                      addr_t offset, BYTE *data)
{
    addr_t address;
    (void)vmaid;
    if (data == NULL || rgid < 0 ||
        !kernel_region_address(caller, (uint32_t)rgid, offset, 1, &address))
        return -1;
    return pg_getval(caller->krnl->mm, address, data, caller);
}

int __write_kernel_mem(struct pcb_t *caller, int vmaid, int rgid,
                       addr_t offset, BYTE value)
{
    addr_t address;
    (void)vmaid;
    if (rgid < 0 ||
        !kernel_region_address(caller, (uint32_t)rgid, offset, 1, &address))
        return -1;
    return pg_setval(caller->krnl->mm, address, value, caller);
}

int __read_user_mem(struct pcb_t *caller, int vmaid, int rgid,
                    addr_t offset, BYTE *data)
{
    addr_t address;
    (void)vmaid;
    if (data == NULL || rgid < 0 ||
        !user_region_address(caller, (uint32_t)rgid, offset, 1, &address))
        return -1;
    return pg_getval(caller->mm, address, data, caller);
}

int __write_user_mem(struct pcb_t *caller, int vmaid, int rgid,
                     addr_t offset, BYTE value)
{
    addr_t address;
    (void)vmaid;
    if (rgid < 0 ||
        !user_region_address(caller, (uint32_t)rgid, offset, 1, &address))
        return -1;
    return pg_setval(caller->mm, address, value, caller);
}

int libkmem_copy_from_user(struct pcb_t *caller, uint32_t source,
                           uint32_t destination, uint32_t offset, uint32_t size)
{
    addr_t src_addr, dst_addr;
    uint32_t i;
    if (!user_region_address(caller, source, offset, size, &src_addr) ||
        !kernel_region_address(caller, destination, offset, size, &dst_addr))
        return -1;
    dma_quiesce(); /* a pending DMA may still be writing these buffers */
    for (i = 0; i < size; ++i) {
        BYTE value;
        if (pg_getval(caller->mm, src_addr + i, &value, caller) != 0 ||
            pg_setval(caller->krnl->mm, dst_addr + i, value, caller) != 0)
            return -1;
    }
    return 0;
}

int libkmem_copy_to_user(struct pcb_t *caller, uint32_t source,
                         uint32_t destination, uint32_t offset, uint32_t size)
{
    addr_t src_addr, dst_addr;
    uint32_t i;
    if (!kernel_region_address(caller, source, offset, size, &src_addr) ||
        !user_region_address(caller, destination, offset, size, &dst_addr))
        return -1;
    dma_quiesce(); /* a pending DMA may still be writing these buffers */
    for (i = 0; i < size; ++i) {
        BYTE value;
        if (pg_getval(caller->krnl->mm, src_addr + i, &value, caller) != 0 ||
            pg_setval(caller->mm, dst_addr + i, value, caller) != 0)
            return -1;
    }
    return 0;
}

int libmem_dma_memcpy(struct pcb_t *caller, uint32_t src, uint32_t dst,
                      uint32_t offset, uint32_t size)
{
    addr_t src_addr, dst_addr;
    uint32_t copied = 0;
    if (!user_region_address(caller, src, offset, size, &src_addr) ||
        !kernel_region_address(caller, dst, offset, size, &dst_addr))
        return -1;
    while (copied < size) {
        addr_t src_phys, dst_phys, src_fpn, dst_fpn;
        addr_t src_left, dst_left;
        uint32_t chunk;
        int rc;
        /* Translate and pin atomically: the frames stay resident until the
           transfer completes (released by dma_quiesce). */
        if (mm64_translate_pin(caller, 0, src_addr + copied, &src_phys, &src_fpn) != 0)
            return -1;
        if (mm64_translate_pin(caller, 1, dst_addr + copied, &dst_phys, &dst_fpn) != 0) {
            (void)MEMPHY_pin(caller->krnl->mram, src_fpn, -1);
            return -1;
        }
        src_left = PAGING64_PAGESZ - (src_phys & (PAGING64_PAGESZ - 1ULL));
        dst_left = PAGING64_PAGESZ - (dst_phys & (PAGING64_PAGESZ - 1ULL));
        chunk = size - copied;
        if (chunk > src_left)
            chunk = (uint32_t)src_left;
        if (chunk > dst_left)
            chunk = (uint32_t)dst_left;

        pthread_mutex_lock(&dma_pin_lock);
        rc = do_dma(caller, (uint64_t)src_phys, (uint64_t)dst_phys, chunk);
        if (rc == 0 && dma_pin_count + 2 <= DMA_MAX_PINS) {
            dma_pins[dma_pin_count].ram = caller->krnl->mram;
            dma_pins[dma_pin_count++].fpn = src_fpn;
            dma_pins[dma_pin_count].ram = caller->krnl->mram;
            dma_pins[dma_pin_count++].fpn = dst_fpn;
        } else {
            if (rc == 0)
                sysbus_dma_sync(); /* pin table full: finish before unpinning */
            (void)MEMPHY_pin(caller->krnl->mram, src_fpn, -1);
            (void)MEMPHY_pin(caller->krnl->mram, dst_fpn, -1);
        }
        pthread_mutex_unlock(&dma_pin_lock);
        if (rc != 0)
            return -1;
        copied += chunk;
    }
    return 0;
}
