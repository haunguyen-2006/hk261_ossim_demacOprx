/* Five-level, sparse 64-bit paging implementation. */
#include "mm64.h"
#include "libmem.h"
#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(MM64)

static pthread_mutex_t mm64_lock = PTHREAD_MUTEX_INITIALIZER;

static int mm64_is_canonical(addr_t address)
{
    addr_t sign = (address >> 56) & 1ULL;
    addr_t upper = address >> 57;
    return sign ? upper == 0x7fULL : upper == 0;
}

static int mm64_page_number_valid(addr_t pgn)
{
    return pgn < PAGING_MAX_PGN;
}

static addr_t *mm64_alloc_table(struct mm_struct *mm)
{
    addr_t *table = (addr_t *)calloc(PAGING64_PT_ENTRIES, sizeof(addr_t));
    if (table != NULL && mm != NULL)
        mm->page_table_bytes += PAGING64_PAGESZ;
    return table;
}

/* Called only while mm64_lock is held. */
static addr_t *mm64_get_pte_ptr_locked(struct mm_struct *mm, addr_t pgn, int create)
{
    addr_t index[5];
    addr_t *table;
    int level;

    if (mm == NULL || mm->pgd == NULL || !mm64_page_number_valid(pgn))
        return NULL;

    index[0] = (pgn >> 36) & PAGING64_INDEX_MASK; /* PGD */
    index[1] = (pgn >> 27) & PAGING64_INDEX_MASK; /* P4D */
    index[2] = (pgn >> 18) & PAGING64_INDEX_MASK; /* PUD */
    index[3] = (pgn >> 9) & PAGING64_INDEX_MASK;  /* PMD */
    index[4] = pgn & PAGING64_INDEX_MASK;         /* PT */

    table = mm->pgd;
    for (level = 0; level < 4; ++level) {
        addr_t entry;
        mm->page_table_accesses++;
        entry = table[index[level]];
        if (entry == 0) {
            addr_t *child;
            if (!create)
                return NULL;
            child = mm64_alloc_table(mm);
            if (child == NULL)
                return NULL;
            table[index[level]] = (addr_t)(uintptr_t)child;
            entry = table[index[level]];
        }
        table = (addr_t *)(uintptr_t)entry;
    }

    mm->page_table_accesses++;
    return &table[index[4]];
}

static int mm64_copy_page(struct memphy_struct *source, addr_t source_fpn,
                          struct memphy_struct *destination, addr_t destination_fpn)
{
    struct memphy_struct *first;
    struct memphy_struct *second;
    addr_t source_offset, destination_offset;

    if (source == NULL || destination == NULL || source->storage == NULL ||
        destination->storage == NULL)
        return -1;
    if (source_fpn >= source->maxsz / PAGING64_PAGESZ ||
        destination_fpn >= destination->maxsz / PAGING64_PAGESZ)
        return -1;

    source_offset = source_fpn * PAGING64_PAGESZ;
    destination_offset = destination_fpn * PAGING64_PAGESZ;

    if (source == destination) {
        MEMPHY_lock(source);
        memmove(source->storage + destination_offset,
                source->storage + source_offset, (size_t)PAGING64_PAGESZ);
        MEMPHY_unlock(source);
        return 0;
    }

    first = (uintptr_t)source < (uintptr_t)destination ? source : destination;
    second = (uintptr_t)source < (uintptr_t)destination ? destination : source;
    MEMPHY_lock(first);
    MEMPHY_lock(second);
    memcpy(destination->storage + destination_offset,
           source->storage + source_offset, (size_t)PAGING64_PAGESZ);
    MEMPHY_unlock(second);
    MEMPHY_unlock(first);
    return 0;
}

static struct memphy_struct *mm64_swap_device(struct krnl_t *krnl, int index)
{
    if (krnl == NULL || krnl->active_mswp == NULL ||
        index < 0 || index >= PAGING_MAX_MMSWP)
        return NULL;
    /* os.c declares struct memphy_struct mswp[4] and passes &mswp[0]
       as active_mswp. krnl->mswp is a legacy pointer-to-pointer cast and
       must not be indexed as an actual pointer array. */
    return krnl->active_mswp + index;
}

static int mm64_find_swap_frame(struct krnl_t *krnl, int *swap_type, addr_t *swap_fpn)
{
    int i;
    if (krnl == NULL || swap_type == NULL || swap_fpn == NULL)
        return -1;

    for (i = 0; i < PAGING_MAX_MMSWP; ++i) {
        struct memphy_struct *swap = mm64_swap_device(krnl, i);
        if (swap != NULL && MEMPHY_get_freefp(swap, swap_fpn) == 0) {
            *swap_type = i;
            return 0;
        }
    }
    return -1;
}

/* Evict the oldest RAM frame to SWAP. The physical frame is returned to the
 * caller for immediate reuse; the victim's PTE is changed to SWAPPED. */
static int mm64_evict_one_locked(struct krnl_t *krnl, addr_t *reusable_fpn)
{
    struct memphy_struct *ram;
    addr_t victim_fpn, victim_pgn, swap_fpn;
    struct mm_struct *victim_mm;
    int swap_type;

    if (krnl == NULL || krnl->mram == NULL || reusable_fpn == NULL)
        return -1;
    ram = krnl->mram;

    while (MEMPHY_take_oldest_usedfp(ram, &victim_fpn, &victim_mm, &victim_pgn) == 0) {
        addr_t *victim_pte;
        addr_t victim_value;
        struct memphy_struct *swap_device;

        if (victim_mm == NULL) {
            *reusable_fpn = victim_fpn;
            return 0;
        }
        victim_pte = mm64_get_pte_ptr_locked(victim_mm, victim_pgn, 0);
        if (victim_pte == NULL || !PAGING_PAGE_PRESENT(*victim_pte) ||
            PAGING_FPN(*victim_pte) != victim_fpn) {
            *reusable_fpn = victim_fpn;
            return 0;
        }

        if (mm64_find_swap_frame(krnl, &swap_type, &swap_fpn) != 0) {
            /* Restore the FIFO node if no swap slot is available. */
            (void)MEMPHY_mark_usedfp(ram, victim_fpn, victim_mm, victim_pgn);
            return -1;
        }
        swap_device = mm64_swap_device(krnl, swap_type);
        if (swap_device == NULL ||
            mm64_copy_page(ram, victim_fpn, swap_device, swap_fpn) != 0) {
            if (swap_device != NULL)
                (void)MEMPHY_put_freefp(swap_device, swap_fpn);
            (void)MEMPHY_mark_usedfp(ram, victim_fpn, victim_mm, victim_pgn);
            return -1;
        }

        victim_value = *victim_pte;
        (void)victim_value;
        *victim_pte = PAGING_PTE_SWAPPED_MASK |
            (((addr_t)swap_type) & PAGING_PTE_SWPTYP_MASK) |
            ((swap_fpn << PAGING_SWPFPN_OFFSET) & PAGING_PTE_SWPOFF_MASK);
        if (victim_mm != NULL)
            victim_mm->swap_outs++;
        if (MEMPHY_mark_usedfp(swap_device, swap_fpn, victim_mm, victim_pgn) != 0) {
            *victim_pte = victim_value;
            (void)MEMPHY_put_freefp(swap_device, swap_fpn);
            (void)MEMPHY_mark_usedfp(ram, victim_fpn, victim_mm, victim_pgn);
            return -1;
        }
        *reusable_fpn = victim_fpn;
        return 0;
    }

    return -1;
}

static int mm64_get_ram_frame_locked(struct pcb_t *caller, struct mm_struct *mm,
                                     addr_t pgn, addr_t *fpn)
{
    struct krnl_t *krnl;
    if (caller == NULL || caller->krnl == NULL || fpn == NULL)
        return -1;
    krnl = caller->krnl;
    (void)mm;
    (void)pgn;
    if (krnl->mram == NULL)
        return -1;

    if (MEMPHY_get_freefp(krnl->mram, fpn) == 0)
        return 0;
    if (mm64_evict_one_locked(krnl, fpn) == 0)
        return 0;
    /* Everything left may be pinned by in-flight DMA: finish those transfers,
       drop their pins and try once more. */
    dma_quiesce();
    return mm64_evict_one_locked(krnl, fpn);
}

int init_pte(addr_t *pte, int pre, addr_t fpn, int drt,
             int swp, int swptyp, addr_t swpoff)
{
    addr_t value = 0;
    if (pte == NULL)
        return -1;
    if (!pre) {
        *pte = 0;
        return 0;
    }

    if (swp) {
        if (swptyp < 0 || swptyp >= PAGING_MAX_MMSWP || swpoff > 0x1fffffULL)
            return -1;
        value = PAGING_PTE_SWAPPED_MASK |
            (((addr_t)swptyp) & PAGING_PTE_SWPTYP_MASK) |
            ((swpoff << PAGING_SWPFPN_OFFSET) & PAGING_PTE_SWPOFF_MASK);
    } else {
        if (fpn > 0x1ffffffffULL)
            return -1;
        value = PAGING_PTE_PRESENT_MASK;
        value |= fpn & PAGING_PTE_FPN_MASK;
        value |= ((fpn >> 13) << PAGING_PTE_FPN_EXT_SHIFT) & PAGING_PTE_FPN_EXT_MASK;
        if (drt)
            value |= PAGING_PTE_DIRTY_MASK;
    }
    *pte = value;
    return 0;
}

int get_pd_from_address(addr_t addr, addr_t *pgd, addr_t *p4d,
                        addr_t *pud, addr_t *pmd, addr_t *pt)
{
    if (!pgd || !p4d || !pud || !pmd || !pt || !mm64_is_canonical(addr))
        return -1;
    *pgd = PAGING64_ADDR_PGD(addr);
    *p4d = PAGING64_ADDR_P4D(addr);
    *pud = PAGING64_ADDR_PUD(addr);
    *pmd = PAGING64_ADDR_PMD(addr);
    *pt = PAGING64_ADDR_PT(addr);
    return 0;
}

int get_pd_from_pagenum(addr_t pgn, addr_t *pgd, addr_t *p4d,
                        addr_t *pud, addr_t *pmd, addr_t *pt)
{
    if (!mm64_page_number_valid(pgn))
        return -1;
    {
        addr_t address = pgn << PAGING_PAGE_SHIFT;
        if ((pgn & (1ULL << 44)) != 0)
            address |= 0xfe00000000000000ULL; /* canonical sign extension */
        return get_pd_from_address(address, pgd, p4d, pud, pmd, pt);
    }
}

addr_t pte_get_entry(struct mm_struct *mm, addr_t pgn, struct pcb_t *caller)
{
    addr_t *pte;
    addr_t value = 0;
    (void)caller;
    pthread_mutex_lock(&mm64_lock);
    pte = mm64_get_pte_ptr_locked(mm, pgn, 0);
    if (pte != NULL)
        value = *pte;
    pthread_mutex_unlock(&mm64_lock);
    return value;
}

int pte_set_entry(struct mm_struct *mm, addr_t pgn, uint64_t pte_val, struct pcb_t *caller)
{
    addr_t *pte;
    (void)caller;
    pthread_mutex_lock(&mm64_lock);
    pte = mm64_get_pte_ptr_locked(mm, pgn, pte_val != 0);
    if (pte == NULL) {
        pthread_mutex_unlock(&mm64_lock);
        return pte_val == 0 ? 0 : -1;
    }
    *pte = (addr_t)pte_val;
    pthread_mutex_unlock(&mm64_lock);
    return 0;
}

int pte_set_fpn(struct mm_struct *mm, addr_t pgn, addr_t fpn, struct pcb_t *caller)
{
    addr_t pte = 0;
    (void)caller;
    if (init_pte(&pte, 1, fpn, 0, 0, 0, 0) != 0)
        return -1;
    return pte_set_entry(mm, pgn, pte, caller);
}

int pte_set_swap_mm(struct mm_struct *mm, addr_t pgn, int swptyp, addr_t swpoff)
{
    addr_t pte = 0;
    if (init_pte(&pte, 1, 0, 0, 1, swptyp, swpoff) != 0)
        return -1;
    return pte_set_entry(mm, pgn, pte, NULL);
}

int pte_set_swap(struct pcb_t *caller, addr_t pgn, int swptyp, addr_t swpoff)
{
    if (caller == NULL || caller->mm == NULL)
        return -1;
    return pte_set_swap_mm(caller->mm, pgn, swptyp, swpoff);
}

/* Resolve (and if needed fault in) a page. Caller must hold mm64_lock.
 * When pin != 0 the RAM frame's pin count is raised before returning. */
static int mm64_get_frame_locked(struct pcb_t *caller, struct mm_struct *mm,
                                 addr_t pgn, addr_t *fpn, int write_access, int pin)
{
    struct krnl_t *krnl = caller->krnl;
    addr_t *pte_ptr;
    addr_t pte_value;
    addr_t allocated_fpn;
    int was_swapped;
    int swap_type = 0;
    addr_t swap_fpn = 0;
    struct memphy_struct *swap_device = NULL;

    pte_ptr = mm64_get_pte_ptr_locked(mm, pgn, 1);
    if (pte_ptr == NULL)
        return -1;
    pte_value = *pte_ptr;

    if (PAGING_PAGE_PRESENT(pte_value)) {
        *fpn = PAGING_FPN(pte_value);
        if (*fpn >= krnl->mram->maxsz / PAGING64_PAGESZ)
            return -1;
        if (write_access)
            *pte_ptr |= PAGING_PTE_DIRTY_MASK;
        if (pin)
            (void)MEMPHY_pin(krnl->mram, *fpn, 1);
        return 0;
    }

    was_swapped = PAGING_PAGE_SWAPPED(pte_value);
    if (was_swapped) {
        swap_type = (int)PAGING_PTE_SWPTYP(pte_value);
        swap_fpn = PAGING_PTE_SWP(pte_value);
        if (swap_type < 0 || swap_type >= PAGING_MAX_MMSWP)
            return -1;
        swap_device = mm64_swap_device(krnl, swap_type);
        if (swap_device == NULL ||
            swap_fpn >= swap_device->maxsz / PAGING64_PAGESZ)
            return -1;
    }

    mm->page_faults++;
    if (mm64_get_ram_frame_locked(caller, mm, pgn, &allocated_fpn) != 0)
        return -1;
    /* The eviction above may have rewritten PTEs but never this table path. */

    if (was_swapped) {
        if (mm64_copy_page(swap_device, swap_fpn, krnl->mram, allocated_fpn) != 0) {
            (void)MEMPHY_put_freefp(krnl->mram, allocated_fpn);
            return -1;
        }
    } else {
        addr_t byte_offset = allocated_fpn * PAGING64_PAGESZ;
        MEMPHY_lock(krnl->mram);
        memset(krnl->mram->storage + byte_offset, 0, (size_t)PAGING64_PAGESZ);
        MEMPHY_unlock(krnl->mram);
    }

    if (init_pte(pte_ptr, 1, allocated_fpn, write_access, 0, 0, 0) != 0 ||
        MEMPHY_mark_usedfp(krnl->mram, allocated_fpn, mm, pgn) != 0) {
        /* Roll back: keep the page's previous (possibly swapped) mapping and
           its swap slot, so no data is lost. */
        *pte_ptr = pte_value;
        (void)MEMPHY_put_freefp(krnl->mram, allocated_fpn);
        return -1;
    }
    /* Only now is the swap slot no longer needed. */
    if (was_swapped) {
        (void)MEMPHY_put_freefp(swap_device, swap_fpn);
        mm->swap_ins++;
    }
    if (pin)
        (void)MEMPHY_pin(krnl->mram, allocated_fpn, 1);
    *fpn = allocated_fpn;
    return 0;
}

static int mm64_check_args(struct pcb_t *caller, struct mm_struct *mm,
                           addr_t pgn, addr_t *fpn)
{
    return !(caller == NULL || caller->krnl == NULL || mm == NULL || fpn == NULL ||
             !mm64_page_number_valid(pgn) ||
             (mm != caller->mm && mm != caller->krnl->mm) ||
             caller->krnl->mram == NULL);
}

int mm64_get_page_frame_for_mm(struct pcb_t *caller, struct mm_struct *mm,
                               addr_t pgn, addr_t *fpn, int write_access)
{
    int rc;
    if (!mm64_check_args(caller, mm, pgn, fpn))
        return -1;
    pthread_mutex_lock(&mm64_lock);
    rc = mm64_get_frame_locked(caller, mm, pgn, fpn, write_access, 0);
    pthread_mutex_unlock(&mm64_lock);
    return rc;
}

int mm64_access_byte(struct pcb_t *caller, struct mm_struct *mm, addr_t pgn,
                     addr_t offset, int write, BYTE *data)
{
    addr_t fpn;
    int rc;
    if (data == NULL || offset >= PAGING64_PAGESZ ||
        !mm64_check_args(caller, mm, pgn, &fpn))
        return -1;
    pthread_mutex_lock(&mm64_lock);
    rc = mm64_get_frame_locked(caller, mm, pgn, &fpn, write, 0);
    if (rc == 0) {
        addr_t physical = fpn * PAGING64_PAGESZ + offset;
        /* Still under mm64_lock: the frame cannot be evicted or reassigned. */
        rc = write ? MEMPHY_write(caller->krnl->mram, physical, *data)
                   : MEMPHY_read(caller->krnl->mram, physical, data);
    }
    pthread_mutex_unlock(&mm64_lock);
    return rc;
}

int mm64_get_page_frame(struct pcb_t *caller, addr_t pgn, addr_t *fpn,
                        int write_access)
{
    if (caller == NULL || caller->mm == NULL)
        return -1;
    return mm64_get_page_frame_for_mm(caller, caller->mm, pgn, fpn, write_access);
}

static int mm64_translate_impl(struct pcb_t *caller, int kernel_space, addr_t vaddr,
                               addr_t *physical_addr, addr_t *pinned_fpn)
{
    struct mm_struct *target_mm;
    struct vm_rg_struct *regions;
    addr_t fpn, pgn, offset;
    int i, covered = 0, rc;

    if (caller == NULL || caller->krnl == NULL || physical_addr == NULL ||
        !mm64_is_canonical(vaddr))
        return -1;

    if (kernel_space) {
        if (vaddr < PAGING64_KERNEL_BASE || caller->krnl->mm == NULL)
            return -1;
        target_mm = caller->krnl->mm;
        regions = caller->mm ? caller->mm->kernel_symrgtbl : NULL;
    } else {
        if (vaddr < PAGING64_USER_START || vaddr >= PAGING64_USER_LIMIT ||
            caller->mm == NULL)
            return -1;
        target_mm = caller->mm;
        regions = caller->mm->symrgtbl;
    }
    if (regions == NULL)
        return -1;
    for (i = 0; i < PAGING_MAX_SYMTBL_SZ; ++i) {
        if (regions[i].rg_end > regions[i].rg_start &&
            vaddr >= regions[i].rg_start && vaddr < regions[i].rg_end) {
            covered = 1;
            break;
        }
    }
    if (!covered)
        return -1;

    pgn = PAGING_PGN(vaddr);
    offset = PAGING_OFFST(vaddr);
    if (!mm64_check_args(caller, target_mm, pgn, &fpn))
        return -1;
    pthread_mutex_lock(&mm64_lock);
    rc = mm64_get_frame_locked(caller, target_mm, pgn, &fpn, 0, pinned_fpn != NULL);
    pthread_mutex_unlock(&mm64_lock);
    if (rc != 0)
        return -1;
    *physical_addr = fpn * PAGING64_PAGESZ + offset;
    if (pinned_fpn != NULL)
        *pinned_fpn = fpn;
    return 0;
}

int mm64_translate(struct pcb_t *caller, int kernel_space, addr_t vaddr,
                   addr_t *physical_addr)
{
    return mm64_translate_impl(caller, kernel_space, vaddr, physical_addr, NULL);
}

int mm64_translate_pin(struct pcb_t *caller, int kernel_space, addr_t vaddr,
                       addr_t *physical_addr, addr_t *pinned_fpn)
{
    if (pinned_fpn == NULL)
        return -1;
    return mm64_translate_impl(caller, kernel_space, vaddr, physical_addr, pinned_fpn);
}

int mm64_unmap_page(struct mm_struct *mm, struct krnl_t *krnl, addr_t pgn)
{
    addr_t *pte_ptr;
    addr_t pte_value;
    int rc = 0;
    if (mm == NULL || krnl == NULL)
        return -1;

    pthread_mutex_lock(&mm64_lock);
    pte_ptr = mm64_get_pte_ptr_locked(mm, pgn, 0);
    if (pte_ptr == NULL || *pte_ptr == 0) {
        pthread_mutex_unlock(&mm64_lock);
        return 0;
    }
    pte_value = *pte_ptr;
    if (PAGING_PAGE_PRESENT(pte_value)) {
        if (krnl->mram == NULL || MEMPHY_put_freefp(krnl->mram, PAGING_FPN(pte_value)) != 0)
            rc = -1;
    } else if (PAGING_PAGE_SWAPPED(pte_value)) {
        int swptyp = (int)PAGING_PTE_SWPTYP(pte_value);
        addr_t swpoff = PAGING_PTE_SWP(pte_value);
        struct memphy_struct *swap = NULL;
        swap = mm64_swap_device(krnl, swptyp);
        if (swap == NULL || MEMPHY_put_freefp(swap, swpoff) != 0)
            rc = -1;
    }
    *pte_ptr = 0;
    pthread_mutex_unlock(&mm64_lock);
    return rc;
}

int vmap_pgd_memset(struct pcb_t *caller, addr_t addr, int pgnum)
{
    int i;
    addr_t start;
    if (caller == NULL || caller->mm == NULL || pgnum < 0 ||
        !mm64_is_canonical(addr))
        return -1;
    start = addr & ~(PAGING64_PAGESZ - 1ULL);
    pthread_mutex_lock(&mm64_lock);
    for (i = 0; i < pgnum; ++i) {
        addr_t pgn = PAGING_PGN(start) + (addr_t)i;
        if (!mm64_page_number_valid(pgn) ||
            mm64_get_pte_ptr_locked(caller->mm, pgn, 1) == NULL) {
            pthread_mutex_unlock(&mm64_lock);
            return -1;
        }
    }
    pthread_mutex_unlock(&mm64_lock);
    return 0;
}

addr_t vmap_page_range(struct pcb_t *caller, addr_t addr, int pgnum,
                       struct framephy_struct *frames, struct vm_rg_struct *ret_rg)
{
    int i;
    struct framephy_struct *frame = frames;
    addr_t start;
    if (caller == NULL || caller->mm == NULL || caller->krnl == NULL || pgnum < 0)
        return (addr_t)-1;
    start = addr & ~(PAGING64_PAGESZ - 1ULL);
    for (i = 0; i < pgnum; ++i) {
        if (frame == NULL)
            return (addr_t)-1;
        if (pte_set_fpn(caller->mm, PAGING_PGN(start) + (addr_t)i, frame->fpn, caller) != 0 ||
            MEMPHY_mark_usedfp(caller->krnl->mram, frame->fpn, caller->mm,
                               PAGING_PGN(start) + (addr_t)i) != 0)
            return (addr_t)-1;
        frame = frame->fp_next;
    }
    if (ret_rg != NULL) {
        ret_rg->vmaid = 0;
        ret_rg->rg_start = start;
        ret_rg->rg_end = start + (addr_t)pgnum * PAGING64_PAGESZ;
        ret_rg->rg_next = NULL;
    }
    return start;
}

addr_t alloc_pages_range(struct pcb_t *caller, int req_pgnum, struct framephy_struct **frm_lst)
{
    struct framephy_struct *head = NULL, *tail = NULL;
    int i;
    if (caller == NULL || caller->krnl == NULL || caller->krnl->mram == NULL ||
        frm_lst == NULL || req_pgnum < 0)
        return (addr_t)-1;
    *frm_lst = NULL;

    for (i = 0; i < req_pgnum; ++i) {
        addr_t fpn;
        struct framephy_struct *node;
        if (MEMPHY_get_freefp(caller->krnl->mram, &fpn) != 0) {
            while (head != NULL) {
                struct framephy_struct *next = head->fp_next;
                (void)MEMPHY_put_freefp(caller->krnl->mram, head->fpn);
                free(head);
                head = next;
            }
            return (addr_t)-3000;
        }
        node = (struct framephy_struct *)calloc(1, sizeof(*node));
        if (node == NULL) {
            (void)MEMPHY_put_freefp(caller->krnl->mram, fpn);
            while (head != NULL) {
                struct framephy_struct *next = head->fp_next;
                (void)MEMPHY_put_freefp(caller->krnl->mram, head->fpn);
                free(head);
                head = next;
            }
            return (addr_t)-1;
        }
        node->fpn = fpn;
        if (tail != NULL)
            tail->fp_next = node;
        else
            head = node;
        tail = node;
    }
    *frm_lst = head;
    return 0;
}

addr_t vm_map_ram(struct pcb_t *caller, addr_t astart, addr_t aend,
                  addr_t mapstart, int incpgnum, struct vm_rg_struct *ret_rg)
{
    struct framephy_struct *frames = NULL, *node;
    addr_t result;
    int i;
    (void)astart;
    (void)aend;
    if (incpgnum < 0)
        return (addr_t)-1;
    result = alloc_pages_range(caller, incpgnum, &frames);
    if (result != 0)
        return result;
    result = vmap_page_range(caller, mapstart, incpgnum, frames, ret_rg);
    for (i = 0, node = frames; node != NULL; ) {
        struct framephy_struct *next = node->fp_next;
        free(node);
        node = next;
        ++i;
    }
    (void)i;
    return result == (addr_t)-1 ? (addr_t)-1 : 0;
}

addr_t vm_map_kernel(struct pcb_t *caller, addr_t astart, addr_t aend,
                     addr_t mapstart, int incpgnum, struct vm_rg_struct *ret_rg)
{
    addr_t aligned_start = mapstart & ~(PAGING64_PAGESZ - 1ULL);
    int i;
    (void)astart;
    (void)aend;
    if (caller == NULL || caller->krnl == NULL || caller->krnl->mm == NULL || incpgnum < 0)
        return (addr_t)-1;
    for (i = 0; i < incpgnum; ++i) {
        addr_t pgn = PAGING_PGN(aligned_start) + (addr_t)i;
        addr_t fpn;
        addr_t *pte_ptr;
        pthread_mutex_lock(&mm64_lock);
        pte_ptr = mm64_get_pte_ptr_locked(caller->krnl->mm, pgn, 1);
        if (pte_ptr == NULL) {
            pthread_mutex_unlock(&mm64_lock);
            return (addr_t)-1;
        }
        pthread_mutex_unlock(&mm64_lock);
        if (mm64_get_page_frame_for_mm(caller, caller->krnl->mm, pgn, &fpn, 0) != 0)
            return (addr_t)-1;
    }
    if (ret_rg != NULL) {
        ret_rg->rg_start = aligned_start;
        ret_rg->rg_end = aligned_start + (addr_t)incpgnum * PAGING64_PAGESZ;
        ret_rg->rg_next = NULL;
    }
    return 0;
}

int __swap_cp_page(struct memphy_struct *mpsrc, addr_t srcfpn,
                   struct memphy_struct *mpdst, addr_t dstfpn)
{
    return mm64_copy_page(mpsrc, srcfpn, mpdst, dstfpn);
}

int init_mm(struct mm_struct *mm, struct pcb_t *caller)
{
    struct vm_area_struct *vma;
    addr_t base;
    if (mm == NULL)
        return -1;

    memset(mm, 0, sizeof(*mm));
    mm->owner = caller;
    mm->pgd = (addr_t *)calloc(PAGING64_PT_ENTRIES, sizeof(addr_t));
    if (mm->pgd == NULL)
        return -1;
    mm->page_table_bytes = PAGING64_PAGESZ;

    vma = (struct vm_area_struct *)calloc(1, sizeof(*vma));
    if (vma == NULL) {
        free(mm->pgd);
        mm->pgd = NULL;
        mm->page_table_bytes = 0;
        return -1;
    }
    base = (caller == NULL) ? PAGING64_KERNEL_BASE : PAGING64_USER_START;
    vma->vm_id = 0;
    vma->vm_start = base;
    vma->vm_end = base;
    vma->sbrk = base;
    vma->vm_mm = mm;
    vma->vm_freerg_list = NULL;
    vma->vm_next = NULL;
    mm->mmap = vma;
    return 0;
}

static void mm64_free_table_recursive(addr_t *table, int level)
{
    unsigned int i;
    if (table == NULL)
        return;
    if (level > 1) {
        for (i = 0; i < PAGING64_PT_ENTRIES; ++i) {
            if (table[i] != 0)
                mm64_free_table_recursive((addr_t *)(uintptr_t)table[i], level - 1);
        }
    }
    free(table);
}

static int mm64_release_table_pages(addr_t *table, int level,
                                    struct memphy_struct *ram,
                                    struct memphy_struct *active_swap)
{
    unsigned int i;
    if (table == NULL)
        return 0;
    if (level > 1) {
        for (i = 0; i < PAGING64_PT_ENTRIES; ++i) {
            if (table[i] != 0) {
                int rc = mm64_release_table_pages((addr_t *)(uintptr_t)table[i], level - 1,
                                                  ram, active_swap);
                if (rc != 0)
                    return rc;
            }
        }
    } else {
        for (i = 0; i < PAGING64_PT_ENTRIES; ++i) {
            addr_t pte = table[i];
            if (pte == 0)
                continue;
            if (PAGING_PAGE_PRESENT(pte)) {
                if (ram == NULL || MEMPHY_put_freefp(ram, PAGING_FPN(pte)) != 0)
                    return -1;
            } else if (PAGING_PAGE_SWAPPED(pte)) {
                int type = (int)PAGING_PTE_SWPTYP(pte);
                addr_t off = PAGING_PTE_SWP(pte);
                struct memphy_struct *swap =
                    (active_swap != NULL && type >= 0 && type < PAGING_MAX_MMSWP)
                    ? active_swap + type : NULL;
                if (swap == NULL || MEMPHY_put_freefp(swap, off) != 0)
                    return -1;
            }
            table[i] = 0;
        }
    }
    return 0;
}

int mm_release_physical_pages(struct mm_struct *mm, struct krnl_t *krnl)
{
    int rc;
    if (mm == NULL || krnl == NULL)
        return -1;
    pthread_mutex_lock(&mm64_lock);
    rc = mm64_release_table_pages(mm->pgd, 5, krnl->mram, krnl->active_mswp);
    pthread_mutex_unlock(&mm64_lock);
    return rc;
}

int mm_destroy(struct mm_struct *mm)
{
    struct vm_area_struct *vma;
    if (mm == NULL)
        return 0;
    pthread_mutex_lock(&mm64_lock);
    mm64_free_table_recursive(mm->pgd, 5);
    mm->pgd = NULL;
    mm->p4d = mm->pud = mm->pmd = mm->pt = NULL;
    vma = mm->mmap;
    while (vma != NULL) {
        struct vm_area_struct *next_vma = vma->vm_next;
        struct vm_rg_struct *rg = vma->vm_freerg_list;
        while (rg != NULL) {
            struct vm_rg_struct *next_rg = rg->rg_next;
            free(rg);
            rg = next_rg;
        }
        free(vma);
        vma = next_vma;
    }
    mm->mmap = NULL;
    while (mm->fifo_pgn != NULL) {
        struct pgn_t *next = mm->fifo_pgn->pg_next;
        free(mm->fifo_pgn);
        mm->fifo_pgn = next;
    }
    mm->page_table_bytes = 0;
    pthread_mutex_unlock(&mm64_lock);
    return 0;
}

int enlist_vm_rg_node(struct vm_rg_struct **rglist, struct vm_rg_struct *rgnode)
{
    if (rglist == NULL || rgnode == NULL)
        return -1;
    rgnode->rg_next = *rglist;
    *rglist = rgnode;
    return 0;
}

int enlist_pgn_node(struct pgn_t **plist, addr_t pgn)
{
    struct pgn_t *node;
    struct pgn_t *cur;
    if (plist == NULL)
        return -1;
    for (cur = *plist; cur != NULL; cur = cur->pg_next)
        if (cur->pgn == pgn)
            return 0;
    node = (struct pgn_t *)calloc(1, sizeof(*node));
    if (node == NULL)
        return -1;
    node->pgn = pgn;
    if (*plist == NULL) {
        *plist = node;
    } else {
        cur = *plist;
        while (cur->pg_next != NULL)
            cur = cur->pg_next;
        cur->pg_next = node;
    }
    return 0;
}

struct vm_rg_struct *init_vm_rg(addr_t rg_start, addr_t rg_end)
{
    struct vm_rg_struct *node;
    if (rg_start > rg_end)
        return NULL;
    node = (struct vm_rg_struct *)calloc(1, sizeof(*node));
    if (node == NULL)
        return NULL;
    node->rg_start = rg_start;
    node->rg_end = rg_end;
    return node;
}

int find_victim_page(struct mm_struct *mm, addr_t *retpgn)
{
    struct pgn_t *node;
    if (mm == NULL || retpgn == NULL || mm->fifo_pgn == NULL)
        return -1;
    node = mm->fifo_pgn;
    mm->fifo_pgn = node->pg_next;
    *retpgn = node->pgn;
    free(node);
    return 0;
}

int print_list_fp(struct framephy_struct *fp)
{
    printf("frames:");
    while (fp != NULL) {
        printf(" %llu", (unsigned long long)fp->fpn);
        fp = fp->fp_next;
    }
    printf("\n");
    return 0;
}

int print_list_rg(struct vm_rg_struct *rg)
{
    printf("free regions:");
    while (rg != NULL) {
        printf(" [0x%llx,0x%llx)", (unsigned long long)rg->rg_start,
               (unsigned long long)rg->rg_end);
        rg = rg->rg_next;
    }
    printf("\n");
    return 0;
}

int print_list_vma(struct vm_area_struct *vma)
{
    printf("VMAs:");
    while (vma != NULL) {
        printf(" [0x%llx,0x%llx)", (unsigned long long)vma->vm_start,
               (unsigned long long)vma->vm_end);
        vma = vma->vm_next;
    }
    printf("\n");
    return 0;
}

int print_list_pgn(struct pgn_t *node)
{
    printf("pages:");
    while (node != NULL) {
        printf(" %llu", (unsigned long long)node->pgn);
        node = node->pg_next;
    }
    printf("\n");
    return 0;
}

static void mm64_print_table_chain(addr_t *table, int level,
                                   addr_t *tables[5], unsigned int *printed,
                                   int *truncated)
{
    unsigned int i;

    if (table == NULL || tables == NULL || printed == NULL || truncated == NULL ||
        *truncated)
        return;

    /* Save this table's address in the matching paging-level slot. */
    tables[5 - level] = table;

    /* Reaching level 1 means the PT itself exists. Print it even when all
       leaf PTEs are zero: ALLOC creates table structure, not RAM mappings. */
    if (level == 1) {
        printf(" PDG=%" PRIxPTR " P4g=%" PRIxPTR
               " PUD=%" PRIxPTR " PMD=%" PRIxPTR
               " PT=%" PRIxPTR "\n",
               (uintptr_t)tables[0],
               (uintptr_t)tables[1],
               (uintptr_t)tables[2],
               (uintptr_t)tables[3],
               (uintptr_t)tables[4]);
        ++(*printed);
        if (*printed >= 128)
            *truncated = 1;
        return;
    }

    for (i = 0; i < PAGING64_PT_ENTRIES && !*truncated; ++i) {
        addr_t entry = table[i];
        if (entry == 0)
            continue;

        /* Entries above PT levels contain the address of the next table. */
        mm64_print_table_chain((addr_t *)(uintptr_t)entry, level - 1,
                               tables, printed, truncated);
    }
}

int print_pgtbl(struct pcb_t *caller, addr_t start, addr_t end)
{
    unsigned int printed = 0;
    addr_t *tables[5] = {NULL, NULL, NULL, NULL, NULL};
    int truncated = 0;

    if (caller == NULL || caller->mm == NULL || caller->mm->pgd == NULL)
        return -1;

    (void)start;
    (void)end;

    pthread_mutex_lock(&mm64_lock);
    mm64_print_table_chain(caller->mm->pgd, 5, tables, &printed, &truncated);
    pthread_mutex_unlock(&mm64_lock);

    return 0;
}

void mm_print_stats(const struct mm_struct *mm, const char *label)
{
    if (mm == NULL)
        return;
    printf("MM stats %s: accesses=%llu, page-table-bytes=%llu, faults=%llu, swap-in=%llu, swap-out=%llu\n",
           label ? label : "",
           (unsigned long long)mm->page_table_accesses,
           (unsigned long long)mm->page_table_bytes,
           (unsigned long long)mm->page_faults,
           (unsigned long long)mm->swap_ins,
           (unsigned long long)mm->swap_outs);
}

/* Reserve physical frames and publish all kernel PTEs as one mapping. */
int mm64_map_kernel_contiguous(struct pcb_t *caller, addr_t start, addr_t size)
{
    if (!caller || !caller->krnl || !caller->krnl->mm || !caller->krnl->mram ||
        !size || size - 1 > UINT64_MAX - start)
        return -1;
    struct mm_struct *mm = caller->krnl->mm;
    struct memphy_struct *ram = caller->krnl->mram;
    addr_t first = PAGING_PGN(start);
    addr_t count = PAGING_PGN(start + size - 1) - first + 1;
    addr_t frame, i;
    int rc = -1;

    if (count > ram->maxsz / PAGING_PAGESZ)
        return -1;
    pthread_mutex_lock(&mm64_lock);
    /* Prepare PTE storage before claiming frames, so publication cannot
       fail halfway through because of a page-table allocation. */
    for (i = 0; i < count; ++i) {
        addr_t *pte = mm64_get_pte_ptr_locked(mm, first + i, 1);
        if (!pte || (*pte && !PAGING_PAGE_PRESENT(*pte)))
            goto out;
    }
    if (MEMPHY_alloc_contiguous(ram, count, mm, first, &frame) != 0)
        goto out;
    for (i = 0; i < count; ++i) {
        addr_t *pte = mm64_get_pte_ptr_locked(mm, first + i, 0);
        if (!*pte)
            init_pte(pte, 1, frame + i, 0, 0, 0, 0);
    }
    rc = 0;
out:
    pthread_mutex_unlock(&mm64_lock);
    return rc;
}

int free_pcb_memph(struct pcb_t *caller)
{
    if (caller == NULL || caller->mm == NULL || caller->krnl == NULL)
        return -1;
    dma_quiesce();                    /* no DMA may still touch our frames */
    (void)libkmem_release_all(caller); /* give back kmalloc memory */
    if (mm_release_physical_pages(caller->mm, caller->krnl) != 0)
        return -1;
    return mm_destroy(caller->mm);
}

int pgalloc(struct pcb_t *proc, uint32_t size, uint32_t reg_index)
{
    return liballoc(proc, size, reg_index);
}

int pgfree_data(struct pcb_t *proc, uint32_t reg_index)
{
    return libfree(proc, reg_index);
}

int pgread(struct pcb_t *proc, uint32_t source, addr_t offset, uint32_t destination)
{
    uint32_t value = 0;
    int rc = libread(proc, source, offset, &value);
    if (rc == 0 && destination < 10)
        proc->regs[destination] = value;
    return rc;
}

int pgwrite(struct pcb_t *proc, BYTE data, uint32_t destination, addr_t offset)
{
    return libwrite(proc, data, destination, offset);
}

#endif /* MM64 */
