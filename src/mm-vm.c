/* Virtual-memory-area management for the 64-bit paging configuration. */
#include "mm64.h"
#include <stdlib.h>
#include <stdint.h>

static int range_end(addr_t start, addr_t size, addr_t *end)
{
    if (end == NULL || size == 0 || start > UINT64_MAX - size)
        return -1;
    *end = start + size;
    return 0;
}

struct vm_area_struct *get_vma_by_num(struct mm_struct *mm, int vmaid)
{
    struct vm_area_struct *vma;
    if (mm == NULL || vmaid < 0)
        return NULL;
    for (vma = mm->mmap; vma != NULL; vma = vma->vm_next) {
        if (vma->vm_id == (unsigned long)vmaid)
            return vma;
    }
    return NULL;
}

int __mm_swap_page(struct pcb_t *caller, addr_t victim_fpn, addr_t swap_fpn)
{
    struct memphy_struct *ram;
    struct memphy_struct *swap;
    if (caller == NULL || caller->krnl == NULL || caller->krnl->mram == NULL)
        return -1;
    ram = caller->krnl->mram;
    swap = caller->krnl->active_mswp;
    if (swap == NULL || victim_fpn >= ram->maxsz / PAGING64_PAGESZ ||
        swap_fpn >= swap->maxsz / PAGING64_PAGESZ)
        return -1;
    return __swap_cp_page(ram, victim_fpn, swap, swap_fpn);
}

struct vm_rg_struct *get_vm_area_node_at_brk(struct pcb_t *caller, int vmaid,
                                              addr_t alignedsz)
{
    struct vm_area_struct *vma;
    struct vm_rg_struct *region;
    addr_t end;
    if (caller == NULL || caller->mm == NULL || alignedsz == 0 ||
        (alignedsz & (PAGING64_PAGESZ - 1ULL)) != 0)
        return NULL;
    vma = get_vma_by_num(caller->mm, vmaid);
    if (vma == NULL || range_end(vma->sbrk, alignedsz, &end) != 0)
        return NULL;
    if (caller->mm->owner == NULL) {
        if (vma->sbrk < PAGING64_KERNEL_BASE || end <= vma->sbrk)
            return NULL;
    } else if (vma->sbrk < PAGING64_USER_START || end > PAGING64_USER_LIMIT) {
        return NULL;
    }
    region = init_vm_rg(vma->sbrk, end);
    if (region != NULL)
        region->vmaid = vmaid;
    return region;
}

int validate_overlap_vm_area(struct pcb_t *caller, int vmaid,
                             addr_t vmastart, addr_t vmaend)
{
    struct vm_area_struct *vma;
    struct vm_area_struct *target;
    if (caller == NULL || caller->mm == NULL || vmastart >= vmaend)
        return -1;
    target = get_vma_by_num(caller->mm, vmaid);
    if (target == NULL)
        return -1;
    for (vma = caller->mm->mmap; vma != NULL; vma = vma->vm_next) {
        if (vma == target || vma->vm_start == vma->vm_end)
            continue;
        if (OVERLAP(vmastart, vmaend, vma->vm_start, vma->vm_end))
            return -1;
    }
    return 0;
}

int mm_extend_vma(struct mm_struct *mm, int vmaid, addr_t inc_sz)
{
    struct vm_area_struct *vma;
    addr_t aligned_size;
    addr_t new_end;
    if (mm == NULL || inc_sz == 0)
        return -1;
    if (inc_sz > UINT64_MAX - (PAGING64_PAGESZ - 1ULL))
        return -1;
    aligned_size = PAGING64_PAGE_ALIGNSZ(inc_sz);
    vma = get_vma_by_num(mm, vmaid);
    if (vma == NULL || aligned_size == 0 ||
        range_end(vma->sbrk, aligned_size, &new_end) != 0)
        return -1;
    if (mm->owner == NULL) {
        if (vma->sbrk < PAGING64_KERNEL_BASE || new_end <= vma->sbrk)
            return -1;
    } else if (vma->sbrk < PAGING64_USER_START || new_end > PAGING64_USER_LIMIT) {
        return -1;
    }
    /* A VMA is a reserved virtual interval; actual frames are allocated on
       first access. This keeps multi-level page tables sparse. */
    vma->vm_end = new_end;
    vma->sbrk = new_end;
    return 0;
}

int inc_vma_limit(struct pcb_t *caller, int vmaid, addr_t inc_sz)
{
    if (caller == NULL || caller->mm == NULL)
        return -1;
    return mm_extend_vma(caller->mm, vmaid, inc_sz);
}
