#ifndef MM_H
#define MM_H

#include "common.h"
#include "bitops.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The current assignment's long-address build uses 4 KiB pages. */
#define PAGING_CPU_BUS_WIDTH 57U
#define PAGING_PAGESZ 4096ULL
#define PAGING_PAGE_SHIFT 12U
#define PAGING_MEMRAMSZ BIT_ULL(28)
#define PAGING_MEMSWPSZ BIT_ULL(29)
#define PAGING_PAGE_ALIGNSZ(sz) ((((uint64_t)(sz) + PAGING_PAGESZ - 1) / PAGING_PAGESZ) * PAGING_PAGESZ)
#define PAGING_SWPFPN_OFFSET 5U
#define PAGING_MAX_PGN (1ULL << (PAGING_CPU_BUS_WIDTH - PAGING_PAGE_SHIFT))
#define PAGING_SBRK_INIT_SZ PAGING_PAGESZ

/* Leaf PTE flags retain the assignment's visible 32-bit flag positions. */
#define PAGING_PTE_PRESENT_MASK ((addr_t)1ULL << 31)
#define PAGING_PTE_SWAPPED_MASK ((addr_t)1ULL << 30)
#define PAGING_PTE_RESERVE_MASK ((addr_t)1ULL << 29)
#define PAGING_PTE_DIRTY_MASK ((addr_t)1ULL << 28)
#define PAGING_PTE_EMPTY01_MASK ((addr_t)1ULL << 14)
#define PAGING_PTE_EMPTY02_MASK ((addr_t)1ULL << 13)
#define PAGING_PTE_SET_PRESENT(pte) ((pte) |= PAGING_PTE_PRESENT_MASK)
#define PAGING_PAGE_PRESENT(pte) ((((addr_t)(pte)) & PAGING_PTE_PRESENT_MASK) != 0)
#define PAGING_PAGE_SWAPPED(pte) ((((addr_t)(pte)) & PAGING_PTE_SWAPPED_MASK) != 0)

#define PAGING_PTE_USRNUM_LOBIT 15U
#define PAGING_PTE_USRNUM_HIBIT 27U
#define PAGING_PTE_FPN_LOBIT 0U
#define PAGING_PTE_FPN_HIBIT 12U
#define PAGING_PTE_SWPTYP_LOBIT 0U
#define PAGING_PTE_SWPTYP_HIBIT 4U
#define PAGING_PTE_SWPOFF_LOBIT 5U
#define PAGING_PTE_SWPOFF_HIBIT 25U

#define PAGING_PTE_USRNUM_MASK (((addr_t)0x1fffULL) << PAGING_PTE_USRNUM_LOBIT)
#define PAGING_PTE_FPN_MASK (((addr_t)1ULL << 13) - 1ULL)
/* MM64 extends the frame number into unused upper bits while preserving the
 * assignment-defined low 32-bit PTE layout. */
#define PAGING_PTE_FPN_EXT_SHIFT 32U
#define PAGING_PTE_FPN_EXT_MASK (((addr_t)0xfffffULL) << PAGING_PTE_FPN_EXT_SHIFT)
#define PAGING_PTE_SWPTYP_MASK ((addr_t)0x1fULL)
#define PAGING_PTE_SWPOFF_MASK (((addr_t)0x1fffffULL) << PAGING_PTE_SWPOFF_LOBIT)

#define PAGING_PTE_OFFST(pte) ((addr_t)(pte) & (PAGING_PAGESZ - 1ULL))
#define PAGING_PTE_PGN(pte) (((addr_t)(pte) >> PAGING_PAGE_SHIFT) & (PAGING_MAX_PGN - 1ULL))
#define PAGING_PTE_FPN(pte) ((((addr_t)(pte)) & PAGING_PTE_FPN_MASK) | \
    (((((addr_t)(pte)) & PAGING_PTE_FPN_EXT_MASK) >> PAGING_PTE_FPN_EXT_SHIFT) << 13))
#define PAGING_PTE_SWP(pte) ((((addr_t)(pte)) & PAGING_PTE_SWPOFF_MASK) >> PAGING_SWPFPN_OFFSET)
#define PAGING_PTE_SWPTYP(pte) (((addr_t)(pte)) & PAGING_PTE_SWPTYP_MASK)

#define PAGING_OFFST(x) ((addr_t)(x) & (PAGING_PAGESZ - 1ULL))
#define PAGING_PGN(x) (((addr_t)(x) >> PAGING_PAGE_SHIFT) & (PAGING_MAX_PGN - 1ULL))
#define PAGING_FPN(pte) PAGING_PTE_FPN(pte)
#define PAGING_SWP(pte) PAGING_PTE_SWP(pte)

#define SETBIT(v, mask) ((v) |= (addr_t)(mask))
#define CLRBIT(v, mask) ((v) &= ~((addr_t)(mask)))
#define SETVAL(v, value, mask, offst) ((v) = (((v) & ~((addr_t)(mask))) | ((((addr_t)(value)) << (offst)) & (addr_t)(mask))))
#define GETVAL(v, mask, offst) ((((addr_t)(v)) & (addr_t)(mask)) >> (offst))

#define INCLUDE(x1,x2,y1,y2) ((x1) <= (y1) && (x2) >= (y2))
#define OVERLAP(x1,x2,y1,y2) ((x1) < (y2) && (y1) < (x2))

/* Page-table and mapping operations. */
struct vm_rg_struct *init_vm_rg(addr_t rg_start, addr_t rg_end);
int enlist_vm_rg_node(struct vm_rg_struct **rglist, struct vm_rg_struct *rgnode);
int enlist_pgn_node(struct pgn_t **pgnlist, addr_t pgn);
int vmap_pgd_memset(struct pcb_t *caller, addr_t addr, int pgnum);
addr_t vmap_page_range(struct pcb_t *caller, addr_t addr, int pgnum,
                       struct framephy_struct *frames, struct vm_rg_struct *ret_rg);
addr_t vm_map_ram(struct pcb_t *caller, addr_t astart, addr_t aend, addr_t mapstart,
                  int incpgnum, struct vm_rg_struct *ret_rg);
addr_t vm_map_kernel(struct pcb_t *caller, addr_t astart, addr_t aend, addr_t mapstart,
                     int incpgnum, struct vm_rg_struct *ret_rg);
addr_t alloc_pages_range(struct pcb_t *caller, int incpgnum, struct framephy_struct **frm_lst);
int __swap_cp_page(struct memphy_struct *mpsrc, addr_t srcfpn,
                   struct memphy_struct *mpdst, addr_t dstfpn);

/* PTE operations. */
int get_pd_from_address(addr_t addr, addr_t *pgd, addr_t *p4d,
                        addr_t *pud, addr_t *pmd, addr_t *pt);
int get_pd_from_pagenum(addr_t pgn, addr_t *pgd, addr_t *p4d,
                        addr_t *pud, addr_t *pmd, addr_t *pt);
int pte_set_fpn(struct mm_struct *mm, addr_t pgn, addr_t fpn, struct pcb_t *caller);
int pte_set_swap_mm(struct mm_struct *mm, addr_t pgn, int swptyp, addr_t swpoff);
int pte_set_swap(struct pcb_t *caller, addr_t pgn, int swptyp, addr_t swpoff);
addr_t pte_get_entry(struct mm_struct *mm, addr_t pgn, struct pcb_t *caller);
int pte_set_entry(struct mm_struct *mm, addr_t pgn, uint64_t pte_val, struct pcb_t *caller);
int init_pte(addr_t *pte, int pre, addr_t fpn, int drt,
             int swp, int swptyp, addr_t swpoff);

/* Core MM lifecycle and access helpers. */
int init_mm(struct mm_struct *mm, struct pcb_t *caller);
int mm_destroy(struct mm_struct *mm);
int mm_release_physical_pages(struct mm_struct *mm, struct krnl_t *krnl);
int mm64_get_page_frame(struct pcb_t *caller, addr_t pgn, addr_t *fpn, int write_access);
int mm64_get_page_frame_for_mm(struct pcb_t *caller, struct mm_struct *mm,
                               addr_t pgn, addr_t *fpn, int write_access);
int mm64_unmap_page(struct mm_struct *mm, struct krnl_t *krnl, addr_t pgn);
int mm64_translate(struct pcb_t *caller, int kernel_space, addr_t vaddr, addr_t *physical_addr);
/* Like mm64_translate, but atomically pins the backing RAM frame (returned in
 * *pinned_fpn) so it cannot be evicted until MEMPHY_pin(.., -1) is called. */
int mm64_translate_pin(struct pcb_t *caller, int kernel_space, addr_t vaddr,
                       addr_t *physical_addr, addr_t *pinned_fpn);
/* Read/write one byte of a virtual page entirely under the MM lock, so the
 * frame cannot be evicted between translation and the actual access. */
int mm64_access_byte(struct pcb_t *caller, struct mm_struct *mm, addr_t pgn,
                     addr_t offset, int write, BYTE *data);
void mm_print_stats(const struct mm_struct *mm, const char *label);
int free_pcb_memph(struct pcb_t *caller);

/* Region allocation / access helpers. */
int __alloc(struct pcb_t *caller, int vmaid, int rgid, addr_t size, addr_t *alloc_addr);
int __free(struct pcb_t *caller, int vmaid, int rgid);
int __read(struct pcb_t *caller, int vmaid, int rgid, addr_t offset, BYTE *data);
int __write(struct pcb_t *caller, int vmaid, int rgid, addr_t offset, BYTE value);
int pgalloc(struct pcb_t *proc, uint32_t size, uint32_t reg_index);
int pgfree_data(struct pcb_t *proc, uint32_t reg_index);
int pgread(struct pcb_t *proc, uint32_t source, addr_t offset, uint32_t destination);
int pgwrite(struct pcb_t *proc, BYTE data, uint32_t destination, addr_t offset);
int pg_getval(struct mm_struct *mm, addr_t addr, BYTE *data, struct pcb_t *caller);
int pg_setval(struct mm_struct *mm, addr_t addr, BYTE value, struct pcb_t *caller);

/* VMA operations. */
struct vm_rg_struct *get_symrg_byid(struct mm_struct *mm, int rgid);
int validate_overlap_vm_area(struct pcb_t *caller, int vmaid, addr_t vmastart, addr_t vmaend);
int get_free_vmrg_area(struct pcb_t *caller, int vmaid, addr_t size, struct vm_rg_struct *newrg);
int inc_vma_limit(struct pcb_t *caller, int vmaid, addr_t inc_sz);
int mm_extend_vma(struct mm_struct *mm, int vmaid, addr_t inc_sz);
int find_victim_page(struct mm_struct *mm, addr_t *pgn);
struct vm_area_struct *get_vma_by_num(struct mm_struct *mm, int vmaid);
struct vm_rg_struct *get_vm_area_node_at_brk(struct pcb_t *caller, int vmaid, addr_t alignedsz);

/* Physical-memory operations. */
int MEMPHY_get_freefp(struct memphy_struct *mp, addr_t *fpn);
int MEMPHY_put_freefp(struct memphy_struct *mp, addr_t fpn);
int MEMPHY_mark_usedfp(struct memphy_struct *mp, addr_t fpn, struct mm_struct *owner, addr_t pgn);
int MEMPHY_take_oldest_usedfp(struct memphy_struct *mp, addr_t *fpn,
                              struct mm_struct **owner, addr_t *pgn);
int MEMPHY_alloc_contiguous(struct memphy_struct *mp, addr_t count,
                            struct mm_struct *owner, addr_t first_pgn, addr_t *first_fpn);
int MEMPHY_pin(struct memphy_struct *mp, addr_t fpn, int delta);
int mm64_map_kernel_contiguous(struct pcb_t *caller, addr_t start, addr_t size);
int MEMPHY_read(struct memphy_struct *mp, addr_t addr, BYTE *value);
int MEMPHY_write(struct memphy_struct *mp, addr_t addr, BYTE data);
int MEMPHY_dump(struct memphy_struct *mp);
int init_memphy(struct memphy_struct *mp, addr_t max_size, int randomflg);
int MEMPHY_lock(struct memphy_struct *mp);
int MEMPHY_unlock(struct memphy_struct *mp);
int MEMPHY_destroy(struct memphy_struct *mp);

int print_list_fp(struct framephy_struct *fp);
int print_list_rg(struct vm_rg_struct *rg);
int print_list_vma(struct vm_area_struct *rg);
int print_list_pgn(struct pgn_t *ip);
int print_pgtbl(struct pcb_t *ip, addr_t start, addr_t end);

#ifdef __cplusplus
}
#endif

#endif /* MM_H */
