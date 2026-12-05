/*
 * Memory-management data structures for the CO2018 Simple OS simulator.
 * The 64-bit build uses sparse, dynamically allocated five-level page tables.
 */
#ifndef OSMM_H
#define OSMM_H

#include <stdint.h>
#include <stddef.h>

#define MM_PAGING
#define PAGING_MAX_MMSWP 4
#define PAGING_MAX_SYMTBL_SZ 30

#ifdef MM64
#define ADDR_TYPE uint64_t
#else
#define ADDR_TYPE uint32_t
#endif

typedef char BYTE;
typedef ADDR_TYPE addr_t;

#ifdef MM64
#define FORMAT_ADDR "%llu"
#define FORMATX_ADDR "0x%016llx"
#else
#define FORMAT_ADDR "%u"
#define FORMATX_ADDR "0x%08x"
#endif

struct pgn_t {
    addr_t pgn;
    struct pgn_t *pg_next;
};

struct vm_rg_struct {
    int vmaid;
    addr_t rg_start;
    addr_t rg_end;
    struct vm_rg_struct *rg_next;
};

struct mm_struct;
struct pcb_t;

struct vm_area_struct {
    unsigned long vm_id;
    addr_t vm_start;
    addr_t vm_end;
    addr_t sbrk;
    struct mm_struct *vm_mm;
    struct vm_rg_struct *vm_freerg_list;
    struct vm_area_struct *vm_next;
};

struct kcache_pool_struct {
    int size;
    int align;
    addr_t storage;
};

struct mm_struct {
#ifdef MM64
    /* PGD root. Entries at each non-leaf level contain the next table's pointer. */
    addr_t *pgd;
    /* Kept for compatibility with the original project structure. */
    addr_t *p4d;
    addr_t *pud;
    addr_t *pmd;
    addr_t *pt;
#else
    uint32_t *pgd;
#endif
    struct vm_area_struct *mmap;
    struct vm_rg_struct symrgtbl[PAGING_MAX_SYMTBL_SZ];
    struct pgn_t *fifo_pgn;
    struct kcache_pool_struct *kcpooltbl;

    /* Per-process records for allocations made in the shared kernel address space. */
    struct vm_rg_struct kernel_symrgtbl[PAGING_MAX_SYMTBL_SZ];

    /* NULL for the shared kernel address space; otherwise the owning PCB. */
    struct pcb_t *owner;

    /* Statistics required for the memory-management report. */
    uint64_t page_table_accesses;
    uint64_t page_table_bytes;
    uint64_t page_faults;
    uint64_t swap_ins;
    uint64_t swap_outs;
};

struct framephy_struct {
    addr_t fpn;
    struct framephy_struct *fp_next;
    struct mm_struct *owner;
    addr_t pgn;
    int pins;           /* >0: frame must not be evicted (DMA in flight) */
};

struct memphy_struct {
    BYTE *storage;
    addr_t maxsz;
    int rdmflg;
    addr_t cursor;

    struct framephy_struct *free_fp_list;
    struct framephy_struct *used_fp_list;
    struct framephy_struct *used_fp_tail;

    void *lock_impl; /* opaque pthread_mutex_t allocated by mm-memphy.c */
    int lock_initialized;
};

#endif /* OSMM_H */
