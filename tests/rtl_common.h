/* Shared boot/spawn helpers for the harnesses that run with the REAL Verilated
 * DMA engine (verify_mm_rtl.c, race_mm_rtl.c).  Header-only on purpose. */
#ifndef RTL_COMMON_H
#define RTL_COMMON_H
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "common.h"
#include "mm64.h"
#include "libmem.h"
#include "sched.h"
#include "queue.h"
#include "dpi_rtl.h"
#include "sysbus.h"

static struct krnl_t krnl;
static struct memphy_struct ram, swp[PAGING_MAX_MMSWP];

/* Fresh kernel: one RAM device of `ram_frames` frames, one 1 MiB SWAP device. */
static void boot(unsigned ram_frames)
{
    int i;
    memset(&krnl, 0, sizeof krnl);
    init_memphy(&ram, (addr_t)ram_frames * 4096, 1);
    for (i = 0; i < PAGING_MAX_MMSWP; i++)
        init_memphy(&swp[i], i == 0 ? 4096UL * 256 : 0, 1);
    krnl.mram = &ram;
    krnl.active_mswp = &swp[0];
    krnl.mm = calloc(1, sizeof(struct mm_struct));
    init_mm(krnl.mm, NULL);
    init_scheduler();
}

/* New process that is already "running" (visible to the memmap syscall). */
static struct pcb_t *spawn(void)
{
    static uint32_t pid = 1;
    struct pcb_t *p = calloc(1, sizeof *p);
    p->pid = pid++;
    p->krnl = &krnl;
    p->prio = 10;
    p->mm = calloc(1, sizeof(struct mm_struct));
    init_mm(p->mm, p);
    add_proc(p);
    (void)get_proc();
    return p;
}

static void reap(struct pcb_t *p)
{
    finish_proc(p);
    free_pcb_memph(p);
    free(p->mm);
    free(p);
}
#endif
