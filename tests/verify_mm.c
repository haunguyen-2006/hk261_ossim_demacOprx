/* Regression harness for the memory subsystem (links with dma_stub.c when
 * Verilator is unavailable).  Build: see tests/run_tests.sh */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "common.h"
#include "mm64.h"
#include "libmem.h"
#include "sched.h"
#include "queue.h"

static int checks, failed;
#define CHECK(c, msg) do { checks++; if (!(c)) { failed++; printf("FAIL: %s (line %d)\n", msg, __LINE__); } } while (0)

static struct krnl_t krnl;
static struct memphy_struct ram, swp[PAGING_MAX_MMSWP];

static void boot(unsigned ram_frames)
{
    int i;
    memset(&krnl, 0, sizeof krnl);
    init_memphy(&ram, (addr_t)ram_frames * 4096, 1);
    for (i = 0; i < PAGING_MAX_MMSWP; i++) init_memphy(&swp[i], i == 0 ? 4096UL * 256 : 0, 1);
    krnl.mram = &ram; krnl.active_mswp = &swp[0];
    krnl.mm = calloc(1, sizeof(struct mm_struct));
    init_mm(krnl.mm, NULL);
    init_scheduler();
}
static struct pcb_t *spawn(void)
{
    static uint32_t pid = 1;
    struct pcb_t *p = calloc(1, sizeof *p);
    p->pid = pid++; p->krnl = &krnl; p->prio = 10;
    p->mm = calloc(1, sizeof(struct mm_struct));
    init_mm(p->mm, p);
    add_proc(p);
    (void)get_proc();               /* now "running": visible to the memmap syscall */
    return p;
}
static void reap(struct pcb_t *p) { finish_proc(p); free_pcb_memph(p); free(p->mm); free(p); }
static size_t free_frames(struct memphy_struct *m)
{ size_t n = 0; struct framephy_struct *f; for (f = m->free_fp_list; f; f = f->fp_next) n++; return n; }

static void test_basic(void)
{
    struct pcb_t *p = spawn(); uint32_t v = 0;
    struct vm_area_struct *vma = get_vma_by_num(p->mm, 0);
    addr_t brk1;
    CHECK(liballoc(p, 300, 0) == 0, "alloc 300");
    brk1 = vma->sbrk;
    CHECK(liballoc(p, 3000, 1) == 0, "alloc 3000 reuses page tail");
    CHECK(p->regs[1] == p->mm->symrgtbl[1].rg_start, "ALLOC returns reused address");
    CHECK(vma->sbrk == brk1, "tail of the page was reused (no internal fragmentation)");
    CHECK(p->mm->symrgtbl[1].rg_start == p->mm->symrgtbl[0].rg_start + 300, "second region follows the first");
    CHECK(libwrite(p, 0x5a, 0, 299) == 0 && libread(p, 0, 299, &v) == 0 && v == 0x5a, "read/write inside region");
    CHECK(libwrite(p, 1, 0, 300) != 0, "write past region end rejected");
    CHECK(libread(p, 5, 0, &v) != 0, "read of unallocated region rejected");
    reap(p);
}
static void test_cpu_read(void)
{
    /* the READ instruction must land in the destination register */
    extern int run(struct pcb_t *);
    struct pcb_t *p = spawn();
    struct inst_t prog[3];
    struct code_seg_t code;
    memset(prog, 0, sizeof prog);
    prog[0].opcode = ALLOC; prog[0].arg_0 = 100; prog[0].arg_1 = 0;
    prog[1].opcode = WRITE; prog[1].arg_0 = 77;  prog[1].arg_1 = 0; prog[1].arg_2 = 5;
    prog[2].opcode = READ;  prog[2].arg_0 = 0;   prog[2].arg_1 = 5; prog[2].arg_2 = 3;
    code.text = prog; code.size = 3; p->code = &code;
    p->regs[3] = 0;
    run(p); run(p); run(p);
    CHECK(p->regs[3] == 77, "READ stores the byte in the destination register");
    p->code = NULL;
    reap(p);
}
static void test_swap(void)
{
    struct pcb_t *p = spawn(); int i; uint32_t v; int ok = 1;
    for (i = 0; i < 12; i++) CHECK(liballoc(p, 4096, i) == 0, "alloc page");
    for (i = 0; i < 12; i++) libwrite(p, 0x10 + i, i, 17);
    for (i = 0; i < 12; i++) if (libread(p, i, 17, &v) != 0 || v != (uint32_t)(0x10 + i)) ok = 0;
    CHECK(ok, "data survives swap in/out with 4 RAM frames");
    CHECK(p->mm->swap_outs > 0 && p->mm->swap_ins > 0, "pages were really swapped");
    reap(p);
}
static void test_kernel(void)
{
    struct pcb_t *p = spawn(), *q = spawn(); int i; uint32_t v; int ok = 1; addr_t pa[3];
    CHECK(libkmem_malloc(p, 3 * 4096, 0) == 0, "kmalloc 3 pages");
    for (i = 0; i < 3; i++)
        CHECK(mm64_translate(p, 1, p->mm->kernel_symrgtbl[0].rg_start + i * 4096, &pa[i]) == 0, "translate kernel page");
    CHECK(pa[1] == pa[0] + 4096 && pa[2] == pa[1] + 4096, "kmalloc frames are physically contiguous");
    CHECK(__write_kernel_mem(p, 0, 0, 5000, 0x42) == 0, "kernel write");
    for (i = 0; i < 10; i++) liballoc(q, 4096, i);            /* RAM pressure */
    for (i = 0; i < 10; i++) libwrite(q, i, i, 0);
    for (i = 0; i < 3; i++) {
        addr_t again;
        mm64_translate(p, 1, p->mm->kernel_symrgtbl[0].rg_start + i * 4096, &again);
        if (again != pa[i]) ok = 0;
    }
    CHECK(ok, "kernel frames never evicted");
    { BYTE b = 0; CHECK(__read_kernel_mem(p, 0, 0, 5000, &b) == 0 && (unsigned char)b == 0x42, "kernel data intact"); }
    CHECK(libread(p, 0, 0, &v) != 0, "user read cannot reach kernel region");
    reap(p); reap(q);
}
static void test_kernel_reuse(void)
{
    struct pcb_t *p = spawn();
    addr_t base, last;
    uint32_t value = 0;
    CHECK(libkmem_malloc(p, 100, 0) == 0, "keep a live kernel page");
    CHECK(p->regs[0] == p->mm->kernel_symrgtbl[0].rg_start, "KMALLOC returns address");
    CHECK(libkmem_malloc(p, 4096, 1) == 0 && libfree(p, 1) == 0,
          "merge a freed page with the live page tail");
    CHECK(libkmem_malloc(p, 4096, 1) == 0 && p->regs[1] == p->regs[0] + 100,
          "reuse a partly mapped range when the adjacent frame is available");
    CHECK(libfree(p, 1) == 0, "release reused region");
    CHECK(liballoc(p, 16, 2) == 0 && libwrite(p, 42, 2, 0) == 0,
          "occupy the physical frame next to the live page");
    CHECK(libkmem_malloc(p, 4097, 1) == 0, "allocate around physical fragmentation");
    CHECK(mm64_translate(p, 1, p->regs[1], &base) == 0 &&
          mm64_translate(p, 1, p->regs[1] + 4096, &last) == 0 &&
          last == base + 4096, "entire reused or relocated region is contiguous");
    CHECK(libread(p, 2, 0, &value) == 0 && value == 42, "neighboring user frame intact");
    reap(p);
}

static void test_copy_dma(void)
{
    struct pcb_t *p = spawn(), *q = spawn(); int i; BYTE b; int ok = 1;
    CHECK(liballoc(p, 9000, 1) == 0 && libkmem_malloc(p, 9000, 2) == 0 && liballoc(p, 9000, 3) == 0, "setup");
    for (i = 0; i < 9000; i++) libwrite(p, (BYTE)(i * 7 + 1), 1, i);
    for (i = 0; i < 12; i++) liballoc(q, 4096, i);              /* evict while DMA runs */
    CHECK(libmem_dma_memcpy(p, 1, 2, 0, 9000) == 0, "dma_memcpy submitted");
    for (i = 0; i < 12; i++) libwrite(q, i, i, 0);              /* pressure during transfer */
    CHECK(libkmem_copy_to_user(p, 2, 3, 0, 9000) == 0, "copy_to_user");
    for (i = 0; i < 9000; i++) if (__read_user_mem(p, 0, 3, i, &b) != 0 || b != (BYTE)(i * 7 + 1)) { ok = 0; break; }
    CHECK(ok, "9000 B user->kernel(DMA)->user across 3 pages intact");
    CHECK(libkmem_copy_from_user(p, 1, 2, 0, 100) == 0, "copy_from_user");
    reap(p); reap(q);
}
static void test_exit_releases(void)
{
    size_t before = free_frames(&ram);
    struct pcb_t *p = spawn(); int i;
    for (i = 0; i < 3; i++) liballoc(p, 4096, i), libwrite(p, 1, i, 0);
    libkmem_malloc(p, 5000, 0);
    reap(p);
    CHECK(free_frames(&ram) == before, "all RAM frames returned at process exit (incl. kmalloc)");
}

/* ---- concurrency stress: many processes, RAM far smaller than the working set */
struct worker { struct pcb_t *p; int errors; int iters; };
static void *worker_fn(void *a)
{
    struct worker *w = a; int it, r; uint32_t v;
    for (it = 0; it < w->iters; it++)
        for (r = 0; r < 6; r++) {
            BYTE val = (BYTE)(it * 13 + r + w->p->pid);
            if (libwrite(w->p, val, r, (it * 37) % 4096) != 0) { w->errors++; continue; }
            if (libread(w->p, r, (it * 37) % 4096, &v) != 0 || (BYTE)v != val) w->errors++;
        }
    return NULL;
}
static int stress(unsigned frames, int nthreads, int iters)
{
    struct worker w[4]; pthread_t t[4]; int i, r, errors = 0;
    boot(frames);
    for (i = 0; i < nthreads; i++) {
        w[i].p = spawn(); w[i].errors = 0; w[i].iters = iters;
        for (r = 0; r < 6; r++) liballoc(w[i].p, 4096, r);
    }
    for (i = 0; i < nthreads; i++) pthread_create(&t[i], NULL, worker_fn, &w[i]);
    for (i = 0; i < nthreads; i++) { pthread_join(t[i], NULL); errors += w[i].errors; }
    return errors;
}

int main(int argc, char **argv)
{
    int runs = argc > 1 ? atoi(argv[1]) : 40, i, bad;
    boot(4); test_basic();
    boot(4); test_cpu_read();
    boot(4); test_swap();
    boot(24); test_kernel();
    boot(8); test_kernel_reuse();
    boot(48); test_copy_dma();
    boot(24); test_exit_releases();
    printf("functional checks: %d, failed: %d\n", checks, failed);
    for (int frames = 8; frames <= 16; frames += 4) {
        bad = 0;
        for (i = 0; i < runs; i++) if (stress(frames, 4, 200) != 0) bad++;
        printf("stress RAM=%2d frames, 4 threads, %d runs: %d runs with wrong data\n", frames, runs, bad);
        if (bad) failed++;
    }
    return failed ? 1 : 0;
}
