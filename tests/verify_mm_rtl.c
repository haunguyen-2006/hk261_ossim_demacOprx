/* Functional harness for the memory subsystem together with the REAL
 * Verilated DMA co-processor (no stub).
 *
 *   make verify && ./verify_mm_rtl
 *
 * The simulator executes instructions but never prints the bytes they read,
 * so this program calls the same library functions as the CPU (liballoc,
 * libkmem_malloc, libkmem_copy_*, libmem_dma_memcpy ...) and compares data.
 * Exit status is 0 only if every check passed. */
#include "rtl_common.h"

static int checks, failed;
#define OK(cond, msg) do { checks++; \
    if (cond) printf("[ OK ] %s\n", msg); \
    else { failed++; printf("[FAIL] %s (line %d)\n", msg, __LINE__); } } while (0)

static BYTE pattern(unsigned i, unsigned salt) { return (BYTE)(i * 7 + salt); }

/* ---- T1: user alloc / write / read-back ---------------------------------- */
static void t1_user(void)
{
    struct pcb_t *p = spawn();
    const int N = 10000, R = 1;
    int i, ok = 1;
    BYTE b = 0;
    uint32_t v = 0;
    int rc;

    printf("== T1: user alloc / write / read-back (64 frames RAM) ==\n");
    rc = liballoc(p, N, R);
    OK(rc == 0, "alloc 10000 B -> region 1");

    ok = 1;
    for (i = 0; i < N; i++)
        if (__write_user_mem(p, 0, R, i, pattern(i, 1)) != 0) { ok = 0; break; }
    OK(ok, "wrote 10000 bytes");

    ok = 1;
    for (i = 0; i < N; i++)
        if (__read_user_mem(p, 0, R, i, &b) != 0 || b != pattern(i, 1)) { ok = 0; break; }
    OK(ok, "read back 10000 bytes: all equal");

    OK(libread(p, R, N, &v) != 0, "read one byte past region end is rejected");

    (void)libfree(p, R);
    OK(libread(p, R, 0, &v) != 0, "free region, later access rejected");
    reap(p);
}

/* ---- T2: user/kernel isolation ------------------------------------------- */
static void t2_isolation(void)
{
    struct pcb_t *p = spawn();
    const int K = 2, SZ = 8192;
    int i, zero = 1;
    BYTE b = 0xff;
    uint32_t v = 0;
    addr_t pa, user_va, kern_va;

    printf("== T2: user/kernel isolation ==\n");
    OK(libkmem_malloc(p, SZ, K) == 0, "kmalloc 8192 B -> kernel region 2");
    kern_va = p->mm->kernel_symrgtbl[K].rg_start;

    OK(libread(p, K, 0, &v) != 0, "user read() on a kernel region id is rejected");

    for (i = 0; i < SZ; i++)
        if (__read_kernel_mem(p, 0, K, i, &b) != 0 || b != 0) { zero = 0; break; }
    OK(zero, "kernel memory is zero-filled");

    (void)liballoc(p, 100, 0);
    user_va = p->mm->symrgtbl[0].rg_start;
    OK(mm64_translate(p, 0, kern_va, &pa) != 0,
       "user-mode translation of a kernel virtual address is rejected");
    OK(mm64_translate(p, 1, user_va, &pa) != 0,
       "kernel-mode translation of a user virtual address is rejected");
    OK(kern_va >= PAGING64_KERNEL_BASE, "kernel region lives above KERNEL_BASE");
    reap(p);
}

/* ---- T3: kmalloc is physically contiguous -------------------------------- */
static void t3_contiguous(void)
{
    struct pcb_t *p = spawn();
    const int K = 3;
    addr_t pa[3] = {0, 0, 0};
    int i, ok = 1;

    printf("== T3: kmalloc is physically contiguous ==\n");
    OK(libkmem_malloc(p, 3 * 4096, K) == 0, "kmalloc 3 pages -> region 3");
    for (i = 0; i < 3; i++) {
        if (mm64_translate(p, 1, p->mm->kernel_symrgtbl[K].rg_start + (addr_t)i * 4096, &pa[i]) != 0)
            ok = 0;
        printf("  page %d -> physical 0x%llx\n", i, (unsigned long long)pa[i]);
    }
    OK(ok && pa[1] == pa[0] + 4096 && pa[2] == pa[1] + 4096,
       "the 3 pages map to consecutive physical frames");
    reap(p);
}

/* ---- T4: copy_from_user / copy_to_user ----------------------------------- */
static void t4_copy(void)
{
    struct pcb_t *p = spawn();
    const int N = 3000;
    int i, ok;
    BYTE b;

    printf("== T4: copy_from_user / copy_to_user ==\n");
    OK(liballoc(p, N, 4) == 0 && liballoc(p, N, 5) == 0 && libkmem_malloc(p, N, 6) == 0,
       "alloc user 4,5 and kernel 6 (3000 B each)");
    for (i = 0; i < N; i++) (void)__write_user_mem(p, 0, 4, i, pattern(i, 3));

    OK(libkmem_copy_from_user(p, 4, 6, 0, N) == 0, "copy_from_user(4 -> 6, 3000 B)");
    ok = 1;
    for (i = 0; i < N; i++)
        if (__read_kernel_mem(p, 0, 6, i, &b) != 0 || b != pattern(i, 3)) { ok = 0; break; }
    OK(ok, "kernel copy equals the user data");

    OK(libkmem_copy_to_user(p, 6, 5, 0, N) == 0, "copy_to_user(6 -> 5, 3000 B)");
    ok = 1;
    for (i = 0; i < N; i++)
        if (__read_user_mem(p, 0, 5, i, &b) != 0 || b != pattern(i, 3)) { ok = 0; break; }
    OK(ok, "user copy equals the original");

    OK(libkmem_copy_from_user(p, 4, 6, 0, N + 1) != 0, "copy larger than the region is rejected");
    reap(p);
}

/* ---- T5: asynchronous DMA through the Verilator RTL ---------------------- */
static void t5_dma(void)
{
    struct pcb_t *p = spawn();
    const int N = 9000;
    int i, ok;
    BYTE b;

    printf("== T5: asynchronous DMA through the Verilator RTL ==\n");
    OK(liballoc(p, N, 7) == 0 && libkmem_malloc(p, N, 8) == 0, "alloc user 7 / kernel 8 (9000 B)");
    for (i = 0; i < N; i++) (void)__write_user_mem(p, 0, 7, i, pattern(i, 11));

    OK(libmem_dma_memcpy(p, 7, 8, 0, N) == 0, "dma_memcpy submitted (returns before the copy ends)");
    dma_quiesce();                 /* wait for the RTL to finish, drop the pins */
    ok = 1;
    for (i = 0; i < N; i++)
        if (__read_kernel_mem(p, 0, 8, i, &b) != 0 || b != pattern(i, 11)) { ok = 0; break; }
    OK(ok, "after completion the destination equals the source (9000 B, 3 pages)");

    OK(libmem_dma_memcpy(p, 7, 8, 0, N + 1) != 0, "DMA descriptor outside the region is rejected");
    reap(p);
}

/* ---- T6: page replacement, RAM = 2 frames -------------------------------- */
static void t6_swap(void)
{
    struct pcb_t *p = spawn();
    const int PAGES = 6;
    int i, ok = 1;
    uint32_t v;

    printf("== T6: page replacement, RAM = 2 frames ==\n");
    ok = 1;
    for (i = 0; i < PAGES; i++) if (liballoc(p, 4096, i) != 0) ok = 0;
    OK(ok, "alloc 6 pages (only 2 fit in RAM)");

    for (i = 0; i < PAGES; i++) (void)libwrite(p, (BYTE)(0x40 + i), i, 17);
    printf("  after writing 6 pages: faults=%llu swap-out=%llu swap-in=%llu\n",
           (unsigned long long)p->mm->page_faults, (unsigned long long)p->mm->swap_outs,
           (unsigned long long)p->mm->swap_ins);

    ok = 1;
    for (i = 0; i < PAGES; i++)
        if (libread(p, i, 17, &v) != 0 || (BYTE)v != (BYTE)(0x40 + i)) ok = 0;
    OK(ok, "all 6 pages read back correctly after being swapped out and in");
    printf("  final: faults=%llu swap-out=%llu swap-in=%llu\n",
           (unsigned long long)p->mm->page_faults, (unsigned long long)p->mm->swap_outs,
           (unsigned long long)p->mm->swap_ins);
    OK(p->mm->swap_outs > 0 && p->mm->swap_ins > 0, "both swap-out and swap-in happened");
    mm_print_stats(p->mm, "T6");
    reap(p);
}

/* ---- T7: sparse multi-level page-table storage (informative, no checks) -- */
static void t7_sparse(void)
{
    struct pcb_t *p = spawn();

    printf("== T7: multi-level page-table storage (sparse) ==\n");
    printf("  empty address space : %llu B (PGD only)\n", (unsigned long long)p->mm->page_table_bytes);
    (void)liballoc(p, 100, 0);
    printf("  after alloc 100 B : %llu B\n", (unsigned long long)p->mm->page_table_bytes);
    (void)liballoc(p, 40UL * 1024 * 1024, 1);
    printf("  after alloc 40 MiB more : %llu B\n", (unsigned long long)p->mm->page_table_bytes);
    printf("  flat table for 2^45 pages: %llu TiB\n", (1ULL << 45) * 8 >> 40);
    reap(p);
}

int main(void)
{
    if (rtl_dma_init_simulation() != 0) {
        fprintf(stderr, "cannot initialise the RTL simulation\n");
        return 2;
    }
    boot(64); t1_user();
    boot(64); t2_isolation();
    boot(64); t3_contiguous();
    boot(64); t4_copy();
    boot(64); t5_dma();
    boot(2);  t6_swap();
    boot(64); t7_sparse();
    printf("%d checks, %d failed\n", checks, failed);
    return failed ? 1 : 0;
}
