/* Multi-thread stress test of the memory subsystem with the REAL Verilated
 * DMA engine.  Several processes (one thread each) share a RAM that is much
 * smaller than their working set while they
 *   - write/read user pages (constant swapping), and
 *   - run  user --DMA--> kernel --copy_to_user--> user  and check the data.
 * "Wrong data" means a byte that differs from what was written; a kmalloc that
 * fails because no run of contiguous frames is free is NOT an error (kernel
 * frames are never swapped) and is only counted.
 *
 *   make race, then run ./race_mm_rtl [runs_per_RAM_size]   (default 100)
 * Exit status is 0 only if no run returned wrong data. */
#include "rtl_common.h"

#define NTHREADS 4
#define USER_PAGES 3
#define BUF 2000
#define ITERS 40

struct worker {
    struct pcb_t *p;
    int wrong;        /* iterations with wrong data   */
    int kfail;        /* kmalloc refused (pressure)    */
    int dma_done;     /* verified DMA round trips      */
};

static void *worker_fn(void *a)
{
    struct worker *w = a;
    struct pcb_t *p = w->p;
    int it, i, r;
    uint32_t v;
    BYTE b;

    for (it = 0; it < ITERS; it++) {
        BYTE salt = (BYTE)(it * 13 + p->pid);

        /* 1. paging pressure: touch every page of the big region */
        for (r = 0; r < USER_PAGES; r++) {
            BYTE val = (BYTE)(salt + r);
            if (libwrite(p, val, r, (it * 37) % 4096) != 0) { w->wrong++; continue; }
            if (libread(p, r, (it * 37) % 4096, &v) != 0 || (BYTE)v != val) w->wrong++;
        }

        /* 2. user -> DMA -> kernel -> copy_to_user -> user */
        if (libkmem_malloc(p, BUF, 20) != 0) { w->kfail++; continue; }
        for (i = 0; i < BUF; i++) (void)__write_user_mem(p, 0, 10, i, (BYTE)(salt + i));
        if (libmem_dma_memcpy(p, 10, 20, 0, BUF) != 0) { w->wrong++; (void)libfree(p, 20); continue; }
        for (r = 0; r < USER_PAGES; r++)                 /* evictions while the RTL runs */
            (void)libwrite(p, (BYTE)r, r, 100);
        if (libkmem_copy_to_user(p, 20, 11, 0, BUF) != 0) w->wrong++;
        for (i = 0; i < BUF; i++)
            if (__read_user_mem(p, 0, 11, i, &b) != 0 || b != (BYTE)(salt + i)) { w->wrong++; break; }
        w->dma_done++;
        (void)libfree(p, 20);
    }
    return NULL;
}

/* One run: returns the number of wrong-data events and adds the kmalloc-refused
 * and verified-DMA counters to kf and ok. */
static int one_run(unsigned frames, long *kf, long *ok)
{
    struct worker w[NTHREADS];
    pthread_t t[NTHREADS];
    int i, r, wrong = 0;

    boot(frames);
    for (i = 0; i < NTHREADS; i++) {
        memset(&w[i], 0, sizeof w[i]);
        w[i].p = spawn();
        for (r = 0; r < USER_PAGES; r++) (void)liballoc(w[i].p, 4096, r);
        (void)liballoc(w[i].p, BUF, 10);
        (void)liballoc(w[i].p, BUF, 11);
    }
    for (i = 0; i < NTHREADS; i++) pthread_create(&t[i], NULL, worker_fn, &w[i]);
    for (i = 0; i < NTHREADS; i++) pthread_join(t[i], NULL);
    dma_quiesce();
    for (i = 0; i < NTHREADS; i++) {
        wrong += w[i].wrong;
        *kf += w[i].kfail;
        *ok += w[i].dma_done;
        reap(w[i].p);
    }
    return wrong;
}

int main(int argc, char **argv)
{
    static const unsigned sizes[] = {8, 10, 12, 16, 64};
    int runs = argc > 1 ? atoi(argv[1]) : 100;
    int s, i, bad_total = 0;

    if (runs <= 0) runs = 100;
    if (rtl_dma_init_simulation() != 0) {
        fprintf(stderr, "cannot initialise the RTL simulation\n");
        return 2;
    }
    for (s = 0; s < (int)(sizeof sizes / sizeof sizes[0]); s++) {
        int bad = 0;
        long kf = 0, ok = 0;
        for (i = 0; i < runs; i++)
            if (one_run(sizes[s], &kf, &ok) != 0) bad++;
        printf("RAM=%2u frames, %d threads, %d runs: %d runs with wrong data; "
               "%ld DMA round trips verified, %ld kmalloc refused (pressure)\n",
               sizes[s], NTHREADS, runs, bad, ok, kf);
        bad_total += bad;
    }
    return bad_total ? 1 : 0;
}
