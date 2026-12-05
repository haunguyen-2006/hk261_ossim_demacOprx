/* Software stand-in for the Verilator DMA channel, used ONLY to test the
 * memory subsystem on machines without Verilator.  Same contract as
 * do_dma(): returns immediately, copies asynchronously, signals through the
 * sysbus submit/finish counters. */
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "common.h"
#include "os-mm.h"
#include "sysbus.h"
void sysbus_dma_submitted(void);
void sysbus_dma_finished(void);
int rtl_dma_init_simulation(void) { return 0; }
struct job { unsigned char *s, *d; size_t n; };
static void *worker(void *a) {
    struct job *j = a;
    usleep(200);                       /* make the transfer visibly asynchronous */
    memmove(j->d, j->s, j->n);
    free(j);
    sysbus_dma_finished();
    return NULL;
}
int do_dma(struct pcb_t *c, uint64_t src, uint64_t dst, uint64_t len) {
    struct job *j = malloc(sizeof *j);
    pthread_t t;
    j->s = (unsigned char *)c->krnl->mram->storage + src;
    j->d = (unsigned char *)c->krnl->mram->storage + dst;
    j->n = len;
    sysbus_dma_submitted();
    pthread_create(&t, NULL, worker, j);
    pthread_detach(t);
    return 0;
}
