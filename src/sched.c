/*
 * Copyright (C) 2026 pdnguyen of HCMC University of Technology VNU-HCM
 */

/* LamiaAtrium release
 * Source Code License Grant: The authors hereby grant to Licensee
 * personal permission to use and modify the Licensed Source Code
 * for the sole purpose of studying while attending the course CO2018.
 */

#include "queue.h"
#include "sched.h"
#include <pthread.h>

#include <stdlib.h>
#include <stdio.h>
static struct queue_t ready_queue;
static struct queue_t run_queue;
static pthread_mutex_t queue_lock;

static struct queue_t running_list;
#ifdef MLQ_SCHED
static struct queue_t mlq_ready_queue[MAX_PRIO];
static int slot[MAX_PRIO];
#endif

/* Return 1 if no process is waiting in any ready queue, 0 otherwise. */
int queue_empty(void) {
	int result = 1;

	pthread_mutex_lock(&queue_lock);
#ifdef MLQ_SCHED
	for (unsigned long prio = 0; prio < MAX_PRIO; prio++) {
		if (!empty(&mlq_ready_queue[prio])) {
			result = 0;
			break;
		}
	}
#endif
	if (result)
		result = (empty(&ready_queue) && empty(&run_queue));
	pthread_mutex_unlock(&queue_lock);
	return result;
}

void init_scheduler(void) {
#ifdef MLQ_SCHED
    int i ;

	for (i = 0; i < MAX_PRIO; i ++) {
		mlq_ready_queue[i].size = 0;
		slot[i] = MAX_PRIO - i;
	}
#endif
	ready_queue.size = 0;
	run_queue.size = 0;
	running_list.size = 0;
	pthread_mutex_init(&queue_lock, NULL);
}

void finish_scheduler(void) {
	pthread_mutex_destroy(&queue_lock);
}

/* Called when a process has finished: remove it from running_list so that
 * no dangling pointer is left behind (os.c calls it right before free(proc)). */
void finish_proc(struct pcb_t * proc) {
	pthread_mutex_lock(&queue_lock);
	purgequeue(&running_list, proc);
	pthread_mutex_unlock(&queue_lock);
}

struct pcb_t * sched_find_running(uint32_t pid) {
	struct pcb_t * found = NULL;
	pthread_mutex_lock(&queue_lock);
	for (int i = 0; i < running_list.size; i++) {
		if (running_list.proc[i] != NULL && running_list.proc[i]->pid == pid) {
			found = running_list.proc[i];
			break;
		}
	}
	pthread_mutex_unlock(&queue_lock);
	return found;
}

#ifdef MLQ_SCHED
/*
 *  MLQ policy:
 *  - every get_proc() scans the queues from priority 0 (highest) downward;
 *  - the first non-empty queue that still has slot left gives its head process
 *    (FIFO inside a queue) and loses one slot;
 *  - if every non-empty queue has used up its slot, a new round starts:
 *    all slots are refilled to MAX_PRIO - prio.
 */
struct pcb_t * get_mlq_proc(void) {
	struct pcb_t * proc = NULL;
	int i, any_waiting;

	pthread_mutex_lock(&queue_lock);

	for (int round = 0; round < 2 && proc == NULL; round++) {
		any_waiting = 0;
		for (i = 0; i < MAX_PRIO; i++) {
			if (empty(&mlq_ready_queue[i]))
				continue;
			any_waiting = 1;
			if (slot[i] > 0) {
				proc = dequeue(&mlq_ready_queue[i]);
				slot[i]--;
				break;
			}
		}
		if (proc == NULL) {
			if (!any_waiting)
				break;                          /* nothing to schedule */
			for (i = 0; i < MAX_PRIO; i++)          /* start a new round */
				slot[i] = MAX_PRIO - i;
		}
	}

	if (proc != NULL)
		enqueue(&running_list, proc);           /* it is running now */

	pthread_mutex_unlock(&queue_lock);
	return proc;
}

void put_mlq_proc(struct pcb_t * proc) {
	pthread_mutex_lock(&queue_lock);
	proc->krnl->ready_queue = &ready_queue;
	proc->krnl->mlq_ready_queue = mlq_ready_queue;
	proc->krnl->running_list = &running_list;
	purgequeue(&running_list, proc);                /* no longer running */
	enqueue(&mlq_ready_queue[proc->prio < MAX_PRIO ? proc->prio : MAX_PRIO - 1], proc);
	pthread_mutex_unlock(&queue_lock);
}

void add_mlq_proc(struct pcb_t * proc) {
	pthread_mutex_lock(&queue_lock);
	proc->krnl->ready_queue = &ready_queue;
	proc->krnl->mlq_ready_queue = mlq_ready_queue;
	proc->krnl->running_list = &running_list;
	enqueue(&mlq_ready_queue[proc->prio < MAX_PRIO ? proc->prio : MAX_PRIO - 1], proc);
	pthread_mutex_unlock(&queue_lock);
}

struct pcb_t * get_proc(void) {
	return get_mlq_proc();
}

void put_proc(struct pcb_t * proc) {
	return put_mlq_proc(proc);
}

void add_proc(struct pcb_t * proc) {
	return add_mlq_proc(proc);
}
#endif