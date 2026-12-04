/* Memory system-call entry: resolve the caller by PID inside the kernel. */
#include "os-mm.h"
#include "syscall.h"
#include "libmem.h"
#include "queue.h"
#include "mm64.h"
#include <stdio.h>
#include <stdint.h>

static struct pcb_t *find_proc_by_pid(struct krnl_t *krnl, uint32_t pid)
{
    int i;
    if (krnl == NULL || krnl->running_list == NULL)
        return NULL;
    for (i = 0; i < krnl->running_list->size; ++i) {
        struct pcb_t *proc = krnl->running_list->proc[i];
        if (proc != NULL && proc->pid == pid)
            return proc;
    }
    return NULL;
}

int __sys_memmap(struct krnl_t *krnl, uint32_t pid, struct sc_regs *regs)
{
    struct pcb_t *caller;
    addr_t address;
    addr_t value;
    BYTE byte_value;
    int rc;

    if (krnl == NULL || regs == NULL)
        return -1;
    caller = find_proc_by_pid(krnl, pid);
    if (caller == NULL) {
        fprintf(stderr, "sys_memmap: PID %u is not currently running\n", pid);
        return -1;
    }

    switch ((int)regs->a1) {
    case SYSMEM_MAP_OP:
        if (regs->a3 > INT32_MAX)
            return -1;
        return vmap_pgd_memset(caller, (addr_t)regs->a2, (int)regs->a3);

    case SYSMEM_INC_OP:
        return inc_vma_limit(caller, (int)regs->a2, (addr_t)regs->a3);

    case SYSMEM_SWP_OP:
        return __mm_swap_page(caller, (addr_t)regs->a2, (addr_t)regs->a3);

    case SYSMEM_IO_READ:
        address = (addr_t)regs->a2;
        rc = MEMPHY_read(krnl->mram, address, &byte_value);
        if (rc != 0)
            return rc;
        regs->a3 = (arg_t)(unsigned char)byte_value;
        return 0;

    case SYSMEM_IO_WRITE:
        address = (addr_t)regs->a2;
        value = (addr_t)regs->a3;
        if (value > 0xffU)
            return -1;
        byte_value = (BYTE)(unsigned char)value;
        return MEMPHY_write(krnl->mram, address, byte_value);

    default:
        fprintf(stderr, "sys_memmap: unsupported operation %d\n", (int)regs->a1);
        return -1;
    }
}
