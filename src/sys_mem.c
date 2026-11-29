/*
 * Copyright (C) 2026 pdnguyen of HCMC University of Technology VNU-HCM
 */

/* Caitoa release
 * Source Code License Grant: The authors hereby grant to Licensee
 * personal permission to use and modify the Licensed Source Code
 * for the sole purpose of studying while attending the course CO2018.
 */

#include "os-mm.h"
#include "syscall.h"
#include "libmem.h"
#include "queue.h"
#include <stdlib.h>

#ifdef MM64
#include "mm64.h"
#else
#include "mm.h"
#endif

/* Syscall chỉ nhận pid từ user space, nên phải tra lại PCB thật
 * trong running_list của kernel (tiến trình đang chạy nằm ở đây). */
static struct pcb_t *find_proc_by_pid(struct krnl_t *krnl, uint32_t pid)
{
   if (krnl == NULL || krnl->running_list == NULL)
      return NULL;

   for (int i = 0; i < krnl->running_list->size; i++) {
      struct pcb_t *p = krnl->running_list->proc[i];
      if (p != NULL && p->pid == pid)
         return p;
   }
   return NULL;
}

/* a1 = mã thao tác (SYSMEM_*), a2/a3 = tham số tùy thao tác */
int __sys_memmap(struct krnl_t *krnl, uint32_t pid, struct sc_regs* regs)
{
   int memop = regs->a1;
   BYTE value;

   /* Không còn malloc PCB giả: dùng đúng PCB của process gọi syscall */
   struct pcb_t *caller = find_proc_by_pid(krnl, pid);
   if (caller == NULL) {
      printf("sys_memmap: pid %u not found in running list\n", pid);
      return -1;
   }

   switch (memop) {
   case SYSMEM_MAP_OP:
            /* a2 = địa chỉ bắt đầu, a3 = số trang cần map */
            vmap_pgd_memset(caller, regs->a2, regs->a3);
            break;
   case SYSMEM_INC_OP:
            /* a2 = vmaid, a3 = số byte cần tăng (sbrk) */
            return inc_vma_limit(caller, regs->a2, regs->a3);
   case SYSMEM_SWP_OP:
            /* a2 = frame cần đẩy ra, a3 = frame đích bên SWAP */
            return __mm_swap_page(caller, regs->a2, regs->a3);
   case SYSMEM_IO_READ:
            /* Đọc 1 byte RAM tại a2, trả về cho user qua a3 */
            MEMPHY_read(krnl->mram, regs->a2, &value);
            regs->a3 = value;
            break;
   case SYSMEM_IO_WRITE:
            /* Ghi byte a3 vào RAM tại địa chỉ a2 */
            MEMPHY_write(krnl->mram, regs->a2, regs->a3);
            break;
   default:
            printf("Memop code: %d\n", memop);
            break;
   }

   return 0;
}
