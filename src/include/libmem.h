#ifndef LIBMEM_H
#define LIBMEM_H

#include "common.h"

#define SYSMEM_MAP_OP 1
#define SYSMEM_INC_OP 2
#define SYSMEM_SWP_OP 3
#define SYSMEM_IO_READ 4
#define SYSMEM_IO_WRITE 5

int liballoc(struct pcb_t *proc, addr_t size, uint32_t reg_index);
int libfree(struct pcb_t *proc, uint32_t reg_index);
int libread(struct pcb_t *proc, uint32_t source, addr_t offset, uint32_t *destination);
int libwrite(struct pcb_t *proc, BYTE data, uint32_t destination, addr_t offset);
int libkmem_malloc(struct pcb_t *caller, addr_t size, uint32_t reg_index);
int libkmem_copy_from_user(struct pcb_t *caller, uint32_t source, uint32_t destination,
                           uint32_t offset, uint32_t size);
int libkmem_copy_to_user(struct pcb_t *caller, uint32_t source, uint32_t destination,
                         uint32_t offset, uint32_t size);
int __read_kernel_mem(struct pcb_t *caller, int vmaid, int rgid,
                      addr_t offset, BYTE *data);
int __write_kernel_mem(struct pcb_t *caller, int vmaid, int rgid,
                       addr_t offset, BYTE value);
int __read_user_mem(struct pcb_t *caller, int vmaid, int rgid,
                    addr_t offset, BYTE *data);
int __write_user_mem(struct pcb_t *caller, int vmaid, int rgid,
                     addr_t offset, BYTE value);
int libmem_dma_memcpy(struct pcb_t *caller, uint32_t src, uint32_t dst,
                      uint32_t offset, uint32_t size);
int free_pcb_memph(struct pcb_t *caller);
/* Wait for every submitted DMA transfer and release the frame pins taken for them. */
void dma_quiesce(void);
/* Return every kernel (kmalloc) region still owned by the process. */
int libkmem_release_all(struct pcb_t *caller);

#endif /* LIBMEM_H */
