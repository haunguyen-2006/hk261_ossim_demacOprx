#!/bin/sh
# Build and run the memory regression harness without Verilator (DMA stub).
set -e
cd "$(dirname "$0")/.."
mkdir -p obj
[ -f src/syscalltbl.lst ] || sh src/syscalltbl.sh src/syscall.tbl src/syscalltbl.lst
O=""
for f in cpu mem loader queue sched timer mm-vm mm64 mm mm-memphy libstd libmem syscall sys_mem sys_listsyscall sysbus; do
  gcc -std=gnu11 -Iinclude -g -c src/$f.c -o obj/t_$f.o; O="$O obj/t_$f.o"; done
gcc -std=gnu11 -Iinclude -g -c tests/dma_stub.c -o obj/t_stub.o
gcc -std=gnu11 -Iinclude -g -c tests/verify_mm.c -o obj/t_verify.o
gcc -g $O obj/t_stub.o obj/t_verify.o -o verify_mm -lpthread
./verify_mm "${1:-40}"
