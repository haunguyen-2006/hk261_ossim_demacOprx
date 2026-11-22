/*
 * Copyright (C) 2026 pdnguyen of HCMC University of Technology VNU-HCM
 *
 * demacOprx release
 * Source Code License Grant: The authors hereby grant to Licensee
 * personal permission to use and modify the Licensed Source Code
 * for the sole purpose of studying while attending the course CO2018.
 *
 * DMA C Testbench 
 */

/**
 * Build modes:
 *   DMA_MAIN=1 - Build as standalone executable with main()
 *   DMA_MAIN=0 - Build as library module with do_dma()
 */
   
#ifndef DMA_MAIN
#define DMA_MAIN 0
#endif

#include "sysbus.h"
#include "dpi_rtl.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <cstdbool>
#include <thread>
#include <atomic>

// Generated DPI functions from RTL
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vdma_top.h"
#include "Vdma_top__Dpi.h"  

extern "C" {
#include "common.h"
#include "os-mm.h"
void sysbus_bind_os_mem(void* ptr, size_t size_bytes);
void sysbus_dma_reset_done(void);
void sysbus_dma_wait_done(void);
}

// RTL Direct Test - Drive Verilator RTL directly
extern "C" int dpi_rtl_dma_copy(uint64_t src_offset, uint64_t dst_offset, uint64_t length);
extern "C" int dpi_rtl_dma_is_available(void);

static void print_preview_bytes(const char* label, const uint8_t* ptr, size_t avail) {
    uint8_t b[8] = {0};
    size_t n = avail < 8 ? avail : 8;
    if (ptr && n > 0) {
        memcpy(b, ptr, n);
    }
    printf("  %s[0] = 0x%02x, %s[1] = 0x%02x\n"
           "  %s[2] = 0x%02x, %s[3] = 0x%02x\n"
           "  %s[4] = 0x%02x, %s[5] = 0x%02x\n"
           "  %s[6] = 0x%02x, %s[7] = 0x%02x\n",
           label, b[0], label, b[1],
           label, b[2], label, b[3],
           label, b[4], label, b[5],
           label, b[6], label, b[7]);
}

/*
 * dpi_dma_copy - perform DMA copy via DPI
 * src_offset: source memory offset
 * dst_offset: destination memory offset
 * length: number of bytes to copy
 */
int dpi_dma_copy(struct pcb_t *caller, uint64_t src_offset, uint64_t dst_offset, uint64_t length) {
    void *src = NULL;
    void *dst = NULL;
    size_t total_size = 0;

    if (memory_bank_is_available()) {
        printf("dma_testbench modeo with dpi_dma_copy from memory bank\n");
        total_size = memory_bank_get_size();
        if (src_offset > total_size || length > total_size - src_offset ||
            dst_offset > total_size || length > total_size - dst_offset) {
            printf("dpi_dma_copy: offset/length out of memory bank bounds (size=%zu)\n", total_size);
            return -1;
        }
        src = memory_bank_get_ptr(src_offset);
        dst = memory_bank_get_ptr(dst_offset);

        if (src && length > 0) {
            uint8_t* psrc = (uint8_t*)src;
            uint64_t pattern_length = (length <= 255) ? length : 255;
            for (uint64_t i = 0; i < length; i++) {
                // Pattern cycles through 0x01 to min(length, 255)
                psrc[i] = (uint8_t)((i % pattern_length) + 1);
            }
        }
    } else {
        if (!caller || !caller->krnl || !caller->krnl->mram || !caller->krnl->mram->storage) {
            printf("dpi_dma_copy: invalid OS kernel mram context\n");
            return -1;
        }
        struct memphy_struct *mram = caller->krnl->mram;
        if (mram->maxsz <= 0) {
            printf("dpi_dma_copy: invalid OS mram size (%d)\n", mram->maxsz);
            return -1;
        }
        total_size = (size_t)mram->maxsz;
        if (src_offset > total_size || length > total_size - src_offset ||
            dst_offset > total_size || length > total_size - dst_offset) {
            printf("dpi_dma_copy: offset/length out of OS mram bounds (size=%zu)\n", total_size);
            return -1;
        }

        printf("dma_testbench mode with OS memory address\n");
        sysbus_bind_os_mem(mram->storage, total_size);
        src = (uint8_t*)mram->storage + src_offset;
        dst = (uint8_t*)mram->storage + dst_offset;
    }

    if (!src || !dst) {
        printf("dpi_dma_copy: failed to resolve src/dst pointers\n");
        return -1;
    }

    printf("dpi_dma_copy: src=%llu, dst=%llu, len=%llu\n",
           (unsigned long long)src_offset,
           (unsigned long long)dst_offset,
           (unsigned long long)length);

    size_t src_avail = total_size - (size_t)src_offset;
    size_t dst_avail = total_size - (size_t)dst_offset;

    printf("Before copy:\n");
    print_preview_bytes("src", (const uint8_t*)src, src_avail);
    print_preview_bytes("dst", (const uint8_t*)dst, dst_avail);

    printf("\nCalling RTL DMA...\n");

    sysbus_dma_reset_done();

    // Call the RTL DMA function directly with provided parameters
    int result = dpi_rtl_dma_copy(src_offset, dst_offset, length);
    if (result == 0) {
        // Ensure dma_done_callback() has signaled completion
        sysbus_dma_wait_done();
        if (length > 0 && memcmp(src, dst, (size_t)length) != 0) {
            printf("dpi_dma_copy: verification mismatch between src and dst\n");
            result = -1;
        }
    }

    printf("\nAfter copy:\n");
    print_preview_bytes("src", (const uint8_t*)src, src_avail);
    print_preview_bytes("dst", (const uint8_t*)dst, dst_avail);

    return result;
}

/*
 * do_dma - perform DMA function
 * source: source memory
 * destination: destination memory
 * length: number of bytes to copy
 */
extern "C" int do_dma(struct pcb_t *caller, uint64_t source, uint64_t destination, uint64_t length) {
    std::atomic<int> test_errors{0};

    /* Perform asynchronous DMA copy on a co-processor worker thread */
    std::thread dma_thread([&]() {
        int rc = dpi_dma_copy(caller, source, destination, length);
        if (rc != 0) {
            test_errors.store(rc);
        }
    });

    dma_thread.join();

    return test_errors.load();
}

#if DMA_MAIN == 1
/* main function for independent standalone dma_testbench build
 * [Usage]: ./dma_testbench [source_offset] [destination_offset] [length]
 * source: source memory offset
 * destination: destination memory offset
 * length: number of bytes to copy
 */
int main(int argc, char** argv) {
    // Default test parameters
    uint64_t source = 0x1000;
    uint64_t destination = 0x2000;
    uint64_t length = 512;

    /*
     *  Only accept command line arguments if provided
     *  [Usage]: ./dma_testbench [source_offset] [destination_offset] [length]
     */
    if (argc >= 4) {
        source = strtoull(argv[1], NULL, 0);
        destination = strtoull(argv[2], NULL, 0);
        length = strtoull(argv[3], NULL, 0);
    }
    
    printf("Running dma_testbench source=0x%llx, destination=0x%llx, length=%llu\n",
           (unsigned long long)source, (unsigned long long)destination, (unsigned long long)length);

    /*
     * Initialize the system memory bank
     * This is necessary to independent standalone dma_testbench build .
     */
    memory_bank_init(1024 * 1024);

    /* Initialize the internal Verilator RTL simulation
     * This is necessary to ensure that the RTL simulation is ready for DPI calls.
     */
    if (rtl_dma_init_simulation() != 0) {
        printf("Cannot initialize RTL simulation\n");
        return 1;
    }

    /*
    * Create process control block for the caller
    * Properly initialize all required fields
    */
    struct pcb_t *caller = (struct pcb_t *)calloc(1, sizeof(struct pcb_t));
    caller->krnl = (struct krnl_t *)calloc(1, sizeof(struct krnl_t));
    caller->krnl->mm = (struct mm_struct *)calloc(1, sizeof(struct mm_struct));
    caller->krnl->mram = (struct memphy_struct *)calloc(1, sizeof(struct memphy_struct));
    caller->krnl->active_mswp = (struct memphy_struct *)calloc(1, sizeof(struct memphy_struct));
    caller->mm = caller->krnl->mm;
    caller->pid = 0;  // Set a default PID

    int result = do_dma(caller, source, destination, length);

    // Cleanup
    rtl_dma_cleanup_simulation();
    memory_bank_cleanup();
    free(caller->krnl->active_mswp);
    free(caller->krnl->mram);
    free(caller->krnl->mm);
    free(caller->krnl);
    free(caller);

    return result;
}
#endif
