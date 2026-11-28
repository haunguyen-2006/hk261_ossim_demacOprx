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
#include <condition_variable>
#include <future>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

extern "C" {
#include "common.h"
#include "os-mm.h"
void sysbus_bind_os_mem(void* ptr, size_t size_bytes);
void sysbus_dma_submitted(void);
void sysbus_dma_finished(void);
}

// One worker owns the simulated DMA channel. Drain accepted transfers on shutdown.
class DmaChannel {
    std::mutex lock;
    std::condition_variable ready;
    std::queue<std::packaged_task<int()>> requests;
    bool stopping = false;
    std::thread worker;

    void run() {
        for (;;) {
            std::packaged_task<int()> request;
            {
                std::unique_lock<std::mutex> guard(lock);
                ready.wait(guard, [&] { return stopping || !requests.empty(); });
                if (requests.empty()) break;
                request = std::move(requests.front());
                requests.pop();
            }
            request();
        }
        rtl_dma_cleanup_simulation();
    }

public:
    DmaChannel() : worker(&DmaChannel::run, this) {}
    ~DmaChannel() {
        {
            std::lock_guard<std::mutex> guard(lock);
            stopping = true;
        }
        ready.notify_one();
        worker.join();
    }

    void submit(std::packaged_task<int()> request) {
        {
            std::lock_guard<std::mutex> guard(lock);
            requests.push(std::move(request));
            sysbus_dma_submitted();
        }
        ready.notify_one();
    }
};

static int submit_dma(struct pcb_t *caller, uint64_t src, uint64_t dst,
                      uint64_t length, std::future<int>* completion) {
    // Capture physical RAM, whose lifetime spans DMA, instead of retaining the PCB.
    void* storage = nullptr;
    size_t size = memory_bank_get_size();
    if (!size) {
        if (!caller || !caller->krnl || !caller->krnl->mram) return -1;
        auto* ram = caller->krnl->mram;
        if (!ram->storage || ram->maxsz <= 0) return -1;
        storage = ram->storage;
        size = static_cast<size_t>(ram->maxsz);
    }
    if (length > UINT32_MAX || src > size || length > size - src ||
        dst > size || length > size - dst) {
        fprintf(stderr, "DMA descriptor exceeds memory or transfer size\n");
        return -1;
    }

    // The RTL copies forward, so an overlapping destination above the
    // source would replace bytes that the next bus read still needs.
    if (dst > src && dst - src < length) return -1;

    try {
        static DmaChannel channel;
        std::packaged_task<int()> request([=] {
            sysbus_bind_os_mem(storage, size);
            int rc = dpi_rtl_dma_copy(src, dst, length);
            if (rc != 0) fprintf(stderr, "DMA transfer failed\n");
            sysbus_dma_finished();
            return rc;
        });
        if (completion) *completion = request.get_future();
        channel.submit(std::move(request));
    } catch (const std::exception& e) {
        fprintf(stderr, "Cannot submit DMA: %s\n", e.what());
        return -1;
    }
    return 0;
}

// Synchronous test entry point; the CPU uses do_dma to submit without waiting.
int dpi_dma_copy(struct pcb_t *caller, uint64_t src, uint64_t dst, uint64_t length) {
    std::future<int> completion;
    if (submit_dma(caller, src, dst, length, &completion) != 0) return -1;
    return completion.get();
}

extern "C" int do_dma(struct pcb_t *caller, uint64_t src, uint64_t dst, uint64_t length) {
    return submit_dma(caller, src, dst, length, nullptr);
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

    const size_t size = 1024 * 1024;
    if (memory_bank_init(size) == MEMORY_BANK_INVALID) return 1;
    auto* bank = static_cast<uint8_t*>(memory_bank_get_ptr(0));
    // Give the source and the surrounding bytes distinct values. Verify the
    // entire bank against a snapshot so an oversized final write is visible.
    for (size_t i = 0; i < size; ++i) bank[i] = static_cast<uint8_t>(i % 251);
    std::vector<uint8_t> expected(bank, bank + size);
    if (source <= size && length <= size - source &&
        destination <= size && length <= size - destination) {
        memmove(expected.data() + destination, expected.data() + source, length);
    }
    int result = dpi_dma_copy(nullptr, source, destination, length);
    if (result == 0 && memcmp(bank, expected.data(), size) != 0) {
        fprintf(stderr, "DMA data verification failed\n");
        result = -1;
    }
    if (result == 0) printf("DMA data verified\n");
    memory_bank_cleanup();
    return result == 0 ? 0 : 1;
}
#endif
