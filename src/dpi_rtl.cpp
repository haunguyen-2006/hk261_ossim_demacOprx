/*
 * Copyright (C) 2026 pdnguyen of HCMC University of Technology VNU-HCM
 *
 * demacOprx release
 * Source Code License Grant: The authors hereby grant to Licensee
 * personal permission to use and modify the Licensed Source Code
 * for the sole purpose of studying while attending the course CO2018.
 *
 * DPI RTL C++ interface to  DMA RTL
 */

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vdma_top.h"
#include "sysbus.h"
#include "dpi_rtl.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <mutex>

extern "C" void sysbus_set_dma_window(int active, uint64_t destination, uint64_t length);

// DMA RTL simulation structures
static Vdma_top* top = nullptr;
static VerilatedContext* context = nullptr;
static VerilatedVcdC* tracer = nullptr;

static bool is_tracing = false;
static uint64_t sim_time = 0;
static std::mutex g_rtl_mutex;

static int rtl_dma_init_unlocked(void) {
    if (top && context) return 0;

    context = new VerilatedContext;
    const char* args[] = {"dma_top"};
    context->commandArgs(0, args);
    top = new Vdma_top(context, "dma_top");

    tracer = new VerilatedVcdC;
    context->traceEverOn(true);
    top->trace(tracer, 99);
    tracer->open("rtl_trace.vcd");
    is_tracing = true;
    sim_time = 0;

    printf("Initialized dma_rtl simulation\n");
    return 0;
}

/**
 * rtl_dma_init_simulation - Initialize the RTL simulation for DMA
 */
extern "C" int rtl_dma_init_simulation(void) {
    std::lock_guard<std::mutex> lock(g_rtl_mutex);
    return rtl_dma_init_unlocked();
}

/**
 * rtl_dma_cleanup_simulation - Cleanup the RTL simulation for DMA
 */
extern "C" void rtl_dma_cleanup_simulation(void) {
    std::lock_guard<std::mutex> lock(g_rtl_mutex);
    if (tracer) {
        tracer->close();
        delete tracer;
        tracer = nullptr;
    }
    if (top) {
        delete top;
        top = nullptr;
    }
    if (context) {
        delete context;
        context = nullptr;
    }
    is_tracing = false;
    sim_time = 0;
    printf("Clean up dma_rtl simulation\n");
}

/**
 * rtl_dma_copy - Execute DMA copy using Verilator RTL
 * source: source memory offset
 * destination: destination memory offset
 * length: number of bytes to copy
 */
extern "C" int dpi_rtl_dma_copy(uint64_t source, uint64_t destination, uint64_t length) {
    std::lock_guard<std::mutex> lock(g_rtl_mutex);

    if (!top) {
        if (rtl_dma_init_unlocked() != 0 || !top) {
            printf("Cannot perform DMA copy: RTL simulation not initialized\n");
            return -1;
        }
    }

    if (length > UINT32_MAX) return -1;
    sysbus_set_dma_window(1, destination, length);

    // Reset
    top->clk = 0;
    top->rst_n = 0;
    top->desc_valid = 0;
    top->ch_enable = 0;
    top->ch_pause = 0;
    top->eval();
    top->clk ^= 1;
    top->eval();

    top->rst_n = 1;
    top->clk ^= 1;
    top->eval();
    top->clk ^= 1;
    top->eval();

    // Set descriptor
    top->desc_valid = 1;
    top->desc_data_0 = source;
    top->desc_data_1 = destination;
    top->desc_data_2 = length;
    top->desc_data_3 = 0;

    top->ch_enable = 1;
    top->ch_pause = 0;

    // Run simulation (scale timeout with transfer length)
    uint64_t cycle = 0;
    uint64_t max_cycles = 100000ULL + length * 20ULL;

    while (cycle < max_cycles && !top->ch_done) {
        top->clk ^= 1;
        top->eval();

        if (is_tracing) {
            tracer->dump(sim_time);
            sim_time += 10;
        }

        cycle++;
    }

    const bool completed = top->ch_done && !top->ch_error && top->ch_bytes_transferred == length;

    // On completion, Keep clocking (1 full cycle) with ch_enable still asserted
    // so dma_done_callback() triggers on the next rising edge.
    for (int i = 0; i < 2; i++) {
        top->clk ^= 1;
        top->eval();
        if (is_tracing) {
            tracer->dump(sim_time);
            sim_time += 10;
        }
    }

    top->desc_valid = 0;
    top->ch_enable = 0;
    top->ch_pause = 0;

    // Return state machine to IDLE cleanly
    for (int i = 0; i < 2; i++) {
        top->clk ^= 1;
        top->eval();
        if (is_tracing) {
            tracer->dump(sim_time);
            sim_time += 10;
        }
    }

    sysbus_set_dma_window(0, 0, 0);
    return completed ? 0 : -1;
}


/**
 * dpi_rtl_dma_is_available - Check if RTL DMA is available
 */
extern "C" int dpi_rtl_dma_is_available(void) {
    std::lock_guard<std::mutex> lock(g_rtl_mutex);
    return top != nullptr;
}



