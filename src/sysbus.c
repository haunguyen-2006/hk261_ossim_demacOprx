/*
 * Copyright (C) 2026 pdnguyen of HCMC University of Technology VNU-HCM
 *
 * demacOprx release
 * Source Code License Grant: The authors hereby grant to Licensee
 * personal permission to use and modify the Licensed Source Code
 * for the sole purpose of studying while attending the course CO2018.
 *
 * system bus - Only for dma_testbech simulation access
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include "sysbus.h"

// Maximum number of memory banks supported
#define MAX_MEMORY_BANKS 8

// Memory bank structure
typedef struct {
    uint8_t* data;
    size_t size;
    int initialized;
} memory_bank_t_struct;

// Array of memory banks
static memory_bank_t_struct g_banks[MAX_MEMORY_BANKS] = {0};
static int g_bank_count = 0;

// External OS physical memory binding (used when standalone memory_bank is not initialized)
static uint8_t* g_os_mem_ptr = NULL;
static size_t g_os_mem_size = 0;

// Legacy DPI writes carry a whole word and no byte-enable mask. Record the
// descriptor on the RTL thread so its last write respects the byte count.
static _Thread_local int dma_window_active;
static _Thread_local uint64_t dma_destination;
static _Thread_local uint64_t dma_length;

void sysbus_set_dma_window(int active, uint64_t destination, uint64_t length) {
    dma_window_active = active;
    dma_destination = destination;
    dma_length = length;
}

// Synchronization for bus access and asynchronous DMA completion
static pthread_mutex_t g_bus_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_dma_sync_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_dma_done_cond = PTHREAD_COND_INITIALIZER;
static int             g_dma_done_flag = 0;
static uint64_t        g_dma_submitted = 0;
static uint64_t        g_dma_finished = 0;
static void (*g_dma_user_cb)(void) = NULL;

// Initialize a memory bank with given size in bytes
memory_bank_t memory_bank_init(size_t size_bytes) {
    // Find first free slot
    int free_slot = -1;
    for (int i = 0; i < MAX_MEMORY_BANKS; i++) {
        if (!g_banks[i].initialized) {
            free_slot = i;
            break;
        }
    }

    if (free_slot == -1) {
        printf("Maximum number of memory banks (%d) reached\n", MAX_MEMORY_BANKS);
        return MEMORY_BANK_INVALID;
    }

    if (size_bytes == 0) {
        printf("Invalid bank size: 0\n");
        return MEMORY_BANK_INVALID;
    }

    uint8_t* data = (uint8_t*)malloc(size_bytes);
    if (!data) {
        printf("Failed to allocate memory bank of %zu bytes\n", size_bytes);
        return MEMORY_BANK_INVALID;
    }

    memset(data, 0, size_bytes);
    g_banks[free_slot].data = data;
    g_banks[free_slot].size = size_bytes;
    g_banks[free_slot].initialized = 1;
    g_bank_count++;

    printf("Memory bank [%d] initialized: %zu bytes at address %p\n", free_slot, size_bytes, (void*)data);
    return free_slot;
}

// Cleanup memory bank
void memory_bank_cleanup(void) {
    for (int i = 0; i < MAX_MEMORY_BANKS; i++) {
        if (g_banks[i].initialized) {
            if (g_banks[i].data) {
                free(g_banks[i].data);
                g_banks[i].data = NULL;
            }
            g_banks[i].size = 0;
            g_banks[i].initialized = 0;
            g_bank_count--;
            printf("Memory bank [%d] cleaned up\n", i);
        }
    }
}

int memory_bank_is_available(void) {
    // Check if at least one memory bank is initialized
    for (int i = 0; i < MAX_MEMORY_BANKS; i++) {
        if (g_banks[i].initialized) {
            return 1;
        }
    }
    return 0;
}

// Get pointer to locate data at offset
void* memory_bank_get_ptr(uint64_t offset) {
    if (!g_banks[0].initialized || g_banks[0].data == NULL || offset >= g_banks[0].size) {
        return NULL;
    }

    return g_banks[0].data + offset;
}

// Get bank size in bytes
size_t memory_bank_get_size() {
    if (!g_banks[0].initialized) {
        return 0;
    }
    return g_banks[0].size;
}

// Resolve bus offset to either standalone memory bank or bound OS physical memory
static uint8_t* sysbus_resolve_ptr(uint64_t offset, size_t* total_size) {
    if (g_banks[0].initialized && g_banks[0].data != NULL) {
        if (offset >= g_banks[0].size) {
            return NULL;
        }
        if (total_size) {
            *total_size = g_banks[0].size;
        }
        return g_banks[0].data + offset;
    }

    if (g_os_mem_ptr != NULL && g_os_mem_size > 0) {
        if (offset >= g_os_mem_size) {
            return NULL;
        }
        if (total_size) {
            *total_size = g_os_mem_size;
        }
        return g_os_mem_ptr + offset;
    }

    return NULL;
}

#ifdef __cplusplus
extern "C" {
#endif

void sysbus_bind_os_mem(void* ptr, size_t size_bytes) {
    pthread_mutex_lock(&g_bus_lock);
    g_os_mem_ptr = (uint8_t*)ptr;
    g_os_mem_size = size_bytes;
    pthread_mutex_unlock(&g_bus_lock);
}

void sysbus_dma_reset_done(void) {
    pthread_mutex_lock(&g_dma_sync_lock);
    g_dma_done_flag = 0;
    pthread_mutex_unlock(&g_dma_sync_lock);
}

// Snapshot the queue when waiting, so a previous IRQ cannot satisfy a new
// request and later submissions cannot keep an existing waiter blocked.
void sysbus_dma_submitted(void) {
    pthread_mutex_lock(&g_dma_sync_lock);
    ++g_dma_submitted;
    pthread_mutex_unlock(&g_dma_sync_lock);
}

void sysbus_dma_finished(void) {
    pthread_mutex_lock(&g_dma_sync_lock);
    ++g_dma_finished;
    pthread_cond_broadcast(&g_dma_done_cond);
    pthread_mutex_unlock(&g_dma_sync_lock);
}

void sysbus_dma_wait_done(void) {
    pthread_mutex_lock(&g_dma_sync_lock);
    uint64_t target = g_dma_submitted;
    while (g_dma_finished < target) {
        pthread_cond_wait(&g_dma_done_cond, &g_dma_sync_lock);
    }
    pthread_mutex_unlock(&g_dma_sync_lock);
}

/* Block until every DMA transfer submitted so far has finished.
 * Returns immediately when nothing is in flight (unlike sysbus_dma_wait_done,
 * which would wait forever if no DMA was ever submitted). */
void sysbus_dma_sync(void) {
    pthread_mutex_lock(&g_dma_sync_lock);
    uint64_t target = g_dma_submitted;
    while (g_dma_finished < target) {
        pthread_cond_wait(&g_dma_done_cond, &g_dma_sync_lock);
    }
    pthread_mutex_unlock(&g_dma_sync_lock);
}

void sysbus_dma_register_callback(void (*cb)(void)) {
    pthread_mutex_lock(&g_dma_sync_lock);
    g_dma_user_cb = cb;
    pthread_mutex_unlock(&g_dma_sync_lock);
}

/**
 * DPI Callback: Called from RTL when DMA read access
 */
int dpi_bank_read32_legacy(long long offset) {
    if (offset < 0) {
        return 0;
    }

    uint8_t data[4] = {0};
    size_t total_size = 0;

    pthread_mutex_lock(&g_bus_lock);
    uint8_t* src = sysbus_resolve_ptr((uint64_t)offset, &total_size);
    if (src) {
        size_t avail = total_size - (size_t)offset;
        if (avail > 4) {
            avail = 4;
        }
        memcpy(data, src, avail);
    }
    pthread_mutex_unlock(&g_bus_lock);

    uint32_t val = 0;
    memcpy(&val, data, 4);
    return (int)val;
}

/**
 * DPI Callback: Called from RTL when DMA write access
 */
int dpi_bank_write32_legacy(long long offset, int value) {
    if (offset < 0) {
        return -1;
    }

    size_t total_size = 0;
    int rc = -1;

    pthread_mutex_lock(&g_bus_lock);
    uint8_t* dst = sysbus_resolve_ptr((uint64_t)offset, &total_size);
    if (dst) {
        size_t avail = total_size - (size_t)offset;
        if (avail > 4) {
            avail = 4;
        }
        if (dma_window_active) {
            uint64_t addr = (uint64_t)offset;
            if (addr < dma_destination || addr - dma_destination >= dma_length) {
                pthread_mutex_unlock(&g_bus_lock);
                return -1;
            }
            uint64_t remaining = dma_length - (addr - dma_destination);
            if (remaining < avail) avail = (size_t)remaining;
        }
        memcpy(dst, &value, avail);
        rc = 0;
    }
    pthread_mutex_unlock(&g_bus_lock);

    return rc;
}


/**
 * DPI Callback: Called from RTL when DMA transfer completes
 */
void dma_done_callback(void)
{
    printf("DMA completed\n");
    fflush(stdout);   // keep ordering vs. printf_IMPORTANT output

    pthread_mutex_lock(&g_dma_sync_lock);
    g_dma_done_flag = 1;
    void (*cb)(void) = g_dma_user_cb;
    pthread_cond_broadcast(&g_dma_done_cond);
    pthread_mutex_unlock(&g_dma_sync_lock);

    if (cb) {
        cb();
    }
}

#ifdef __cplusplus
}
#endif

