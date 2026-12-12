// ==============================================================================
// AetherOS Operating System Abstraction Layer (OSAL)
// Multi-RTOS & Bare-Metal Hardware Portability Foundation
//
// Supported Execution Targets:
//  1. FreeRTOS (ESP-IDF, AWS FreeRTOS, STM32 FreeRTOS)
//  2. Zephyr OS (Linux Foundation Zephyr RTOS v3.x+)
//  3. Bare-Metal Super-Loop (Zero-RTOS, SysTick Cooperative Fiber Scheduler)
//  4. POSIX / Native Host (Linux, macOS, Windows Win32 Emulation)
// ==============================================================================
#ifndef AETHER_OSAL_H
#define AETHER_OSAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// -------------------------------------------------------------
// Target Detection & Target Configuration
// -------------------------------------------------------------
#if defined(AE_OSAL_FORCE_BAREMETAL)
    #define AE_TARGET_BAREMETAL 1
#elif defined(__ZEPHYR__) || defined(CONFIG_ZEPHYR)
    #define AE_TARGET_ZEPHYR 1
#elif defined(ESP_PLATFORM) || defined(INC_FREERTOS_H)
    #define AE_TARGET_FREERTOS 1
#elif defined(_WIN32) || defined(__linux__) || defined(__APPLE__)
    #if defined(AE_BAREMETAL_SIM)
        #define AE_TARGET_BAREMETAL 1
    #else
        #define AE_TARGET_POSIX 1
    #endif
#else
    // Default to Bare-Metal if no operating system environment is detected
    #define AE_TARGET_BAREMETAL 1
#endif

// Generic thread and synchronization primitives
typedef void* ae_thread_handle_t;
typedef void* ae_mutex_handle_t;
typedef void (*ae_thread_fn_t)(void* arg);

// -------------------------------------------------------------
// 1. FREERTOS BACKEND (ESP-IDF / STM32 / FreeRTOS Native)
// -------------------------------------------------------------
#if defined(AE_TARGET_FREERTOS)

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#ifdef ESP_PLATFORM
#include "esp_timer.h"
#include "esp_rom_sys.h"
#endif

static inline void ae_osal_init(void) {
    // FreeRTOS kernel already initialized or in-boot
}

static inline uint64_t ae_time_us(void) {
#ifdef ESP_PLATFORM
    return (uint64_t)esp_timer_get_time();
#else
    return (uint64_t)(xTaskGetTickCount() * (1000000 / configTICK_RATE_HZ));
#endif
}

static inline uint32_t ae_time_ms(void) {
    return (uint32_t)(ae_time_us() / 1000);
}

#ifndef AE_DELAY_US_DEFINED
#define AE_DELAY_US_DEFINED
static inline void ae_delay_us(uint32_t us) {
#ifdef ESP_PLATFORM
    if (us > 0) esp_rom_delay_us(us);
#else
    if (us >= 1000) vTaskDelay(pdMS_TO_TICKS(us / 1000));
#endif
}
#endif

static inline void ae_delay_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static inline ae_thread_handle_t ae_thread_create(const char* name, ae_thread_fn_t fn, void* arg,
                                                  size_t stack_sz, int prio, int core_id) {
    TaskHandle_t th = NULL;
#if defined(ESP_PLATFORM) && (configNUM_CORES > 1)
    xTaskCreatePinnedToCore((TaskFunction_t)fn, name, stack_sz, arg, prio, &th, core_id);
#else
    xTaskCreate((TaskFunction_t)fn, name, stack_sz, arg, prio, &th);
#endif
    return (ae_thread_handle_t)th;
}

static inline void ae_thread_yield(void) {
    taskYIELD();
}

static inline ae_mutex_handle_t ae_mutex_create(void) {
    return (ae_mutex_handle_t)xSemaphoreCreateMutex();
}

static inline bool ae_mutex_lock(ae_mutex_handle_t m, uint32_t timeout_ms) {
    if (!m) return false;
    TickType_t ticks = (timeout_ms == 0xFFFFFFFF) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return (xSemaphoreTake((SemaphoreHandle_t)m, ticks) == pdTRUE);
}

static inline void ae_mutex_unlock(ae_mutex_handle_t m) {
    if (m) xSemaphoreGive((SemaphoreHandle_t)m);
}

static inline void ae_mutex_destroy(ae_mutex_handle_t m) {
    if (m) vSemaphoreDelete((SemaphoreHandle_t)m);
}

#define AE_OSAL_NAME "FreeRTOS (Symmetric Dual-Core)"

// -------------------------------------------------------------
// 2. ZEPHYR OS BACKEND (Linux Foundation Zephyr RTOS)
// -------------------------------------------------------------
#elif defined(AE_TARGET_ZEPHYR)

#include <zephyr/kernel.h>
#include <zephyr/sys/time_units.h>

static inline void ae_osal_init(void) {
    // Zephyr kernel ready
}

static inline uint64_t ae_time_us(void) {
    return (uint64_t)k_cyc_to_us_floor64(k_cycle_get_32());
}

static inline uint32_t ae_time_ms(void) {
    return (uint32_t)k_uptime_get_32();
}

#ifndef AE_DELAY_US_DEFINED
#define AE_DELAY_US_DEFINED
static inline void ae_delay_us(uint32_t us) {
    k_busy_wait(us);
}
#endif

static inline void ae_delay_ms(uint32_t ms) {
    k_msleep(ms);
}

typedef struct {
    struct k_thread thread;
    k_thread_stack_t* stack;
} ae_zephyr_thread_wrapper_t;

static inline ae_thread_handle_t ae_thread_create(const char* name, ae_thread_fn_t fn, void* arg,
                                                  size_t stack_sz, int prio, int core_id) {
    (void)core_id;
    ae_zephyr_thread_wrapper_t* w = (ae_zephyr_thread_wrapper_t*)malloc(sizeof(ae_zephyr_thread_wrapper_t));
    if (!w) return NULL;
    w->stack = (k_thread_stack_t*)malloc(stack_sz);
    if (!w->stack) { free(w); return NULL; }

    k_tid_t tid = k_thread_create(&w->thread, w->stack, stack_sz,
                                  (k_thread_entry_t)fn, arg, NULL, NULL,
                                  prio, 0, K_NO_WAIT);
    if (name) k_thread_name_set(tid, name);
    return (ae_thread_handle_t)w;
}

static inline void ae_thread_yield(void) {
    k_yield();
}

static inline ae_mutex_handle_t ae_mutex_create(void) {
    struct k_mutex* m = (struct k_mutex*)malloc(sizeof(struct k_mutex));
    if (m) k_mutex_init(m);
    return (ae_mutex_handle_t)m;
}

static inline bool ae_mutex_lock(ae_mutex_handle_t m, uint32_t timeout_ms) {
    if (!m) return false;
    k_timeout_t to = (timeout_ms == 0xFFFFFFFF) ? K_FOREVER : K_MSEC(timeout_ms);
    return (k_mutex_lock((struct k_mutex*)m, to) == 0);
}

static inline void ae_mutex_unlock(ae_mutex_handle_t m) {
    if (m) k_mutex_unlock((struct k_mutex*)m);
}

static inline void ae_mutex_destroy(ae_mutex_handle_t m) {
    if (m) free(m);
}

#define AE_OSAL_NAME "Zephyr RTOS"

// -------------------------------------------------------------
// 3. BARE-METAL BACKEND (Zero OS, Super-Loop & Fiber Scheduler)
// -------------------------------------------------------------
#elif defined(AE_TARGET_BAREMETAL)

#if defined(_WIN32)
#include <windows.h>
static inline uint64_t ae_bm_host_us(void) {
    LARGE_INTEGER freq, counter;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&counter);
    return (uint64_t)((counter.QuadPart * 1000000) / freq.QuadPart);
}
#elif defined(__linux__) || defined(__APPLE__)
#include <time.h>
static inline uint64_t ae_bm_host_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000 + (ts.tv_nsec / 1000);
}
#else
// Embedded Bare-metal SysTick / microsecond hardware counter
static volatile uint64_t s_ae_bm_ticks_us = 0;
#if defined(AE_PORT_ENABLED)
// [PORT] Real silicon: the board port owns the clock (baremetal/port/aether_port.h)
uint64_t ae_port_time_us(void);
static inline uint64_t ae_bm_host_us(void) {
    return ae_port_time_us();
}
#else
static inline uint64_t ae_bm_host_us(void) {
    return s_ae_bm_ticks_us;
}
#endif
#endif

static inline void ae_osal_init(void) {
    // Bare-metal initialization
}

static inline uint64_t ae_time_us(void) {
    return ae_bm_host_us();
}

static inline uint32_t ae_time_ms(void) {
    return (uint32_t)(ae_time_us() / 1000);
}

#ifndef AE_DELAY_US_DEFINED
#define AE_DELAY_US_DEFINED
static inline void ae_delay_us(uint32_t us) {
    uint64_t start = ae_time_us();
    while ((ae_time_us() - start) < us) {
        #if defined(__GNUC__)
        __asm__ __volatile__("" ::: "memory");
        #endif
    }
}
#endif

static inline void ae_delay_ms(uint32_t ms) {
    ae_delay_us(ms * 1000);
}

// Bare-Metal Cooperative Fiber Task Table
#define AE_BM_MAX_FIBERS 8
typedef struct {
    const char* name;
    ae_thread_fn_t fn;
    void* arg;
    uint32_t interval_ms;
    uint64_t last_run_us;
    bool active;
} ae_bm_fiber_t;

static ae_bm_fiber_t s_bm_fibers[AE_BM_MAX_FIBERS] = {0};
static int s_bm_fiber_count = 0;

static inline ae_thread_handle_t ae_thread_create(const char* name, ae_thread_fn_t fn, void* arg,
                                                  size_t stack_sz, int prio, int core_id) {
    (void)stack_sz; (void)prio; (void)core_id;
    if (s_bm_fiber_count < AE_BM_MAX_FIBERS) {
        ae_bm_fiber_t* f = &s_bm_fibers[s_bm_fiber_count++];
        f->name = name;
        f->fn = fn;
        f->arg = arg;
        f->interval_ms = 10; // Default 10ms cooperative fiber slice
        f->last_run_us = 0;
        f->active = true;
        return (ae_thread_handle_t)f;
    }
    return NULL;
}

static inline void ae_thread_yield(void) {
    // In cooperative bare metal, yield returns to super-loop
}

// Mutex in single-threaded bare-metal is re-entrant and non-blocking
static inline ae_mutex_handle_t ae_mutex_create(void) {
    static int dummy = 1;
    return (ae_mutex_handle_t)&dummy;
}

static inline bool ae_mutex_lock(ae_mutex_handle_t m, uint32_t timeout_ms) {
    (void)m; (void)timeout_ms;
    return true;
}

static inline void ae_mutex_unlock(ae_mutex_handle_t m) {
    (void)m;
}

static inline void ae_mutex_destroy(ae_mutex_handle_t m) {
    (void)m;
}

// Bare-Metal Super-Loop Dispatcher
static inline void ae_baremetal_poll_fibers(void) {
    uint64_t now_us = ae_time_us();
    for (int i = 0; i < s_bm_fiber_count; i++) {
        ae_bm_fiber_t* f = &s_bm_fibers[i];
        if (f->active && f->fn) {
            if ((now_us - f->last_run_us) >= ((uint64_t)f->interval_ms * 1000)) {
                f->last_run_us = now_us;
                f->fn(f->arg);
            }
        }
    }
}

#define AE_OSAL_NAME "Bare-Metal (Cooperative Super-Loop)"

// -------------------------------------------------------------
// 4. POSIX / HOST SIMULATION BACKEND
// -------------------------------------------------------------
#elif defined(AE_TARGET_POSIX)

#if defined(_WIN32)
#include <windows.h>
#else
#include <pthread.h>
#include <unistd.h>
#include <time.h>
#endif

static inline void ae_osal_init(void) {}

static inline uint64_t ae_time_us(void) {
#if defined(_WIN32)
    LARGE_INTEGER freq, counter;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&counter);
    return (uint64_t)((counter.QuadPart * 1000000) / freq.QuadPart);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000 + (ts.tv_nsec / 1000);
#endif
}

static inline uint32_t ae_time_ms(void) {
    return (uint32_t)(ae_time_us() / 1000);
}

#ifndef AE_DELAY_US_DEFINED
#define AE_DELAY_US_DEFINED
static inline void ae_delay_us(uint32_t us) {
#if defined(_WIN32)
    uint64_t start = ae_time_us();
    while ((ae_time_us() - start) < us) {}
#else
    usleep(us);
#endif
}
#endif

static inline void ae_delay_ms(uint32_t ms) {
#if defined(_WIN32)
    Sleep(ms);
#else
    usleep(ms * 1000);
#endif
}

#if defined(_WIN32)
static inline ae_thread_handle_t ae_thread_create(const char* name, ae_thread_fn_t fn, void* arg,
                                                  size_t stack_sz, int prio, int core_id) {
    (void)name; (void)stack_sz; (void)prio; (void)core_id;
    HANDLE h = CreateThread(NULL, stack_sz, (LPTHREAD_START_ROUTINE)fn, arg, 0, NULL);
    return (ae_thread_handle_t)h;
}
static inline void ae_thread_yield(void) { SwitchToThread(); }
static inline ae_mutex_handle_t ae_mutex_create(void) {
    CRITICAL_SECTION* cs = (CRITICAL_SECTION*)malloc(sizeof(CRITICAL_SECTION));
    if (cs) InitializeCriticalSection(cs);
    return (ae_mutex_handle_t)cs;
}
static inline bool ae_mutex_lock(ae_mutex_handle_t m, uint32_t timeout_ms) {
    (void)timeout_ms;
    if (m) EnterCriticalSection((CRITICAL_SECTION*)m);
    return true;
}
static inline void ae_mutex_unlock(ae_mutex_handle_t m) {
    if (m) LeaveCriticalSection((CRITICAL_SECTION*)m);
}
static inline void ae_mutex_destroy(ae_mutex_handle_t m) {
    if (m) { DeleteCriticalSection((CRITICAL_SECTION*)m); free(m); }
}
#else
static inline ae_thread_handle_t ae_thread_create(const char* name, ae_thread_fn_t fn, void* arg,
                                                  size_t stack_sz, int prio, int core_id) {
    (void)name; (void)prio; (void)core_id;
    pthread_t* th = (pthread_t*)malloc(sizeof(pthread_t));
    if (!th) return NULL;
    pthread_create(th, NULL, (void* (*)(void*))fn, arg);
    return (ae_thread_handle_t)th;
}
static inline void ae_thread_yield(void) { sched_yield(); }
static inline ae_mutex_handle_t ae_mutex_create(void) {
    pthread_mutex_t* m = (pthread_mutex_t*)malloc(sizeof(pthread_mutex_t));
    if (m) pthread_mutex_init(m, NULL);
    return (ae_mutex_handle_t)m;
}
static inline bool ae_mutex_lock(ae_mutex_handle_t m, uint32_t timeout_ms) {
    (void)timeout_ms;
    if (m) pthread_mutex_lock((pthread_mutex_t*)m);
    return true;
}
static inline void ae_mutex_unlock(ae_mutex_handle_t m) {
    if (m) pthread_mutex_unlock((pthread_mutex_t*)m);
}
static inline void ae_mutex_destroy(ae_mutex_handle_t m) {
    if (m) { pthread_mutex_destroy((pthread_mutex_t*)m); free(m); }
}
#endif

#define AE_OSAL_NAME "POSIX / Native Host Host-Bridge"

#endif

#ifdef __cplusplus
}
#endif

#endif // AETHER_OSAL_H
