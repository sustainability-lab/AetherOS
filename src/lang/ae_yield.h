// Long-running programs must let lower-priority tasks run, above all the idle task
// that the task watchdog watches (otherwise it reports "IDLE0 did not reset the
// watchdog" every 5 s). Called from each interpreter's clock check: sleeps one tick
// about once a second. Runs shorter than 1 s are never slowed; on hosts and bare
// metal (no FreeRTOS) it does nothing.
#pragma once
#include <stdint.h>
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

static inline void ae_lang_yield_if_due(int64_t now_us, int64_t deadline_us) {
#ifdef ESP_PLATFORM
    static int64_t s_run_deadline, s_last;
    if (deadline_us != s_run_deadline) {      // a new run: start its 1 s timer
        s_run_deadline = deadline_us;
        s_last = now_us;
        return;
    }
    if (now_us - s_last >= 1000000) {
        vTaskDelay(1);
        s_last = now_us;
    }
#else
    (void)now_us; (void)deadline_us;
#endif
}
