#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "buttons.h"
#include "imu_bno055.h"
#include "display_st7789.h"

typedef void (*sleep_request_cb_t)(const char *reason);

typedef struct {
    const char *name;
    const ui_image_t *icon;        // 52 px home-grid icon
    uint16_t color;                // App accent color (header title, lists)
    void (*on_enter)(void);
    void (*on_exit)(void);
    void (*on_button)(btn_event_t evt);
    void (*on_double_tap)(void);   // (legacy) app-specific tap action; taps now map to SELECT via Settings
    bool block_double_tap;         // true = ignore double-taps in this app
    void (*on_tick)(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib);
    void (*on_draw)(void);
    int  (*badge)(void);           // Optional: number shown as a red badge on the home icon
} watch_app_t;

void app_mgr_init(sleep_request_cb_t sleep_cb);
void app_mgr_before_sleep(void);   // Call right before deep sleep
void app_mgr_handle_button(btn_event_t evt);
void app_mgr_handle_double_tap(void);
void app_mgr_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib);

// --- Countdown timer hooks for main.c (deep-sleep alarm) ---
// ms until the running countdown finishes (0 = no countdown running).
uint32_t app_mgr_ms_until_alarm(void);
// True if a running countdown has already reached zero.
bool app_mgr_alarm_due_now(void);
// True while something needs the screen on (e.g. the timer alarm is ringing).
bool app_mgr_keep_awake(void);
