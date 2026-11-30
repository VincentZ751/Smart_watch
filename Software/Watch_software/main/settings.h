#pragma once

#include <stdbool.h>
#include <stdint.h>

// User settings, persisted in NVS (namespace "settings").
typedef struct {
    bool    use_24h;         // Clock format
    bool    raise_wake;      // Wrist-raise wake on/off (needs TILT_WAKE_ENABLED in board_pins.h)
    uint8_t timeout_idx;     // Index into the screen-timeout table
    uint8_t brightness_idx;  // Index into the brightness table
    uint8_t dtap_action;     // What an IMU double-tap does (dtap_action_t)
    bool    flip_updn;       // Swap UP and DOWN everywhere (wear on the other wrist)
    uint8_t hold_idx;        // Index into the hold (long-press) time table
    bool    alarm_on;        // Daily alarm enabled
    uint8_t alarm_hour;      // 0..23
    uint8_t alarm_min;       // 0..59
    bool    notifications;   // Read iPhone notifications while the watch is awake
    uint8_t notif_show;      // Which ones to list (notif_show_t)
    uint8_t wk_work_idx;     // Workout: work interval (index)
    uint8_t wk_rest_idx;     // Workout: rest interval (index)
    uint8_t wk_rounds;       // Workout: number of rounds
    uint8_t app_order[16];   // Home-grid order (app IDs); app_order_n == 0 = default order
    uint8_t app_order_n;
} watch_settings_t;

typedef enum {
    DTAP_OFF = 0,     // Ignore double-taps
    DTAP_SELECT,      // Same as a short SELECT press (open app / start / send ...)
    DTAP_BACK,        // Same as holding SELECT inside an app (back to home)
    DTAP_COUNT
} dtap_action_t;

typedef enum {
    NOTIF_SHOW_ALL = 0,   // Everything in the iPhone's Notification Center
    NOTIF_SHOW_UNSEEN,    // Only ones that arrived since you last opened Notifications on the watch
    NOTIF_SHOW_RECENT,    // Only ones from the last NOTIF_RECENT_S seconds
    NOTIF_SHOW_COUNT
} notif_show_t;
#define NOTIF_RECENT_S (2 * 3600)

#define SETTINGS_TIMEOUT_COUNT     5   // 15 s, 30 s, 1 min, 3 min, 5 min
#define SETTINGS_BRIGHTNESS_COUNT  4   // 25 %, 50 %, 75 %, 100 %
#define SETTINGS_HOLD_COUNT        3   // 0.4 s, 0.6 s, 0.9 s

// Load from NVS (defaults if nothing saved). Call after nvs_flash_init().
void settings_load(void);

// Write the current values to NVS.
void settings_save(void);

// Read / modify the live settings. Call settings_save() after changing.
watch_settings_t *settings_get(void);

uint32_t    settings_timeout_ms(void);
const char *settings_timeout_label(void);
uint8_t     settings_brightness_pct(void);
uint32_t    settings_hold_ms(void);
const char *settings_hold_label(void);
const char *settings_dtap_label(void);
const char *settings_notif_show_label(void);

// Workout interval presets
#define WK_WORK_COUNT 7
#define WK_REST_COUNT 6
uint16_t settings_wk_work_s(void);
uint16_t settings_wk_rest_s(void);
