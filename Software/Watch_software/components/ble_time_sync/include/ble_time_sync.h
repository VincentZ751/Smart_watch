#pragma once

#include <stdbool.h>
#include <time.h>
#include "esp_err.h"
#include "nvs.h"

typedef enum {
    BLE_HID_PLAY_PAUSE,
    BLE_HID_NEXT_TRACK,
    BLE_HID_PREV_TRACK,
    BLE_HID_VOL_UP,
    BLE_HID_VOL_DOWN,
    BLE_HID_CALL_ANSWER_END,
    BLE_HID_CALL_MUTE
} ble_hid_key_t;

esp_err_t ble_time_sync_init(void);

// One-shot time sync (connects -> reads time -> disconnects)
esp_err_t ble_time_sync_start(void);
void ble_time_sync_stop(void);
bool ble_time_sync_is_active(void);
time_t ble_time_sync_last_success(void); // 0 if never synced since power-on

// Persistent HID mode (stays connected for media & call controls)
esp_err_t ble_hid_mode_start(void);
void ble_hid_mode_stop(void);
bool ble_hid_is_connected(void);
esp_err_t ble_hid_send_key(ble_hid_key_t key);

// --- Pairing / security ---
// Only bonded phones can use the watch. New phones can pair only while a
// pairing window is open, or when no phone has been paired yet (first use).
esp_err_t ble_pair_new_phone(uint32_t seconds);  // Open a pairing window
void      ble_pair_cancel(void);
int       ble_pairing_seconds_left(void);         // 0 = window closed
int       ble_bonded_count(void);
time_t    ble_last_pair_time(void);               // 0 = none since power-on
void      ble_forget_all_phones(void);

// --- Notifications (iPhone ANCS), refreshed while the watch is awake ---
#define BLE_NOTIF_MAX 10

typedef struct {
    uint8_t category;     // ANCS category (1 = incoming call, 2 = missed call, 4 = social, 6 = email...)
    char    app[20];      // Friendly app name, e.g. "Messages"
    char    title[48];    // Sender / title
    char    message[240]; // Body (truncated)
    time_t  when;         // When it arrived (0 = unknown)
} ble_notif_t;

// ON: on every wake, briefly connect to the paired iPhone, read Notification
// Center (and sync the clock), then disconnect.
void     ble_notif_enable(bool on);
void     ble_notif_refresh(void);                    // Fetch again now (connect, read, hang up)
uint32_t ble_notif_age_s(void);                      // Seconds since the last successful fetch
int      ble_notif_copy(ble_notif_t *out, int max);  // Newest first, returns count
int      ble_notif_count(void);                      // Number of notifications in the list
uint32_t ble_notif_version(void);                    // Changes whenever the list changes
bool     ble_notif_refreshing(void);                 // Connecting / reading right now
void     ble_notif_set_live(bool on);                // Stay connected for live updates (Notifications app open)
bool     ble_notif_is_live(void);                    // Live link up and subscribed

// Call right before deep sleep: drops the link cleanly.
void     ble_prepare_sleep(void);

