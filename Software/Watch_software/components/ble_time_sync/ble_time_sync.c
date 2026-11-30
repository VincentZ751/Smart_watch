#include "ble_time_sync.h"
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "BLE_WATCH";
static const char *DEVICE_NAME = "SmartWatch";

// Client UUIDs (Current Time Service on iPhone)
#define CTS_SVC_UUID          0x1805
#define CTS_CHR_UUID          0x2A2B

// Server UUIDs (HID + Device Info)
#define DIS_SVC_UUID          0x180A
#define DIS_PNP_ID_UUID       0x2A50

#define HID_SVC_UUID          0x1812
#define HID_INFO_UUID         0x2A4A
#define HID_REPORT_MAP_UUID   0x2A4B
#define HID_CTRL_PT_UUID      0x2A4C
#define HID_REPORT_UUID       0x2A4D
#define HID_REPORT_REF_UUID   0x2908

void ble_store_config_init(void);

static uint8_t own_addr_type = 0;
static bool nimble_synced = false;
static bool sync_active = false;
static bool keep_alive_hid = false;
RTC_DATA_ATTR static time_t last_sync_time = 0; // Last successful CTS sync (survives deep sleep; 0 = never)
static uint16_t active_conn_handle = BLE_HS_CONN_HANDLE_NONE;

static uint16_t cts_svc_start = 0;
static uint16_t cts_svc_end   = 0;
static uint16_t cts_chr_val_handle = 0;

static uint16_t hid_media_val_handle = 0; // Report ID 1 (Consumer)
static uint16_t hid_call_val_handle  = 0; // Report ID 2 (Telephony)

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg);

// ============================================================================
// SECURITY: only bonded phones may use the watch
// ============================================================================
// Any device can *connect* (with rotating private addresses we can't filter
// before that), but it must encrypt with an existing bond within
// AUTH_TIMEOUT_MS or it gets dropped. New pairings are only accepted while the
// "Pair new phone" window is open - or when no phone is paired yet (first use).
#define AUTH_TIMEOUT_MS   5000

static bool pairing_window = false;          // "Pair new phone" window open
static bool notif_enabled = false;           // Notifications setting
static bool notif_fetch_pending = false;     // Fetch requested (on wake): connect, read, hang up
static bool notif_live = false;              // Notifications app open: stay connected for live updates
static esp_timer_handle_t fetch_timer = NULL;
static int64_t last_fetch_us = 0;            // When the list was last refreshed (0 = never)
#define NOTIF_FETCH_TIMEOUT_MS 30000         // Give up if the phone doesn't show up

// Rotating private address (anti-tracking). OFF for now: with it ON, the
// iPhone did not automatically reconnect after the watch woke up. With it OFF
// the watch advertises its fixed identity address, which the phone already
// knows from pairing. Bonded-only security is unaffected either way.
#define BLE_PRIVACY_ENABLED 0
static int64_t pairing_deadline_us = 0;
RTC_DATA_ATTR static time_t last_pair_time = 0;
static bool conn_authorized = false;          // Current link is a trusted, encrypted bond
static bool conn_may_pair = false;            // New pairing allowed for this connection
static int  conn_bonds_before = 0;            // Bond count when the link came up
static esp_timer_handle_t auth_timer = NULL;
static esp_timer_handle_t pair_timer = NULL;

static void start_advertising(void);

static int bond_count(void)
{
    int n = 0;
    ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &n);
    return n;
}

static bool pairing_allowed_now(void)
{
    return pairing_window || bond_count() == 0;
}

// Should the watch be advertising / keep its phone link right now?
static bool want_advertising(void)
{
    return sync_active || keep_alive_hid || pairing_window ||
           ((notif_fetch_pending || (notif_live && notif_enabled)) && bond_count() > 0);
}

static void auth_timeout_cb(void *arg)
{
    if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE && !conn_authorized) {
        ESP_LOGW(TAG, "Device did not authenticate in time -> disconnecting");
        ble_gap_terminate(active_conn_handle, BLE_ERR_AUTH_FAIL);
    }
}

static void pair_window_close(void)
{
    if (!pairing_window) return;
    pairing_window = false;
    ESP_LOGI(TAG, "Pairing window closed");
    if (!want_advertising()) {
        ble_gap_adv_stop();
    }
}

static void pair_timeout_cb(void *arg)
{
    pair_window_close();
}

// ============================================================================
// ANCS CLIENT: read the iPhone's Notification Center while the watch is awake
// ============================================================================
// On connect the iPhone sends a "notification added" event for every
// notification already in Notification Center (flag: pre-existing). We keep the
// 10 newest, fetch their app / title / message / date, and when the burst
// settles we publish that list for the Notifications app. The list lives in RTC
// memory, so after deep sleep the last list shows instantly while it refreshes.
// ============================================================================
#include "freertos/semphr.h"

#define ANCS_SVC_UUID BLE_UUID128_DECLARE(0xD0, 0x00, 0x2D, 0x12, 0x1E, 0x4B, 0x0F, 0xA4, 0x99, 0x4E, 0xCE, 0xB5, 0x31, 0xF4, 0x05, 0x79) // 7905F431-B5CE-4E99-A40F-4B1E122D00D0
#define ANCS_NS_UUID BLE_UUID128_DECLARE(0xBD, 0x1D, 0xA2, 0x99, 0xE6, 0x25, 0x58, 0x8C, 0xD9, 0x42, 0x01, 0x63, 0x0D, 0x12, 0xBF, 0x9F) // 9FBF120D-6301-42D9-8C58-25E699A21DBD
#define ANCS_CP_UUID BLE_UUID128_DECLARE(0xD9, 0xD9, 0xAA, 0xFD, 0xBD, 0x9B, 0x21, 0x98, 0xA8, 0x49, 0xE1, 0x45, 0xF3, 0xD8, 0xD1, 0x69) // 69D1D8F3-45E1-49A8-9821-9BBDFDAAD9D9
#define ANCS_DS_UUID BLE_UUID128_DECLARE(0xFB, 0x7B, 0x7C, 0xCE, 0x6A, 0xB3, 0x44, 0xBE, 0xB5, 0x4B, 0xD6, 0x24, 0xE9, 0xC6, 0xEA, 0x22) // 22EAC6E9-24D6-4BB5-BE44-B36ACE7C7BFB

#define ANCS_ATTR_APP_ID   0
#define ANCS_ATTR_TITLE    1
#define ANCS_ATTR_MESSAGE  3
#define ANCS_ATTR_DATE     5
#define ANCS_SETTLE_MS     1500   // Quiet time after the last event before publishing

typedef struct {
    uint32_t uid;
    uint8_t  category;
    bool     have_attrs;
    char     app_id[48];
    char     title[sizeof(((ble_notif_t *)0)->title)];
    char     msg[sizeof(((ble_notif_t *)0)->message)];
    char     date[16];
} ancs_entry_t;

static ancs_entry_t ancs_work[BLE_NOTIF_MAX];       // Being built during a refresh
static int ancs_work_n = 0;
RTC_DATA_ATTR static ble_notif_t ancs_pub[BLE_NOTIF_MAX]; // Published list (newest first)
RTC_DATA_ATTR static int ancs_pub_n = 0;
static uint32_t ancs_version = 1;
static portMUX_TYPE ancs_mux = portMUX_INITIALIZER_UNLOCKED;

static bool ancs_refreshing = false;
static uint16_t ancs_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t ancs_svc_start, ancs_svc_end;
static uint16_t ancs_ns_val, ancs_cp_val, ancs_ds_val;
static uint16_t ancs_ns_def, ancs_cp_def, ancs_ds_def;
static uint16_t ancs_ns_cccd, ancs_ds_cccd;
static bool     ancs_cp_busy = false;
static uint32_t ancs_cp_uid = 0;
static uint8_t  ancs_rx[512];
static int      ancs_rx_len = 0;
static esp_timer_handle_t ancs_settle_timer = NULL;
static esp_timer_handle_t ancs_retry_timer = NULL;
static int ancs_svc_retries = 0;
#define ANCS_SVC_MAX_RETRIES 2
#define ANCS_SVC_RETRY_MS    1500

static void ancs_fetch_next(void);
static uint16_t ancs_chr_end(uint16_t def);
static void ancs_finish(void);

// Friendly names for common apps (fallback: last part of the bundle ID)
static void ancs_app_name(const char *bundle, uint8_t category, char *out, size_t len)
{
    static const struct { const char *id; const char *name; } known[] = {
        { "com.apple.MobileSMS", "Messages" },      { "com.apple.mobilephone", "Phone" },
        { "com.apple.mobilemail", "Mail" },          { "com.apple.mobilecal", "Calendar" },
        { "com.apple.reminders", "Reminders" },      { "com.apple.facetime", "FaceTime" },
        { "com.apple.Health", "Health" },            { "com.apple.findmy", "Find My" },
        { "com.apple.Passbook", "Wallet" },          { "com.apple.news", "News" },
        { "com.chase", "Chase" },                    { "com.apple.Fitness", "Fitness" },
        { "net.whatsapp.WhatsApp", "WhatsApp" },     { "com.burbn.instagram", "Instagram" },
        { "com.toyopagroup.picaboo", "Snapchat" },   { "com.hammerandchisel.discord", "Discord" },
        { "com.tinyspeck.chatlyio", "Slack" },       { "com.google.Gmail", "Gmail" },
        { "com.microsoft.Office.Outlook", "Outlook" }, { "com.microsoft.skype.teams", "Teams" },
        { "com.facebook.Messenger", "Messenger" },   { "ph.telegra.Telegraph", "Telegram" },
        { "com.atebits.Tweetie2", "X" },             { "com.zhiliaoapp.musically", "TikTok" },
        { "com.google.ios.youtube", "YouTube" },     { "com.spotify.client", "Spotify" },
        { "com.venmo.touch.v2", "Venmo" },           { "com.amazon.Amazon", "Amazon" },
        { "com.ubercab.UberClient", "Uber" },        { "com.groupme.iphone-app", "GroupMe" },
        { "com.instructure.icanvas", "Canvas" },     { "com.google.calendar", "Google Cal" },
    };
    for (size_t i = 0; i < sizeof(known) / sizeof(known[0]); i++) {
        if (strcmp(bundle, known[i].id) == 0) {
            snprintf(out, len, "%s", known[i].name);
            return;
        }
    }
    const char *dot = strrchr(bundle, '.');
    if (dot && dot[1]) {
        snprintf(out, len, "%s", dot + 1);
        if (out[0] >= 'a' && out[0] <= 'z') out[0] -= 32;
    } else if (category == 1 || category == 2) {
        snprintf(out, len, "Phone");
    } else {
        snprintf(out, len, "Notification");
    }
}

// "20261127T201455" -> epoch (watch local time)
static time_t ancs_parse_date(const char *d)
{
    struct tm t = {0};
    if (strlen(d) < 15) return 0;
    if (sscanf(d, "%4d%2d%2dT%2d%2d%2d", &t.tm_year, &t.tm_mon, &t.tm_mday,
               &t.tm_hour, &t.tm_min, &t.tm_sec) != 6) return 0;
    t.tm_year -= 1900;
    t.tm_mon -= 1;
    t.tm_isdst = -1;
    return mktime(&t);
}

// Apps whose notifications the watch ignores
static bool ancs_app_hidden(const char *bundle)
{
    static const char *hidden[] = {
        "com.apple.Passbook",   // Wallet / Apple Pay transactions
    };
    for (size_t i = 0; i < sizeof(hidden) / sizeof(hidden[0]); i++) {
        if (strcmp(bundle, hidden[i]) == 0) return true;
    }
    return false;
}

// iPhone text is UTF-8, but the watch fonts are ASCII only, so a curly
// apostrophe would draw as "???". Map common punctuation to ASCII look-alikes,
// fold accented Latin letters to their base letter, and drop emoji/other
// symbols (collapsing the gap they leave).
static void utf8_to_ascii(const char *in, char *out, size_t len)
{
    size_t o = 0;
    const unsigned char *p = (const unsigned char *)in;
    while (*p && o + 1 < len) {
        uint32_t cp;
        int n;
        if (p[0] < 0x80)                { cp = p[0]; n = 1; }
        else if ((p[0] & 0xE0) == 0xC0) { cp = p[0] & 0x1F; n = 2; }
        else if ((p[0] & 0xF0) == 0xE0) { cp = p[0] & 0x0F; n = 3; }
        else if ((p[0] & 0xF8) == 0xF0) { cp = p[0] & 0x07; n = 4; }
        else { p++; continue; }                         // Stray continuation byte
        int k;
        for (k = 1; k < n; k++) {
            if ((p[k] & 0xC0) != 0x80) break;           // Truncated sequence (cut by the phone's length limit)
            cp = (cp << 6) | (p[k] & 0x3F);
        }
        if (k < n) { p += k; continue; }
        p += n;

        const char *rep = NULL;
        char one[2] = {0, 0};
        if (cp == '\n' || cp == '\r' || cp == '\t') rep = " ";
        else if (cp < 0x20) continue;
        else if (cp < 0x7F) { one[0] = (char)cp; rep = one; }
        else if (cp == 0x2018 || cp == 0x2019 || cp == 0x201A || cp == 0x2032 || cp == 0x02BC) rep = "'";
        else if (cp == 0x201C || cp == 0x201D || cp == 0x201E || cp == 0x2033) rep = "\"";
        else if ((cp >= 0x2010 && cp <= 0x2015) || cp == 0x2212 || cp == 0x2043 || cp == 0xFE58 || cp == 0xFE63) rep = "-";
        else if (cp == 0x2236 || cp == 0xA789 || cp == 0xFE55) rep = ":";
        else if (cp >= 0xFF01 && cp <= 0xFF5E) { one[0] = (char)(cp - 0xFEE0); rep = one; } // Full-width ASCII
        else if (cp == 0x3000) rep = " ";
        else if (cp == 0x2026) rep = "...";
        else if (cp == 0x2022 || cp == 0x00B7) rep = "*";
        else if (cp == 0x00A0 || (cp >= 0x2000 && cp <= 0x200A) || cp == 0x202F || cp == 0x205F) rep = " ";
        else if (cp == 0x00D7) rep = "x";
        else if (cp == 0x00B0) { one[0] = (char)0x7F; rep = one; } // Fonts draw 0x7F as the degree sign
        else if (cp == 0x20AC) rep = "EUR";
        else if (cp == 0x00A3) rep = "GBP";
        else if (cp >= 0x00C0 && cp <= 0x017F) {
            // Latin-1 / Latin Extended-A letters -> base letter
            static const char map[] =
                "AAAAAAACEEEEIIII" "DNOOOOOxOUUUUYTs"   // C0-DF
                "aaaaaaaceeeeiiii" "dnooooo/ouuuuyty"   // E0-FF
                "AaAaAaCcCcCcCcDd" "DdEeEeEeEeEeGgGg"   // 100-11F
                "GgGgHhHhIiIiIiIi" "IiJjJjKkkLlLlLlL"   // 120-13F
                "lLlNnNnNnnNnOoOo" "OoOoRrRrRrSsSsSs"   // 140-15F
                "SsTtTtTtUuUuUuUu" "UuUuWwYyYZzZzZzs";  // 160-17F
            one[0] = map[cp - 0xC0];
            rep = one;
        } else if (cp == 0x200B || cp == 0x200D || cp == 0xFE0F || cp == 0x2060 ||
                   (cp >= 0x1F3FB && cp <= 0x1F3FF)) {
            continue;                                   // Invisible joiners / emoji modifiers
        } else {
            rep = "";                                   // Emoji & other symbols: drop
        }
        for (const char *r = rep; *r && o + 1 < len; r++) {
            if (*r == ' ' && (o == 0 || out[o - 1] == ' ')) continue; // No double/leading spaces
            out[o++] = *r;
        }
    }
    while (o > 0 && out[o - 1] == ' ') o--;
    out[o] = '\0';
}

static void ancs_publish(void)
{
    // Newest first, by the notification's own date. (iOS hands out UIDs in no
    // particular order for notifications that were already on the phone.)
    ancs_entry_t *order[BLE_NOTIF_MAX];
    int n = 0;
    for (int i = 0; i < ancs_work_n; i++) {
        if (ancs_work[i].have_attrs) order[n++] = &ancs_work[i];
    }
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
            int c = strcmp(order[j]->date, order[i]->date); // "YYYYMMDDTHHMMSS" sorts as text
            if (c > 0 || (c == 0 && order[j]->uid > order[i]->uid)) {
                ancs_entry_t *t = order[i]; order[i] = order[j]; order[j] = t;
            }
        }

    static ble_notif_t tmp[BLE_NOTIF_MAX]; // Static: too big for the timer task's stack
    for (int i = 0; i < n; i++) {
        memset(&tmp[i], 0, sizeof(tmp[i]));
        tmp[i].category = order[i]->category;
        ancs_app_name(order[i]->app_id, order[i]->category, tmp[i].app, sizeof(tmp[i].app));
        utf8_to_ascii(order[i]->title, tmp[i].title, sizeof(tmp[i].title));
        utf8_to_ascii(order[i]->msg, tmp[i].message, sizeof(tmp[i].message));
        size_t ml = strlen(order[i]->msg);
        if (ml >= sizeof(order[i]->msg) - 1) {
            // Hit the length limit: end at a word break with "..."
            char *m = tmp[i].message;
            size_t l = strlen(m);
            if (l > sizeof(tmp[i].message) - 4) l = sizeof(tmp[i].message) - 4;
            m[l] = '\0';
            char *sp = strrchr(m, ' ');
            if (sp && sp - m > (long)l - 24) *sp = '\0';
            strcat(m, "...");
        }
        tmp[i].when = ancs_parse_date(order[i]->date);
    }
    taskENTER_CRITICAL(&ancs_mux);
    memcpy(ancs_pub, tmp, sizeof(ble_notif_t) * n);
    ancs_pub_n = n;
    ancs_version++;
    taskEXIT_CRITICAL(&ancs_mux);
    ESP_LOGI(TAG, "[ANCS] Notification list updated: %d item(s)", n);
}

static void ancs_settle_cb(void *arg)
{
    // Only publish once every pending fetch is done
    if (ancs_cp_busy) {
        esp_timer_start_once(ancs_settle_timer, 300 * 1000);
        return;
    }
    ancs_publish();
    last_fetch_us = esp_timer_get_time();
    ancs_finish(); // Got the list: hang up (unless Media/Camera etc. still need the link)
}

static void ancs_poke_settle(void)
{
    if (!ancs_settle_timer) return;
    esp_timer_stop(ancs_settle_timer);
    esp_timer_start_once(ancs_settle_timer, (uint64_t)ANCS_SETTLE_MS * 1000ULL);
}

static ancs_entry_t *ancs_find(uint32_t uid)
{
    for (int i = 0; i < ancs_work_n; i++) {
        if (ancs_work[i].uid == uid) return &ancs_work[i];
    }
    return NULL;
}

static void ancs_remove(uint32_t uid)
{
    for (int i = 0; i < ancs_work_n; i++) {
        if (ancs_work[i].uid == uid) {
            ancs_work[i] = ancs_work[--ancs_work_n];
            return;
        }
    }
}

// Keep only the newest BLE_NOTIF_MAX notifications
static void ancs_add(uint32_t uid, uint8_t category)
{
    if (ancs_find(uid)) return;
    if (ancs_work_n >= BLE_NOTIF_MAX) {
        int oldest = 0;
        for (int i = 1; i < ancs_work_n; i++) {
            if (ancs_work[i].uid < ancs_work[oldest].uid) oldest = i;
        }
        if (uid < ancs_work[oldest].uid) return; // Older than everything we keep
        ancs_work[oldest] = ancs_work[--ancs_work_n];
    }
    ancs_entry_t *e = &ancs_work[ancs_work_n++];
    memset(e, 0, sizeof(*e));
    e->uid = uid;
    e->category = category;
}

static int ancs_cp_write_cb(uint16_t conn, const struct ble_gatt_error *error,
                            struct ble_gatt_attr *attr, void *arg)
{
    if (error->status != 0) {
        // e.g. the notification was dismissed in the meantime
        ESP_LOGW(TAG, "[ANCS] Attribute request failed (status=%d)", error->status);
        ancs_remove(ancs_cp_uid);
        ancs_cp_busy = false;
        ancs_fetch_next();
    }
    return 0;
}

static void ancs_fetch_next(void)
{
    if (ancs_cp_busy || ancs_conn == BLE_HS_CONN_HANDLE_NONE) return;

    ancs_entry_t *pick = NULL; // Newest first
    for (int i = 0; i < ancs_work_n; i++) {
        if (!ancs_work[i].have_attrs && (!pick || ancs_work[i].uid > pick->uid)) pick = &ancs_work[i];
    }
    if (!pick) {
        ancs_poke_settle();
        return;
    }

    uint8_t cmd[] = {
        0x00,                                       // CommandID: Get Notification Attributes
        (uint8_t)(pick->uid), (uint8_t)(pick->uid >> 8), (uint8_t)(pick->uid >> 16), (uint8_t)(pick->uid >> 24),
        ANCS_ATTR_APP_ID,
        ANCS_ATTR_TITLE,   sizeof(pick->title) - 1, 0x00,
        ANCS_ATTR_MESSAGE, sizeof(pick->msg) - 1,   0x00,
        ANCS_ATTR_DATE,
    };
    ancs_cp_busy = true;
    ancs_cp_uid = pick->uid;
    ancs_rx_len = 0;
    if (ble_gattc_write_flat(ancs_conn, ancs_cp_val, cmd, sizeof(cmd), ancs_cp_write_cb, NULL) != 0) {
        ancs_cp_busy = false;
        ancs_remove(pick->uid);
    }
}

// Data Source: [0x00][UID x4] then (AttrID, Len16, bytes) for each requested attribute.
// Responses can be split over several BLE packets, so we reassemble first.
static void ancs_ds_rx(const uint8_t *data, int len)
{
    if (!ancs_cp_busy) return;
    if (ancs_rx_len + len > (int)sizeof(ancs_rx)) {
        ancs_rx_len = 0;
        return;
    }
    memcpy(ancs_rx + ancs_rx_len, data, len);
    ancs_rx_len += len;

    if (ancs_rx_len < 5) return;
    uint32_t uid = ancs_rx[1] | (ancs_rx[2] << 8) | (ancs_rx[3] << 16) | ((uint32_t)ancs_rx[4] << 24);
    int pos = 5, got = 0;
    // Static: keeps ~350 bytes off the BLE host task's stack
    static char app[sizeof(((ancs_entry_t *)0)->app_id)];
    static char title[sizeof(((ancs_entry_t *)0)->title)];
    static char msg[sizeof(((ancs_entry_t *)0)->msg)];
    static char date[sizeof(((ancs_entry_t *)0)->date)];
    app[0] = title[0] = msg[0] = date[0] = '\0';
    while (got < 4) {
        if (pos + 3 > ancs_rx_len) return;              // Wait for more data
        uint8_t id = ancs_rx[pos];
        int alen = ancs_rx[pos + 1] | (ancs_rx[pos + 2] << 8);
        if (pos + 3 + alen > ancs_rx_len) return;      // Wait for more data
        char *dst = NULL;
        size_t dlen = 0;
        if (id == ANCS_ATTR_APP_ID)  { dst = app;   dlen = sizeof(app); }
        if (id == ANCS_ATTR_TITLE)   { dst = title; dlen = sizeof(title); }
        if (id == ANCS_ATTR_MESSAGE) { dst = msg;   dlen = sizeof(msg); }
        if (id == ANCS_ATTR_DATE)    { dst = date;  dlen = sizeof(date); }
        if (dst) {
            int n = alen < (int)dlen - 1 ? alen : (int)dlen - 1;
            memcpy(dst, ancs_rx + pos + 3, n);
            dst[n] = '\0';
        }
        pos += 3 + alen;
        got++;
    }

    ESP_LOGI(TAG, "[ANCS] DS uid=%lu app=%s date=%s title=\"%s\"",
             (unsigned long)uid, app, date, title);
    ancs_entry_t *e = ancs_find(uid);
    if (e && ancs_app_hidden(app)) {
        ancs_remove(uid);       // Not wanted on the watch
        e = NULL;
    }
    if (e) {
        snprintf(e->app_id, sizeof(e->app_id), "%s", app);
        snprintf(e->title, sizeof(e->title), "%s", title);
        snprintf(e->msg, sizeof(e->msg), "%s", msg);
        snprintf(e->date, sizeof(e->date), "%s", date);
        e->have_attrs = true;
    }
    ancs_cp_busy = false;
    ancs_rx_len = 0;
    ancs_fetch_next();
}

// Notification Source: EventID, Flags, CategoryID, CategoryCount, UID x4
static void ancs_ns_rx(const uint8_t *d, int len)
{
    if (len < 8) return;
    uint8_t event = d[0], flags = d[1], category = d[2];
    uint32_t uid = d[4] | (d[5] << 8) | (d[6] << 16) | ((uint32_t)d[7] << 24);
    ESP_LOGI(TAG, "[ANCS] NS event=%s uid=%lu cat=%u flags=0x%02x%s%s",
             event == 0 ? "added" : event == 1 ? "modified" : event == 2 ? "removed" : "?",
             (unsigned long)uid, category, flags,
             (flags & 0x04) ? " pre-existing" : "", (flags & 0x01) ? " silent" : "");
    if (event == 0) {        // Added
        ancs_add(uid, category);
    } else if (event == 2) { // Removed (cleared on the phone)
        if (ancs_cp_busy && ancs_cp_uid == uid) ancs_cp_busy = false;
        ancs_remove(uid);
    } else if (event == 1) { // Modified: refetch
        ancs_entry_t *e = ancs_find(uid);
        if (e) e->have_attrs = false;
    }
    ancs_fetch_next();
    ancs_poke_settle();
}

// Returns true if this notification packet belonged to ANCS
static bool ancs_on_notify_rx(uint16_t attr_handle, struct os_mbuf *om)
{
    if (ancs_conn == BLE_HS_CONN_HANDLE_NONE) return false;
    uint8_t buf[256];
    int len = OS_MBUF_PKTLEN(om);
    if (len > (int)sizeof(buf)) len = sizeof(buf);
    os_mbuf_copydata(om, 0, len, buf);
    if (attr_handle == ancs_ns_val) { ancs_ns_rx(buf, len); return true; }
    if (attr_handle == ancs_ds_val) { ancs_ds_rx(buf, len); return true; }
    return false;
}

// ---- Discovery & subscription chain ----
static int ancs_sub_ns_cb(uint16_t conn, const struct ble_gatt_error *error,
                          struct ble_gatt_attr *attr, void *arg)
{
    if (error->status == 0) {
        ESP_LOGI(TAG, "[ANCS] Subscribed - receiving Notification Center contents...");
        ancs_poke_settle(); // Publishes even if the phone has no notifications at all
    } else {
        ESP_LOGW(TAG, "[ANCS] Subscribe failed (%d)", error->status);
        ancs_finish();
    }
    return 0;
}

static int ancs_sub_ds_cb(uint16_t conn, const struct ble_gatt_error *error,
                          struct ble_gatt_attr *attr, void *arg)
{
    uint8_t on[2] = { 0x01, 0x00 };
    if (error->status == 0 && ancs_ns_cccd) {
        ble_gattc_write_flat(conn, ancs_ns_cccd, on, sizeof(on), ancs_sub_ns_cb, NULL);
    } else {
        ancs_finish();
    }
    return 0;
}

static int ancs_dsc_cb(uint16_t conn, const struct ble_gatt_error *error, uint16_t chr_val_handle,
                       const struct ble_gatt_dsc *dsc, void *arg)
{
    uint16_t *target = (uint16_t *)arg;
    if (error->status == 0 && dsc && ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) {
        *target = dsc->handle;
    } else if (error->status == BLE_HS_EDONE) {
        if (target == &ancs_ds_cccd) {
            // Next: the Notification Source CCCD
            ble_gattc_disc_all_dscs(conn, ancs_ns_val, ancs_chr_end(ancs_ns_def), ancs_dsc_cb, &ancs_ns_cccd);
        } else {
            // Both found: subscribe Data Source first, then Notification Source
            uint8_t on[2] = { 0x01, 0x00 };
            if (ancs_ds_cccd && ancs_ns_cccd) {
                ble_gattc_write_flat(conn, ancs_ds_cccd, on, sizeof(on), ancs_sub_ds_cb, NULL);
            } else {
                ESP_LOGW(TAG, "[ANCS] Missing CCCDs");
                ancs_finish();
            }
        }
    }
    return 0;
}

// End handle of a characteristic = next characteristic's definition - 1
static uint16_t ancs_chr_end(uint16_t def)
{
    uint16_t end = ancs_svc_end;
    uint16_t defs[3] = { ancs_ns_def, ancs_cp_def, ancs_ds_def };
    for (int i = 0; i < 3; i++) {
        if (defs[i] > def && defs[i] - 1 < end) end = defs[i] - 1;
    }
    return end;
}

static int ancs_chr_cb(uint16_t conn, const struct ble_gatt_error *error,
                       const struct ble_gatt_chr *chr, void *arg)
{
    if (error->status == 0 && chr) {
        if (ble_uuid_cmp(&chr->uuid.u, ANCS_NS_UUID) == 0) { ancs_ns_val = chr->val_handle; ancs_ns_def = chr->def_handle; }
        if (ble_uuid_cmp(&chr->uuid.u, ANCS_CP_UUID) == 0) { ancs_cp_val = chr->val_handle; ancs_cp_def = chr->def_handle; }
        if (ble_uuid_cmp(&chr->uuid.u, ANCS_DS_UUID) == 0) { ancs_ds_val = chr->val_handle; ancs_ds_def = chr->def_handle; }
    } else if (error->status == BLE_HS_EDONE) {
        if (!ancs_ns_val || !ancs_cp_val || !ancs_ds_val) {
            ESP_LOGW(TAG, "[ANCS] Characteristics missing");
            ancs_finish();
            return 0;
        }
        ancs_ds_cccd = ancs_ns_cccd = 0;
        ble_gattc_disc_all_dscs(conn, ancs_ds_val, ancs_chr_end(ancs_ds_def), ancs_dsc_cb, &ancs_ds_cccd);
    }
    return 0;
}

// Walk ALL of the phone's services (iOS answers "find service by UUID" badly
// for dynamically published services like ANCS) and pick ANCS out of the list.
static int ancs_svc_cb(uint16_t conn, const struct ble_gatt_error *error,
                       const struct ble_gatt_svc *svc, void *arg)
{
    if (error->status == 0 && svc) {
        char uuid_str[BLE_UUID_STR_LEN];
        ESP_LOGI(TAG, "[ANCS] Phone service %s (handles %u-%u)",
                 ble_uuid_to_str(&svc->uuid.u, uuid_str), svc->start_handle, svc->end_handle);
        if (ble_uuid_cmp(&svc->uuid.u, ANCS_SVC_UUID) == 0) {
            ancs_svc_start = svc->start_handle;
            ancs_svc_end = svc->end_handle;
        }
    } else if (error->status != 0 && error->status != BLE_HS_EDONE) {
        ESP_LOGW(TAG, "[ANCS] Service discovery error %d", error->status);
        ancs_finish();
    } else if (error->status == BLE_HS_EDONE) {
        if (!ancs_svc_start) {
            if (ancs_svc_retries < ANCS_SVC_MAX_RETRIES && ancs_retry_timer) {
                ancs_svc_retries++;
                ESP_LOGI(TAG, "[ANCS] Not published yet - retry %d/%d", ancs_svc_retries, ANCS_SVC_MAX_RETRIES);
                esp_timer_start_once(ancs_retry_timer, (uint64_t)ANCS_SVC_RETRY_MS * 1000ULL);
                return 0;
            }
            ESP_LOGW(TAG, "[ANCS] Not available. On the iPhone: Settings > Bluetooth > (i) SmartWatch > "
                          "turn on 'Share System Notifications'");
            ancs_finish();
            return 0;
        }
        ESP_LOGI(TAG, "[ANCS] Found Apple Notification Center Service - subscribing...");
        ancs_ns_val = ancs_cp_val = ancs_ds_val = 0;
        ancs_ns_def = ancs_cp_def = ancs_ds_def = 0;
        ble_gattc_disc_all_chrs(conn, ancs_svc_start, ancs_svc_end, ancs_chr_cb, NULL);
    }
    return 0;
}

static void ancs_retry_cb(void *arg)
{
    if (ancs_conn != BLE_HS_CONN_HANDLE_NONE && conn_authorized) {
        ancs_svc_start = ancs_svc_end = 0;
        ble_gattc_disc_all_svcs(ancs_conn, ancs_svc_cb, NULL);
    }
}

static void ancs_start(uint16_t conn)
{
    ancs_svc_retries = 0;
    ancs_conn = conn;
    ancs_work_n = 0;           // Rebuild from what the phone sends now
    ancs_cp_busy = false;
    ancs_rx_len = 0;
    ancs_svc_start = ancs_svc_end = 0;
    ancs_refreshing = true;
    ble_gattc_disc_all_svcs(conn, ancs_svc_cb, NULL);
}

static void ancs_on_disconnect(void)
{
    ancs_conn = BLE_HS_CONN_HANDLE_NONE;
    ancs_cp_busy = false;
    ancs_refreshing = false;
    if (ancs_settle_timer) esp_timer_stop(ancs_settle_timer);
    if (ancs_retry_timer) esp_timer_stop(ancs_retry_timer);
}

// Fetch finished, failed or timed out: drop the link if nothing else needs it
static void ancs_finish(void)
{
    ancs_refreshing = false;
    notif_fetch_pending = false;
    if (fetch_timer) esp_timer_stop(fetch_timer);
    if (!want_advertising()) {
        if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(active_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        } else {
            ble_gap_adv_stop();
        }
    }
}

static void fetch_timeout_cb(void *arg)
{
    if (notif_fetch_pending) {
        ESP_LOGW(TAG, "[ANCS] Phone not reachable - skipping notification refresh");
        ancs_finish();
    }
}

// ---- Public API ----
void ble_notif_refresh(void)
{
    if (!notif_enabled || bond_count() == 0) return;
    if (notif_fetch_pending || ancs_refreshing) return; // Already on it
    notif_fetch_pending = true;
    if (fetch_timer) {
        esp_timer_stop(fetch_timer);
        esp_timer_start_once(fetch_timer, (uint64_t)NOTIF_FETCH_TIMEOUT_MS * 1000ULL);
    }
    if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE && conn_authorized) {
        ancs_start(active_conn_handle);      // Already connected (e.g. Media app open)
    } else if (nimble_synced && active_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        start_advertising();                 // Let the phone reconnect
    }
}

void ble_notif_enable(bool on)
{
    notif_enabled = on;
    if (on) {
        ble_notif_refresh();
    } else if (notif_fetch_pending) {
        ancs_finish();
    }
}

void ble_notif_set_live(bool on)
{
    notif_live = on;
    if (on) {
        if (!notif_enabled || bond_count() == 0) return;
        // Already subscribed on this link: new notifications arrive by themselves
        if (ancs_conn != BLE_HS_CONN_HANDLE_NONE && ancs_conn == active_conn_handle) return;
        notif_fetch_pending = false; // Force a fresh fetch even if one was queued
        ble_notif_refresh();
    } else if (!ancs_refreshing && !want_advertising()) {
        // Left the app: hang up unless something else still needs the link
        if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(active_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        } else if (nimble_synced) {
            ble_gap_adv_stop();
        }
    }
}

bool ble_notif_is_live(void)
{
    return notif_live && ancs_conn != BLE_HS_CONN_HANDLE_NONE && !ancs_refreshing;
}

uint32_t ble_notif_age_s(void)
{
    if (!last_fetch_us) return UINT32_MAX;
    return (uint32_t)((esp_timer_get_time() - last_fetch_us) / 1000000LL);
}

int ble_notif_copy(ble_notif_t *out, int max)
{
    taskENTER_CRITICAL(&ancs_mux);
    int n = ancs_pub_n < max ? ancs_pub_n : max;
    memcpy(out, ancs_pub, sizeof(ble_notif_t) * n);
    taskEXIT_CRITICAL(&ancs_mux);
    return n;
}

int ble_notif_count(void)
{
    return ancs_pub_n;
}

uint32_t ble_notif_version(void)
{
    return ancs_version;
}

bool ble_notif_refreshing(void)
{
    return ancs_refreshing || (notif_fetch_pending && bond_count() > 0);
}

// ============================================================================
// BLE HID REPORT MAP: Report 1 = Media, Report 2 = Phone Calls
// ============================================================================
static const uint8_t hid_report_map[] = {
    // --- Report ID 1: Consumer Control (Media) ---
    0x05, 0x0C,        // Usage Page (Consumer)
    0x09, 0x01,        // Usage (Consumer Control)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x01,        //   Report ID (1)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x05,        //   Report Count (5)
    0x09, 0xCD,        //   Bit 0: Play/Pause
    0x09, 0xB5,        //   Bit 1: Scan Next Track
    0x09, 0xB6,        //   Bit 2: Scan Previous Track
    0x09, 0xE9,        //   Bit 3: Volume Increment
    0x09, 0xEA,        //   Bit 4: Volume Decrement
    0x81, 0x02,        //   Input (Data,Var,Abs)
    0x75, 0x03,        //   Report Size (3)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x03,        //   Input (Const,Var,Abs) - padding
    0xC0,              // End Collection

    // --- Report ID 2: Telephony (Calls) ---
    0x05, 0x0B,        // Usage Page (Telephony)
    0x09, 0x05,        // Usage (Headset)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x02,        //   Report ID (2)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x02,        //   Report Count (2)
    0x09, 0x20,        //   Bit 0: Hook Switch (Answer / End Call)
    0x09, 0x2F,        //   Bit 1: Phone Mute
    0x81, 0x02,        //   Input (Data,Var,Abs)
    0x75, 0x06,        //   Report Size (6)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x03,        //   Input (Const,Var,Abs) - padding
    0xC0               // End Collection
};

static const uint8_t hid_info_val[]        = { 0x11, 0x01, 0x00, 0x02 };
static const uint8_t hid_media_ref[]       = { 0x01, 0x01 }; // Report ID 1, Input
static const uint8_t hid_call_ref[]        = { 0x02, 0x01 }; // Report ID 2, Input
static const uint8_t dis_pnp_id[]          = { 0x02, 0xE5, 0x02, 0x01, 0x00, 0x01, 0x00 };

static int gatt_hid_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint16_t uuid = ble_uuid_u16(ctxt->chr ? ctxt->chr->uuid : ctxt->dsc->uuid);

    switch (uuid) {
        case HID_INFO_UUID:
            return os_mbuf_append(ctxt->om, hid_info_val, sizeof(hid_info_val)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        case HID_REPORT_MAP_UUID:
            return os_mbuf_append(ctxt->om, hid_report_map, sizeof(hid_report_map)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        case HID_REPORT_UUID: {
            uint8_t zero = 0;
            return os_mbuf_append(ctxt->om, &zero, sizeof(zero)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        case HID_REPORT_REF_UUID: {
            const uint8_t *ref = ((uintptr_t)arg == 2) ? hid_call_ref : hid_media_ref;
            return os_mbuf_append(ctxt->om, ref, 2) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        case DIS_PNP_ID_UUID:
            return os_mbuf_append(ctxt->om, dis_pnp_id, sizeof(dis_pnp_id)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        case HID_CTRL_PT_UUID:
            return 0;
        default:
            return BLE_ATT_ERR_UNLIKELY;
    }
}

static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(DIS_SVC_UUID),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(DIS_PNP_ID_UUID),
                .access_cb = gatt_hid_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            { 0 }
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(HID_SVC_UUID),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(HID_INFO_UUID),
                .access_cb = gatt_hid_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
            },
            {
                .uuid = BLE_UUID16_DECLARE(HID_REPORT_MAP_UUID),
                .access_cb = gatt_hid_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
            },
            {
                .uuid = BLE_UUID16_DECLARE(HID_CTRL_PT_UUID),
                .access_cb = gatt_hid_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC,
            },
            {
                // Report ID 1: Media Control
                .uuid = BLE_UUID16_DECLARE(HID_REPORT_UUID),
                .access_cb = gatt_hid_access_cb,
                .val_handle = &hid_media_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid = BLE_UUID16_DECLARE(HID_REPORT_REF_UUID),
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = gatt_hid_access_cb,
                        .arg = (void *)1,
                    },
                    { 0 }
                },
            },
            {
                // Report ID 2: Call Control
                .uuid = BLE_UUID16_DECLARE(HID_REPORT_UUID),
                .access_cb = gatt_hid_access_cb,
                .val_handle = &hid_call_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid = BLE_UUID16_DECLARE(HID_REPORT_REF_UUID),
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = gatt_hid_access_cb,
                        .arg = (void *)2,
                    },
                    { 0 }
                },
            },
            { 0 }
        },
    },
    { 0 }
};

// ============================================================================
// ADVERTISING & CTS CLIENT
// ============================================================================
// Apple Notification Center Service, listed as a "service solicitation" in our
// advertisement: this is how iOS learns the watch wants notifications (it then
// offers ANCS to us and shows "Share System Notifications" for the accessory).
static const ble_uuid128_t ancs_solicit_uuid = BLE_UUID128_INIT(
    0xD0, 0x00, 0x2D, 0x12, 0x1E, 0x4B, 0x0F, 0xA4, 0x99, 0x4E, 0xCE, 0xB5, 0x31, 0xF4, 0x05, 0x79);

static void start_advertising(void)
{
    // Advertisement (max 31 bytes): flags 3 + HID UUID 4 + ANCS solicitation 18 = 25
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids16 = (ble_uuid16_t[]){ BLE_UUID16_INIT(HID_SVC_UUID) };
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    fields.sol_uuids128 = &ancs_solicit_uuid;
    fields.sol_num_uuids128 = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error setting adv fields: %d", rc);
        return;
    }

    // Scan response: name + appearance (watch icon on the phone)
    struct ble_hs_adv_fields rsp = {0};
    rsp.name = (uint8_t *)DEVICE_NAME;
    rsp.name_len = strlen(DEVICE_NAME);
    rsp.name_is_complete = 1;
    rsp.appearance = 0x03C0;
    rsp.appearance_is_present = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error setting scan response: %d", rc);
        return;
    }

    struct ble_gap_adv_params adv_params = {0};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, ble_gap_event_cb, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "Error starting adv: %d", rc);
    } else {
        ESP_LOGI(TAG, "Advertising as '%s' (HID)...", DEVICE_NAME);
    }
}

// Time sync finished (or wasn't possible): continue with notifications, or hang up
static void cts_done(uint16_t conn_handle)
{
    sync_active = false;
    if ((notif_fetch_pending || (notif_live && notif_enabled)) && conn_authorized) {
        ancs_start(conn_handle);
    } else if (!want_advertising()) {
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}


static int cts_read_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                       struct ble_gatt_attr *attr, void *arg)
{
    if (error->status != 0 || attr == NULL) {
        ESP_LOGE(TAG, "CTS read failed (status=%d)", error->status);
        cts_done(conn_handle);
        return 0;
    }

    uint8_t data[10] = {0};
    if (OS_MBUF_PKTLEN(attr->om) < 7) {
        cts_done(conn_handle);
        return 0;
    }
    os_mbuf_copydata(attr->om, 0, sizeof(data), data);

    struct tm t = {
        .tm_year  = (data[0] | (data[1] << 8)) - 1900,
        .tm_mon   = data[2] - 1,
        .tm_mday  = data[3],
        .tm_hour  = data[4],
        .tm_min   = data[5],
        .tm_sec   = data[6],
        .tm_isdst = -1
    };

    struct timeval tv = { .tv_sec = mktime(&t), .tv_usec = 0 };
    settimeofday(&tv, NULL);
    last_sync_time = tv.tv_sec;

    ESP_LOGI(TAG, ">>> TIME SYNCED: %04u-%02u-%02u %02u:%02u:%02u <<<",
             (data[0] | (data[1] << 8)), data[2], data[3], data[4], data[5], data[6]);

    cts_done(conn_handle);
    return 0;
}

static int cts_chr_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                           const struct ble_gatt_chr *chr, void *arg)
{
    if (error->status == 0 && chr != NULL) {
        cts_chr_val_handle = chr->val_handle;
    } else if (error->status == BLE_HS_EDONE) {
        if (cts_chr_val_handle != 0) {
            ble_gattc_read(conn_handle, cts_chr_val_handle, cts_read_cb, NULL);
        } else {
            cts_done(conn_handle);
        }
    } else if (error->status != 0) {
        cts_done(conn_handle);
    }
    return 0;
}

static int cts_svc_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                           const struct ble_gatt_svc *svc, void *arg)
{
    if (error->status == 0 && svc != NULL) {
        cts_svc_start = svc->start_handle;
        cts_svc_end   = svc->end_handle;
    } else if (error->status == BLE_HS_EDONE && cts_svc_start != 0) {
        cts_chr_val_handle = 0;
        ble_gattc_disc_chrs_by_uuid(conn_handle, cts_svc_start, cts_svc_end,
                                    BLE_UUID16_DECLARE(CTS_CHR_UUID),
                                    cts_chr_disc_cb, NULL);
    } else if (error->status != 0) {
        cts_done(conn_handle); // No time service: go straight to notifications
    }
    return 0;
}

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                active_conn_handle = event->connect.conn_handle;
                conn_authorized = false;
                conn_bonds_before = bond_count();
                conn_may_pair = pairing_allowed_now();
                ESP_LOGI(TAG, "Device connected (%s) - checking it is a paired phone...",
                         conn_may_pair ? "pairing allowed" : "bonded phones only");
                if (auth_timer) {
                    esp_timer_stop(auth_timer);
                    esp_timer_start_once(auth_timer, (uint64_t)AUTH_TIMEOUT_MS * 1000ULL);
                }
                ble_gap_security_initiate(active_conn_handle);
            } else if (want_advertising()) {
                start_advertising();
            }
            break;

        case BLE_GAP_EVENT_ENC_CHANGE: {
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->enc_change.conn_handle, &desc) != 0) {
                break;
            }
            if (event->enc_change.status != 0 || !desc.sec_state.encrypted) {
                ESP_LOGW(TAG, "Encryption failed (status=%d) -> disconnecting", event->enc_change.status);
                ble_gap_terminate(event->enc_change.conn_handle, BLE_ERR_AUTH_FAIL);
                break;
            }

            bool new_bond = bond_count() > conn_bonds_before;
            if (new_bond && !conn_may_pair) {
                // A stranger just paired outside the pairing window: undo it and drop them
                ESP_LOGW(TAG, "Unexpected new pairing -> deleting bond and disconnecting");
                ble_store_util_delete_peer(&desc.peer_id_addr);
                ble_gap_terminate(event->enc_change.conn_handle, BLE_ERR_AUTH_FAIL);
                break;
            }
            if (!desc.sec_state.bonded) {
                ESP_LOGW(TAG, "Link is not bonded -> disconnecting");
                ble_gap_terminate(event->enc_change.conn_handle, BLE_ERR_AUTH_FAIL);
                break;
            }

            conn_authorized = true;
            if (auth_timer) esp_timer_stop(auth_timer);
            if (new_bond) {
                last_pair_time = time(NULL);
                ESP_LOGI(TAG, ">>> New phone paired! <<<");
                pair_window_close();
            }
            ESP_LOGI(TAG, "Trusted phone connected (encrypted + bonded). Ready for HID & CTS.");

            cts_svc_start = 0;
            cts_svc_end   = 0;
            ble_gattc_disc_svc_by_uuid(event->enc_change.conn_handle,
                                       BLE_UUID16_DECLARE(CTS_SVC_UUID),
                                       cts_svc_disc_cb, NULL);
            break;
        }

        case BLE_GAP_EVENT_NOTIFY_RX:
            ancs_on_notify_rx(event->notify_rx.attr_handle, event->notify_rx.om);
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            active_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            conn_authorized = false;
            ancs_on_disconnect();
            if (auth_timer) esp_timer_stop(auth_timer);
            ESP_LOGI(TAG, "Device disconnected.");
            if (want_advertising()) {
                start_advertising();
            }
            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            if (want_advertising() && active_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
                start_advertising();
            }
            break;

        case BLE_GAP_EVENT_REPEAT_PAIRING: {
            // A known phone wants to pair again (e.g. it "forgot" the watch).
            // Only allow replacing a bond while pairing is allowed.
            if (!conn_may_pair) {
                ESP_LOGW(TAG, "Re-pairing attempt outside pairing window -> ignored");
                return BLE_GAP_REPEAT_PAIRING_IGNORE;
            }
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
                ble_store_util_delete_peer(&desc.peer_id_addr);
                conn_bonds_before = bond_count(); // So the fresh bond counts as "new"
            }
            return BLE_GAP_REPEAT_PAIRING_RETRY;
        }

        default:
            break;
    }
    return 0;
}

static void ble_on_sync(void)
{
    // Privacy: advertise with a Resolvable Private Address that the controller
    // rotates every CONFIG_BT_NIMBLE_RPA_TIMEOUT seconds (15 min). Bonded phones
    // still recognise the watch through the IRK they received when pairing.
    if (BLE_PRIVACY_ENABLED && ble_hs_id_infer_auto(1, &own_addr_type) == 0) {
        ESP_LOGI(TAG, "Privacy ON: using rotating private address (type %d)", own_addr_type);
    } else {
        ble_hs_id_infer_auto(0, &own_addr_type);
        ESP_LOGI(TAG, "Using fixed identity address (privacy %s)", BLE_PRIVACY_ENABLED ? "unavailable" : "off");
    }
    nimble_synced = true;
    if (want_advertising()) {
        start_advertising();
    }
}

static void ble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// ============================================================================
// PUBLIC API
// ============================================================================
esp_err_t ble_time_sync_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(nimble_port_init());

    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist   = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr; // Bond list full -> drop the oldest

    const esp_timer_create_args_t auth_args = { .callback = auth_timeout_cb, .name = "ble_auth" };
    const esp_timer_create_args_t pair_args = { .callback = pair_timeout_cb, .name = "ble_pair" };
    esp_timer_create(&auth_args, &auth_timer);
    esp_timer_create(&pair_args, &pair_timer);
    const esp_timer_create_args_t settle_args = { .callback = ancs_settle_cb, .name = "ancs_settle" };
    esp_timer_create(&settle_args, &ancs_settle_timer);
    const esp_timer_create_args_t fetch_args = { .callback = fetch_timeout_cb, .name = "ancs_fetch" };
    esp_timer_create(&fetch_args, &fetch_timer);
    const esp_timer_create_args_t retry_args = { .callback = ancs_retry_cb, .name = "ancs_retry" };
    esp_timer_create(&retry_args, &ancs_retry_timer);
    ble_att_set_preferred_mtu(185); // Bigger packets -> fewer round trips for notification text

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(gatt_svr_svcs) == 0 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(ble_gatts_add_svcs(gatt_svr_svcs) == 0 ? ESP_OK : ESP_FAIL);

    ble_svc_gap_device_name_set(DEVICE_NAME);
    ble_store_config_init();

    nimble_port_freertos_init(ble_host_task);
    return ESP_OK;
}

esp_err_t ble_time_sync_start(void)
{
    keep_alive_hid = false;
    sync_active = true;
    if (nimble_synced && active_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        start_advertising();
    } else if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE && conn_authorized) {
        // Phone already connected and trusted: read its time right away
        cts_svc_start = 0;
        cts_svc_end   = 0;
        ble_gattc_disc_svc_by_uuid(active_conn_handle, BLE_UUID16_DECLARE(CTS_SVC_UUID),
                                   cts_svc_disc_cb, NULL);
    }
    return ESP_OK;
}

void ble_time_sync_stop(void)
{
    sync_active = false;
    if (!want_advertising()) {
        ble_gap_adv_stop();
        if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(active_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
}

bool ble_time_sync_is_active(void)
{
    return sync_active;
}

time_t ble_time_sync_last_success(void)
{
    return last_sync_time;
}

esp_err_t ble_hid_mode_start(void)
{
    keep_alive_hid = true;
    if (nimble_synced && active_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        start_advertising();
    }
    return ESP_OK;
}

void ble_hid_mode_stop(void)
{
    keep_alive_hid = false;
    sync_active = false;
    if (want_advertising()) {
        return; // Still needed (pairing window / notifications): keep advertising and the link
    }
    ble_gap_adv_stop();
    if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(active_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

bool ble_hid_is_connected(void)
{
    return (active_conn_handle != BLE_HS_CONN_HANDLE_NONE) && conn_authorized;
}

esp_err_t ble_hid_send_key(ble_hid_key_t key)
{
    if (active_conn_handle == BLE_HS_CONN_HANDLE_NONE || !conn_authorized) {
        ESP_LOGW(TAG, "HID key ignored - no trusted phone connected.");
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t handle = hid_media_val_handle;
    uint8_t mask = 0;

    switch (key) {
        case BLE_HID_PLAY_PAUSE:      mask = (1 << 0); break;
        case BLE_HID_NEXT_TRACK:      mask = (1 << 1); break;
        case BLE_HID_PREV_TRACK:      mask = (1 << 2); break;
        case BLE_HID_VOL_UP:          mask = (1 << 3); break;
        case BLE_HID_VOL_DOWN:        mask = (1 << 4); break;
        case BLE_HID_CALL_ANSWER_END: handle = hid_call_val_handle; mask = (1 << 0); break;
        case BLE_HID_CALL_MUTE:       handle = hid_call_val_handle; mask = (1 << 1); break;
        default: return ESP_ERR_INVALID_ARG;
    }

    // Press
    struct os_mbuf *om_press = ble_hs_mbuf_from_flat(&mask, 1);
    if (!om_press) return ESP_ERR_NO_MEM;
    int rc = ble_gatts_notify_custom(active_conn_handle, handle, om_press);
    if (rc != 0) return ESP_FAIL;

    vTaskDelay(pdMS_TO_TICKS(30));

    // Release
    uint8_t release = 0;
    struct os_mbuf *om_rel = ble_hs_mbuf_from_flat(&release, 1);
    if (!om_rel) return ESP_ERR_NO_MEM;
    rc = ble_gatts_notify_custom(active_conn_handle, handle, om_rel);

    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

// ============================================================================
// PAIRING MANAGEMENT (used by Settings)
// ============================================================================
esp_err_t ble_pair_new_phone(uint32_t seconds)
{
    pairing_window = true;
    pairing_deadline_us = esp_timer_get_time() + (int64_t)seconds * 1000000LL;
    if (pair_timer) {
        esp_timer_stop(pair_timer);
        esp_timer_start_once(pair_timer, (uint64_t)seconds * 1000000ULL);
    }
    ESP_LOGI(TAG, "Pairing window open for %lu s - pair 'SmartWatch' from your phone's Bluetooth settings",
             (unsigned long)seconds);
    if (nimble_synced && active_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        start_advertising();
    }
    return ESP_OK;
}

void ble_pair_cancel(void)
{
    if (pair_timer) esp_timer_stop(pair_timer);
    pair_window_close();
}

int ble_pairing_seconds_left(void)
{
    if (!pairing_window) return 0;
    int64_t left = pairing_deadline_us - esp_timer_get_time();
    return left > 0 ? (int)((left + 999999LL) / 1000000LL) : 0;
}

int ble_bonded_count(void)
{
    return bond_count();
}

time_t ble_last_pair_time(void)
{
    return last_pair_time;
}

void ble_forget_all_phones(void)
{
    if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(active_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
    ble_store_clear(); // Deletes every bond (also forget "SmartWatch" on the phone)
    last_pair_time = 0;
    ESP_LOGW(TAG, "All paired phones forgotten");
}

void ble_prepare_sleep(void)
{
    notif_enabled = false;
    notif_fetch_pending = false;
    sync_active = false;
    keep_alive_hid = false;
    ble_gap_adv_stop();
    if (active_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(active_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        vTaskDelay(pdMS_TO_TICKS(100)); // Let the phone see a clean disconnect
    }
}
