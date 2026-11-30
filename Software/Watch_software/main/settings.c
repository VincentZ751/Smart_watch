#include "settings.h"
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "SETTINGS";

static const uint32_t timeout_ms_table[SETTINGS_TIMEOUT_COUNT] = { 15000, 30000, 60000, 180000, 300000 };
static const char *timeout_labels[SETTINGS_TIMEOUT_COUNT]      = { "15 s", "30 s", "1 min", "3 min", "5 min" };
static const uint8_t brightness_table[SETTINGS_BRIGHTNESS_COUNT] = { 25, 50, 75, 100 };
static const uint32_t hold_ms_table[SETTINGS_HOLD_COUNT]       = { 400, 600, 900 };
static const char *hold_labels[SETTINGS_HOLD_COUNT]            = { "0.4 s", "0.6 s", "0.9 s" };
static const char *dtap_labels[DTAP_COUNT]                     = { "Off", "Select", "Back" };

static watch_settings_t s_settings = {
    .use_24h        = false,
    .raise_wake     = true,
    .timeout_idx    = 3,   // 3 min (same as the old fixed timeout)
    .brightness_idx = 3,   // 100 %
    .dtap_action    = DTAP_SELECT,
    .flip_updn      = false,
    .hold_idx       = 1,   // 0.6 s (the original long-press time)
    .alarm_on       = false,
    .alarm_hour     = 7,
    .alarm_min      = 0,
    .notifications  = true,
    .wk_work_idx    = 2,   // 40 s
    .wk_rest_idx    = 2,   // 20 s
    .wk_rounds      = 8,
};

static const uint16_t wk_work_table[WK_WORK_COUNT] = { 20, 30, 40, 45, 60, 90, 120 };
static const uint16_t wk_rest_table[WK_REST_COUNT] = { 10, 15, 20, 30, 45, 60 };

void settings_load(void)
{
    nvs_handle_t h;
    if (nvs_open("settings", NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "No saved settings, using defaults");
        return;
    }

    uint8_t v;
    if (nvs_get_u8(h, "use_24h", &v) == ESP_OK)    s_settings.use_24h = v;
    if (nvs_get_u8(h, "raise_wake", &v) == ESP_OK) s_settings.raise_wake = v;
    if (nvs_get_u8(h, "timeout", &v) == ESP_OK && v < SETTINGS_TIMEOUT_COUNT)       s_settings.timeout_idx = v;
    if (nvs_get_u8(h, "bright", &v) == ESP_OK && v < SETTINGS_BRIGHTNESS_COUNT)     s_settings.brightness_idx = v;
    if (nvs_get_u8(h, "dtap", &v) == ESP_OK && v < DTAP_COUNT)                      s_settings.dtap_action = v;
    if (nvs_get_u8(h, "flip", &v) == ESP_OK)                                        s_settings.flip_updn = v;
    if (nvs_get_u8(h, "hold", &v) == ESP_OK && v < SETTINGS_HOLD_COUNT)             s_settings.hold_idx = v;
    if (nvs_get_u8(h, "alm_on", &v) == ESP_OK)                                      s_settings.alarm_on = v;
    if (nvs_get_u8(h, "alm_h", &v) == ESP_OK && v < 24)                             s_settings.alarm_hour = v;
    if (nvs_get_u8(h, "alm_m", &v) == ESP_OK && v < 60)                             s_settings.alarm_min = v;
    if (nvs_get_u8(h, "notif", &v) == ESP_OK)                                       s_settings.notifications = v;
    if (nvs_get_u8(h, "ntf_show", &v) == ESP_OK && v < NOTIF_SHOW_COUNT)            s_settings.notif_show = v;
    if (nvs_get_u8(h, "wk_work", &v) == ESP_OK && v < WK_WORK_COUNT)                s_settings.wk_work_idx = v;
    if (nvs_get_u8(h, "wk_rest", &v) == ESP_OK && v < WK_REST_COUNT)                s_settings.wk_rest_idx = v;
    if (nvs_get_u8(h, "wk_rnds", &v) == ESP_OK && v >= 1 && v <= 20)                s_settings.wk_rounds = v;
    size_t olen = sizeof(s_settings.app_order);
    if (nvs_get_blob(h, "app_order", s_settings.app_order, &olen) == ESP_OK) {
        s_settings.app_order_n = (uint8_t)olen;
    }
    nvs_close(h);

    ESP_LOGI(TAG, "Loaded: %s, raise-wake %s, timeout %s, brightness %u%%",
             s_settings.use_24h ? "24h" : "12h", s_settings.raise_wake ? "ON" : "OFF",
             settings_timeout_label(), settings_brightness_pct());
}

void settings_save(void)
{
    nvs_handle_t h;
    if (nvs_open("settings", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS for write");
        return;
    }
    nvs_set_u8(h, "use_24h", s_settings.use_24h);
    nvs_set_u8(h, "raise_wake", s_settings.raise_wake);
    nvs_set_u8(h, "timeout", s_settings.timeout_idx);
    nvs_set_u8(h, "bright", s_settings.brightness_idx);
    nvs_set_u8(h, "dtap", s_settings.dtap_action);
    nvs_set_u8(h, "flip", s_settings.flip_updn);
    nvs_set_u8(h, "hold", s_settings.hold_idx);
    nvs_set_u8(h, "alm_on", s_settings.alarm_on);
    nvs_set_u8(h, "alm_h", s_settings.alarm_hour);
    nvs_set_u8(h, "alm_m", s_settings.alarm_min);
    nvs_set_u8(h, "notif", s_settings.notifications);
    nvs_set_u8(h, "ntf_show", s_settings.notif_show);
    nvs_set_u8(h, "wk_work", s_settings.wk_work_idx);
    nvs_set_u8(h, "wk_rest", s_settings.wk_rest_idx);
    nvs_set_u8(h, "wk_rnds", s_settings.wk_rounds);
    if (s_settings.app_order_n) {
        nvs_set_blob(h, "app_order", s_settings.app_order, s_settings.app_order_n);
    }
    if (nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "NVS commit failed");
    }
    nvs_close(h);
}

watch_settings_t *settings_get(void)
{
    return &s_settings;
}

uint32_t settings_timeout_ms(void)
{
    return timeout_ms_table[s_settings.timeout_idx];
}

const char *settings_timeout_label(void)
{
    return timeout_labels[s_settings.timeout_idx];
}

uint8_t settings_brightness_pct(void)
{
    return brightness_table[s_settings.brightness_idx];
}

uint32_t settings_hold_ms(void)
{
    return hold_ms_table[s_settings.hold_idx];
}

const char *settings_hold_label(void)
{
    return hold_labels[s_settings.hold_idx];
}

const char *settings_dtap_label(void)
{
    return dtap_labels[s_settings.dtap_action];
}

uint16_t settings_wk_work_s(void)
{
    return wk_work_table[s_settings.wk_work_idx];
}

uint16_t settings_wk_rest_s(void)
{
    return wk_rest_table[s_settings.wk_rest_idx];
}

const char *settings_notif_show_label(void)
{
    static const char *labels[NOTIF_SHOW_COUNT] = { "All", "Unseen", "Last 2h" };
    return labels[s_settings.notif_show < NOTIF_SHOW_COUNT ? s_settings.notif_show : 0];
}
