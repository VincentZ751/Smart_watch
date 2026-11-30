#include "watch_apps.h"
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rtc_time.h"
#include "esp_attr.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "board_pins.h"
#include "settings.h"
#include "alert.h"
#include "ir_transceiver.h"
#include "ble_time_sync.h"
#include "display_st7789.h"
#include "ui_assets.h"
#include "esp_random.h"
#include <math.h>

static const char *TAG = "WATCH_APPS";

// Shared state
static sleep_request_cb_t on_sleep_request = NULL;

// ============================================================================
// SHARED UI (Apple-style): HEADER, STATUS (time top-right), TIME HELPERS
// ============================================================================
// Layout: header row y = 0..31  ->  [App name (app color)]  [countdown]  [9:41]
//         content starts at UI_CONTENT_Y
#define UI_HEADER_Y     6
#define UI_CONTENT_Y    34
#define UI_TIME_BOX_X   166           // Time is right-aligned inside 166..228 ("12:59" = 58 px)
#define UI_TIME_BOX_W   62
#define UI_MARGIN       12

static bool status_dirty = true;     // Screen was cleared -> status must be redrawn
static int  status_last_min = -1;
static int  status_last_timer_s = -1;
static bool status_last_24h = false;
static int  status_title_w = 0;      // Width of the app name (0 = home screen)

static int timers_status_seconds(void); // From the Timers app (-1 = no countdown running)
static bool wk_running(void);           // Workout in progress (keeps the screen on)
static bool sn_running(void);           // Snake game in progress (keeps the screen on)
static bool status_hidden = false;      // Full-screen apps (Flashlight) hide the clock

// App registry / order (defined in the app manager at the end of this file)
static int reg_count(void);
static const watch_app_t *reg_app(int id);
static int app_order_id(int pos);
static void app_order_save(const int *ids, int n);

static void ui_clear_screen(void)
{
    display_fill_color(COLOR_BLACK);
    status_dirty = true;
    status_title_w = 0;
    status_hidden = false;
}

static void ui_hide_status(void)
{
    status_hidden = true;
}

// App name top-left in the app's color (Apple style). NULL = home screen.
static void ui_header(const char *title, uint16_t color)
{
    status_title_w = 0;
    if (title) {
        display_text(UI_MARGIN, UI_HEADER_Y, title, &font_m18, color, COLOR_BLACK);
        status_title_w = display_text_width(&font_m18, title);
    }
    status_dirty = true;
}

// Short clock for the header: "9:41" (12h, Apple style) or "21:41" (24h)
static void format_clock_short(const struct tm *t, char *buf, size_t len)
{
    if (settings_get()->use_24h) {
        snprintf(buf, len, "%02d:%02d", t->tm_hour, t->tm_min);
    } else {
        int h = t->tm_hour % 12;
        if (h == 0) h = 12;
        snprintf(buf, len, "%d:%02d", h, t->tm_min);
    }
}

// Full clock with AM/PM, for places with room (e.g. "Synced 9:41 PM")
static void format_clock(const struct tm *t, char *buf, size_t len)
{
    if (settings_get()->use_24h) {
        snprintf(buf, len, "%02d:%02d", t->tm_hour, t->tm_min);
    } else {
        int h = t->tm_hour % 12;
        if (h == 0) h = 12;
        snprintf(buf, len, "%d:%02d %s", h, t->tm_min, (t->tm_hour >= 12) ? "PM" : "AM");
    }
}

static void status_bar_update(void)
{
    time_t now;
    struct tm t;
    time(&now);
    localtime_r(&now, &t);

    if (status_hidden) return;

    bool use_24h = settings_get()->use_24h;
    int timer_s = timers_status_seconds();

    if (!status_dirty && use_24h == status_last_24h &&
        t.tm_min == status_last_min && timer_s == status_last_timer_s) {
        return; // Nothing changed
    }

    char buf[16];
    format_clock_short(&t, buf, sizeof(buf));
    display_text_box(UI_TIME_BOX_X, UI_HEADER_Y, UI_TIME_BOX_W, buf, &font_m18,
                     COLOR_WHITE, COLOR_BLACK, ALIGN_RIGHT);

    // Running countdown in orange: big on the home screen, small next to the app name in apps
    const font_t *tf = status_title_w ? &font_s14 : &font_m18;
    int tx = status_title_w ? (UI_MARGIN + status_title_w + 8) : UI_MARGIN;
    int ty = status_title_w ? (UI_HEADER_Y + 3) : UI_HEADER_Y;
    int tw = UI_TIME_BOX_X - 4 - tx;
    if (tw > 20) {
        if (timer_s >= 0) {
            int m = timer_s / 60;
            if (m > 99) m = 99;
            snprintf(buf, sizeof(buf), "%d:%02d", m, timer_s % 60);
            display_text_box(tx, ty, tw, buf, tf, UI_ORANGE, COLOR_BLACK, ALIGN_LEFT);
        } else if (status_last_timer_s >= 0 && !status_dirty) {
            display_fill_rect(tx, ty, tw, tf->line_h, COLOR_BLACK);
        }
    }

    status_dirty = false;
    status_last_min = t.tm_min;
    status_last_timer_s = timer_s;
    status_last_24h = use_24h;
}

// UP/DOWN press, hold, or auto-repeat (used by scrolling lists)
static bool ui_is_nav(btn_event_t evt)
{
    return (evt.id == BTN_UP || evt.id == BTN_DOWN) &&
           (evt.type == BTN_EVENT_SHORT || evt.type == BTN_EVENT_LONG || evt.type == BTN_EVENT_REPEAT);
}

// Finish a UI update: refresh the header, then push changed rows to the panel
static void ui_commit(void)
{
    status_bar_update();
    display_flush();
}

// Rounded "pill" button with centered label
static void ui_pill(int x, int y, int w, int h, const char *label, uint16_t fill, uint16_t text)
{
    display_fill_round_rect(x, y, w, h, h / 2, fill, COLOR_BLACK);
    int ty = y + (h - font_m18.line_h) / 2;
    display_text_box(x + h / 2, ty, w - h, label, &font_m18, text, fill, ALIGN_CENTER);
}

// Small gray hint line at the bottom of the screen
static void ui_hint(const char *text)
{
    display_text_box(0, LCD_HEIGHT - font_s14.line_h - 2, LCD_WIDTH, text, &font_s14,
                     UI_GRAY2, COLOR_BLACK, ALIGN_CENTER);
}

// Dim a color to ~25 % (used for Apple-style tinted button backgrounds)
static uint16_t ui_tint(uint16_t c)
{
    uint16_t r = ((c >> 11) & 0x1F) >> 2, g = ((c >> 5) & 0x3F) >> 2, b = (c & 0x1F) >> 2;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

// Copy `src` into `dst`, cutting it with "..." so it fits in max_w pixels
static void ui_fit_text(const font_t *f, const char *src, int max_w, char *dst, size_t len)
{
    snprintf(dst, len, "%s", src);
    if (display_text_width(f, dst) <= max_w) return;
    size_t n = strlen(dst);
    while (n > 0) {
        n--;
        dst[n] = '\0';
        char tmp[160];
        snprintf(tmp, sizeof(tmp), "%s...", dst);
        if (display_text_width(f, tmp) <= max_w) {
            snprintf(dst, len, "%s", tmp);
            return;
        }
    }
}

// Word-wrap `text` into lines of at most w pixels. Returns the y after the last line.
// Word-wrapped text. Skips the first `skip` lines, draws up to max_lines, and
// (if total != NULL) reports how many lines the whole text needs. With
// total == NULL the last drawn line ends in "..." when text is left over.
static int ui_draw_wrapped_ex(int x, int y, int w, const char *text, const font_t *f,
                              uint16_t fg, uint16_t bg, int skip, int max_lines, int *total)
{
    char line[96];
    const char *p = text;
    int lines = 0, drawn = 0;
    while (*p && (total || lines < skip + max_lines)) {
        while (*p == ' ' || *p == '\n') p++;
        if (!*p) break;
        int len = 0, last_space = -1;
        while (p[len] && p[len] != '\n' && len < (int)sizeof(line) - 1) {
            line[len] = p[len];
            line[len + 1] = '\0';
            if (display_text_width(f, line) > w) break;
            if (p[len] == ' ') last_space = len;
            len++;
        }
        int take = len;
        if (p[len] && p[len] != '\n' && last_space > 0) take = last_space; // Break at a space
        if (take == 0) take = 1;
        memcpy(line, p, take);
        line[take] = '\0';
        if (lines >= skip && drawn < max_lines) {
            if (!total && drawn == max_lines - 1 && p[take]) {
                char fitted[sizeof(line)];
                ui_fit_text(f, p, w, fitted, sizeof(fitted)); // Last line: end with "..."
                snprintf(line, sizeof(line), "%s", fitted);
            }
            display_text_box(x, y, w, line, f, fg, bg, ALIGN_LEFT);
            y += f->line_h;
            drawn++;
        }
        lines++;
        p += take;
    }
    if (total) *total = lines;
    return y;
}

static int ui_draw_wrapped(int x, int y, int w, const char *text, const font_t *f,
                           uint16_t fg, uint16_t bg, int max_lines)
{
    return ui_draw_wrapped_ex(x, y, w, text, f, fg, bg, 0, max_lines, NULL);
}

static void rtc_ensure_valid_time(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);

    // Seed a default time only on cold boot (1970). Deep Sleep keeps the RTC ticking.
    if (tv.tv_sec < 1700000000) {
        struct tm t = {
            .tm_year = 2026 - 1900,
            .tm_mon  = 10,   // November (0-indexed)
            .tm_mday = 23,
            .tm_hour = 12,
            .tm_min  = 0,
            .tm_sec  = 0,
            .tm_isdst = -1
        };
        tv.tv_sec = mktime(&t);
        tv.tv_usec = 0;
        settimeofday(&tv, NULL);
    }
}

static void time_adjust(int delta_hours, int delta_mins)
{
    time_t now;
    struct tm t;
    time(&now);
    localtime_r(&now, &t);

    if (delta_hours) {
        t.tm_hour = (t.tm_hour + delta_hours + 24) % 24;
    }
    if (delta_mins) {
        t.tm_min = (t.tm_min + delta_mins + 60) % 60;
        t.tm_sec = 0;
    }
    t.tm_isdst = -1;

    struct timeval tv = { .tv_sec = mktime(&t), .tv_usec = 0 };
    settimeofday(&tv, NULL);
}

// Monotonic microseconds that keep counting through deep sleep and are NOT
// affected by setting the clock / BLE time sync. Used by stopwatch & timer.
static inline uint64_t mono_us(void)
{
    return esp_rtc_get_time_us();
}


// ============================================================================
// APP: TIMERS (STOPWATCH + COUNTDOWN TIMER)
// ============================================================================
// All state lives in RTC memory and uses a monotonic clock, so the stopwatch
// keeps running and the countdown keeps counting while the watch deep-sleeps.
// When the countdown is running, main.c arms a deep-sleep timer wake for it.
//
// Buttons:
//   Hold UP          : switch Stopwatch <-> Timer
//   Stopwatch  SEL   : start / stop          DOWN : lap (running) / reset (stopped)
//   Timer      SEL   : start / pause / resume
//              UP/DN : +1 / -1 min (when not running)   DOWN while paused: reset
//   Ringing    any button dismisses
//   Double-tap = same as SELECT
// ============================================================================
#define SW_MAX_LAPS        3
#define TIMER_DEFAULT_S    (5 * 60)
#define TIMER_MAX_MIN      99
#define RING_DURATION_US   (30ULL * 1000000ULL)  // Auto-stop ringing after 30 s

typedef enum { TM_IDLE = 0, TM_RUNNING, TM_PAUSED, TM_RINGING } timer_state_t;

// --- RTC memory (survives deep sleep, reset on power loss) ---
RTC_DATA_ATTR static bool     tmr_mode_is_timer = false;
RTC_DATA_ATTR static bool     sw_running = false;
RTC_DATA_ATTR static uint64_t sw_start_us = 0;    // mono time of last start
RTC_DATA_ATTR static uint64_t sw_accum_us = 0;    // time banked before last start
RTC_DATA_ATTR static uint64_t sw_laps[SW_MAX_LAPS] = {0}; // total elapsed at each lap (newest first)
RTC_DATA_ATTR static int      sw_lap_count = 0;
RTC_DATA_ATTR static uint8_t  tm_state = TM_IDLE;
RTC_DATA_ATTR static uint32_t tm_set_s = TIMER_DEFAULT_S;
RTC_DATA_ATTR static uint64_t tm_end_us = 0;      // mono time it rings (RUNNING)
RTC_DATA_ATTR static uint64_t tm_left_us = 0;     // remaining when PAUSED

// --- Regular RAM (display caching) ---
static uint64_t ring_start_us = 0;
static uint32_t tmr_redraw_ms = 0;
static char     tmr_last_big[16] = "";
static int      tmr_last_ring_phase = -1;

static uint64_t sw_elapsed_us(void)
{
    return sw_accum_us + (sw_running ? (mono_us() - sw_start_us) : 0);
}

static uint64_t tm_remaining_us(void)
{
    switch (tm_state) {
        case TM_RUNNING: {
            uint64_t now = mono_us();
            return (now >= tm_end_us) ? 0 : (tm_end_us - now);
        }
        case TM_PAUSED:  return tm_left_us;
        case TM_RINGING: return 0;
        default:         return (uint64_t)tm_set_s * 1000000ULL;
    }
}

static void fmt_stopwatch(uint64_t us, char *buf, size_t len)
{
    uint32_t tenths = (uint32_t)(us / 100000ULL);
    uint32_t s = tenths / 10;
    if (s >= 3600) {
        snprintf(buf, len, "%lu:%02lu:%02lu", (unsigned long)(s / 3600),
                 (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
    } else {
        snprintf(buf, len, "%02lu:%02lu.%lu", (unsigned long)(s / 60),
                 (unsigned long)(s % 60), (unsigned long)(tenths % 10));
    }
}

static void fmt_timer(uint64_t us, char *buf, size_t len)
{
    uint32_t s = (uint32_t)((us + 999999ULL) / 1000000ULL); // Round up: shows 00:01 until it hits 0
    snprintf(buf, len, "%02lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
}

// ---- Public hooks used by the status bar, app manager and main.c ----
static int timers_status_seconds(void)
{
    if (tm_state != TM_RUNNING) return -1;
    return (int)((tm_remaining_us() + 999999ULL) / 1000000ULL);
}

static uint32_t tmr_ms_until_alarm(void)
{
    if (tm_state != TM_RUNNING) return 0;
    uint64_t left = tm_remaining_us();
    uint32_t ms = (uint32_t)(left / 1000ULL);
    return ms ? ms : 1; // Overdue -> wake right away
}

static bool tmr_alarm_due_now(void)
{
    return (tm_state == TM_RUNNING) && (mono_us() >= tm_end_us);
}

// RUNNING -> RINGING when time is up. Returns true on that transition.
static bool timers_check_due(void)
{
    if (tmr_alarm_due_now()) {
        tm_state = TM_RINGING;
        tmr_mode_is_timer = true; // Land on the timer page when dismissed
        ring_start_us = mono_us();
        alert_start(ALERT_TIMER);
        ESP_LOGW(TAG, "[TIMER] *** TIME'S UP! ***");
        return true;
    }
    return false;
}

// ---- Drawing ----
#define TMR_RING_CX    120
#define TMR_RING_CY    122
#define TMR_RING_R     90
#define TMR_RING_T     7
#define SW_DIGITS_Y    34
#define SW_LAP_Y       108
#define SW_BTN_CY      192
#define SW_BTN_R       26

static int tmr_last_sweep = -1;

// Digits box: stopwatch sits near the top, timer sits in the ring center
static void tmr_draw_big(bool force)
{
    char buf[16];
    uint16_t color;
    int y;
    if (tmr_mode_is_timer) {
        fmt_timer(tm_remaining_us(), buf, sizeof(buf));
        color = (tm_state == TM_PAUSED) ? UI_GRAY : COLOR_WHITE;
        y = TMR_RING_CY - 25; // font_xl40 digits centered in the ring
    } else {
        fmt_stopwatch(sw_elapsed_us(), buf, sizeof(buf));
        color = COLOR_WHITE;
        y = SW_DIGITS_Y;
    }

    if (!force && strcmp(buf, tmr_last_big) == 0) return;
    strncpy(tmr_last_big, buf, sizeof(tmr_last_big) - 1);

    if (tmr_mode_is_timer) {
        // Box kept small enough that its corners never touch the ring
        display_text_box(TMR_RING_CX - 65, y, 130, buf, &font_xl40, color, COLOR_BLACK, ALIGN_CENTER);
    } else {
        display_text_box(6, y, LCD_WIDTH - 12, buf, &font_num56, color, COLOR_BLACK, ALIGN_CENTER);
    }

    // Timer progress ring (only redrawn when it moves by a degree)
    if (tmr_mode_is_timer) {
        int sweep = 360;
        if (tm_state == TM_RUNNING || tm_state == TM_PAUSED) {
            uint64_t total = (uint64_t)tm_set_s * 1000000ULL;
            sweep = total ? (int)((tm_remaining_us() * 360ULL) / total) : 0;
        }
        if (force || sweep != tmr_last_sweep) {
            tmr_last_sweep = sweep;
            display_draw_ring(TMR_RING_CX, TMR_RING_CY, TMR_RING_R, TMR_RING_T, sweep,
                              tm_state == TM_IDLE ? UI_ORANGE : (tm_state == TM_PAUSED ? UI_GRAY : UI_ORANGE),
                              UI_TRACK, COLOR_BLACK);
        }
    }
}

static void tmr_draw_ringing(void)
{
    int phase = (int)(((mono_us() - ring_start_us) / 500000ULL) % 2);
    if (phase == tmr_last_ring_phase) return;
    tmr_last_ring_phase = phase;

    uint16_t card = phase ? UI_ORANGE : ui_tint(UI_ORANGE);
    uint16_t text = phase ? COLOR_BLACK : UI_ORANGE;
    display_fill_round_rect(16, 60, LCD_WIDTH - 32, 120, 28, card, COLOR_BLACK);
    display_text_box(24, 84, LCD_WIDTH - 48, "Time's Up", &font_xl40, text, card, ALIGN_CENTER);
    display_text_box(24, 136, LCD_WIDTH - 48, "Press any button", &font_m18, text, card, ALIGN_CENTER);
}

// Apple-style round button: tinted fill, colored label, small caption under it
static void tmr_round_button(int cx, const char *label, uint16_t color, const char *caption)
{
    uint16_t fill = (color == UI_GRAY) ? UI_CARD_HI : ui_tint(color);
    display_fill_circle_aa(cx, SW_BTN_CY, SW_BTN_R, fill, COLOR_BLACK);
    display_text_box(cx - SW_BTN_R + 2, SW_BTN_CY - font_s14.line_h / 2, 2 * SW_BTN_R - 4, label,
                     &font_s14, (color == UI_GRAY) ? COLOR_WHITE : color, fill, ALIGN_CENTER);
    display_text_box(cx - 40, SW_BTN_CY + SW_BTN_R + 2, 80, caption, &font_s14, UI_GRAY2, COLOR_BLACK, ALIGN_CENTER);
}

static void tmr_draw(void)
{
    ui_clear_screen();
    tmr_last_big[0] = '\0';
    tmr_last_ring_phase = -1;
    tmr_last_sweep = -1;

    if (tm_state == TM_RINGING) {
        ui_header("Timer", UI_ORANGE);
        tmr_draw_ringing();
        return;
    }

    if (tmr_mode_is_timer) {
        ESP_LOGI(TAG, "[TIMER] %s | set %lu min", tm_state == TM_RUNNING ? "RUNNING" :
                 tm_state == TM_PAUSED ? "PAUSED" : "IDLE", (unsigned long)(tm_set_s / 60));
        ui_header("Timer", UI_ORANGE);
        const char *state = (tm_state == TM_RUNNING) ? "SEL  Pause" :
                            (tm_state == TM_PAUSED)  ? "SEL  Resume" : "UP/DN adjust";
        display_text_box(TMR_RING_CX - 60, TMR_RING_CY + 28, 120, state, &font_s14, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
        if (tm_state == TM_IDLE)   ui_hint("SEL start   Hold UP stopwatch");
        if (tm_state == TM_PAUSED) ui_hint("DN reset   Hold UP stopwatch");
        if (tm_state == TM_RUNNING) ui_hint("Hold UP stopwatch");
    } else {
        ESP_LOGI(TAG, "[STOPWATCH] %s | %d laps", sw_running ? "RUNNING" : "STOPPED", sw_lap_count);
        ui_header("Stopwatch", UI_ORANGE);

        // Lap list (newest first), Apple style: "Lap 3 .......... 00:12.3"
        for (int i = 0; i < 2; i++) {
            int y = SW_LAP_Y + i * 24;
            if (i < sw_lap_count) {
                char lap[16], name[12];
                fmt_stopwatch(sw_laps[i], lap, sizeof(lap));
                snprintf(name, sizeof(name), "Lap %d", sw_lap_count - i);
                display_text_box(24, y, 90, name, &font_m18, UI_GRAY, COLOR_BLACK, ALIGN_LEFT);
                display_text_box(114, y, 102, lap, &font_m18, COLOR_WHITE, COLOR_BLACK, ALIGN_RIGHT);
            }
            display_draw_hline(24, y + 22, LCD_WIDTH - 48, UI_CARD_HI);
        }

        tmr_round_button(52, sw_running ? "Lap" : "Reset", UI_GRAY, "DOWN");
        tmr_round_button(188, sw_running ? "Stop" : "Start", sw_running ? UI_RED : UI_GREEN, "SELECT");
    }
    tmr_draw_big(true);
}

// ---- Actions ----
static void tmr_dismiss_ring(void)
{
    ESP_LOGI(TAG, "[TIMER] Alarm dismissed");
    tm_state = TM_IDLE;
    alert_stop();
    tmr_draw();
}

static void tmr_select(void)
{
    if (tmr_mode_is_timer) {
        if (tm_state == TM_IDLE) {
            tm_end_us = mono_us() + (uint64_t)tm_set_s * 1000000ULL;
            tm_state = TM_RUNNING;
        } else if (tm_state == TM_RUNNING) {
            tm_left_us = tm_remaining_us();
            tm_state = TM_PAUSED;
        } else if (tm_state == TM_PAUSED) {
            tm_end_us = mono_us() + tm_left_us;
            tm_state = TM_RUNNING;
        }
    } else {
        if (sw_running) {
            sw_accum_us = sw_elapsed_us();
            sw_running = false;
        } else {
            sw_start_us = mono_us();
            sw_running = true;
        }
    }
    tmr_draw();
}

static void tmr_enter(void)
{
    tmr_redraw_ms = 0;
    tmr_draw();
}

static void tmr_button(btn_event_t evt)
{
    if (evt.type == BTN_EVENT_REPEAT) return; // Hold UP switches mode; ignore the repeats after it
    if (evt.type == BTN_EVENT_LONG) {
        if (evt.id == BTN_UP) {
            tmr_mode_is_timer = !tmr_mode_is_timer;
            tmr_draw();
        }
        return;
    }

    if (evt.id == BTN_SELECT) {
        tmr_select();
        return;
    }

    if (tmr_mode_is_timer) {
        if (tm_state == TM_IDLE) {
            uint32_t m = tm_set_s / 60;
            if (evt.id == BTN_UP)   m = (m >= TIMER_MAX_MIN) ? 1 : m + 1;
            if (evt.id == BTN_DOWN) m = (m <= 1) ? TIMER_MAX_MIN : m - 1;
            tm_set_s = m * 60;
            tmr_draw_big(true);
        } else if (tm_state == TM_PAUSED && evt.id == BTN_DOWN) {
            tm_state = TM_IDLE; // Reset back to the set time
            tmr_draw();
        }
    } else if (evt.id == BTN_DOWN) {
        if (sw_running) {
            for (int i = SW_MAX_LAPS - 1; i > 0; i--) sw_laps[i] = sw_laps[i - 1];
            sw_laps[0] = sw_elapsed_us();
            sw_lap_count++;
        } else {
            sw_accum_us = 0;
            sw_lap_count = 0;
        }
        tmr_draw();
    }
}

static void tmr_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    if (tm_state == TM_RINGING) {
        uint64_t ringing_for = mono_us() - ring_start_us;
        if (ringing_for >= RING_DURATION_US) {
            tmr_dismiss_ring(); // Give up after 30 s
            return;
        }
        tmr_draw_ringing();
        return;
    }

    tmr_redraw_ms += dt_ms;
    if (tmr_redraw_ms >= 100) { // 10 Hz is plenty for tenths of a second
        tmr_redraw_ms = 0;
        tmr_draw_big(false);
    }
}

static const watch_app_t app_timers = {
    .name          = "Timers",
    .icon          = &icon_timers_grid,
    .color         = UI_ORANGE,
    .on_enter      = tmr_enter,
    .on_exit       = NULL,
    .on_button     = tmr_button,
    .on_double_tap = tmr_select,
    .on_tick       = tmr_tick,
    .on_draw       = tmr_draw,
};


// ============================================================================
// APP: ALARM
// ============================================================================
// One daily alarm (time + on/off live in Settings -> saved in NVS).
// Buttons:  SEL           on / off
//           Hold UP       edit time:  UP/DN +/-1, hold UP/DN +/-10 min, SEL next / save
// Ringing:  SEL stop      UP or DOWN snooze 9 min   (auto-snoozes if ignored for 60 s)
// The alarm wakes the watch from deep sleep (main.c arms a timer wake for it).
// ============================================================================
#define ALARM_SNOOZE_S      (9 * 60)
#define ALARM_RING_MAX_US   (60ULL * 1000000ULL)
#define ALARM_GRACE_S       (30 * 60)  // Still ring if the watch wakes up to 30 min late

RTC_DATA_ATTR static int    alm_fired_day = -1;   // Day the alarm last rang (no double ringing)
RTC_DATA_ATTR static time_t alm_snooze_until = 0; // 0 = no snooze pending
RTC_DATA_ATTR static bool   alm_ringing = false;

typedef enum { ALM_EDIT_NONE = 0, ALM_EDIT_HOUR, ALM_EDIT_MIN } alm_edit_t;
static alm_edit_t alm_edit = ALM_EDIT_NONE;
static uint64_t   alm_ring_start_us = 0;
static int        alm_last_ring_phase = -1;
static uint32_t   alm_redraw_ms = 0;

static int day_key(const struct tm *t)
{
    return t->tm_year * 400 + t->tm_yday;
}

// Today's alarm time as an epoch value
static time_t alarm_today(time_t now, struct tm *now_tm)
{
    localtime_r(&now, now_tm);
    struct tm a = *now_tm;
    a.tm_hour = settings_get()->alarm_hour;
    a.tm_min = settings_get()->alarm_min;
    a.tm_sec = 0;
    a.tm_isdst = -1;
    return mktime(&a);
}

static bool alarm_due_now(void)
{
    if (alm_ringing) return false;
    time_t now = time(NULL);
    if (alm_snooze_until && now >= alm_snooze_until) return true;
    if (!settings_get()->alarm_on) return false;
    struct tm t;
    time_t at = alarm_today(now, &t);
    return now >= at && now < at + ALARM_GRACE_S && alm_fired_day != day_key(&t);
}

// Seconds until the next ring (snooze or daily), -1 if nothing is scheduled
static long alarm_seconds_until(void)
{
    time_t now = time(NULL);
    long best = -1;
    if (alm_snooze_until) {
        long d = (long)(alm_snooze_until - now);
        best = d > 0 ? d : 0;
    }
    if (settings_get()->alarm_on) {
        struct tm t;
        time_t at = alarm_today(now, &t);
        bool done_today = (alm_fired_day == day_key(&t)) || now >= at + ALARM_GRACE_S;
        if (now >= at && done_today) at += 24 * 3600; // Already rang / passed -> tomorrow
        long d = (long)(at - now);
        if (d < 0) d = 0;
        if (best < 0 || d < best) best = d;
    }
    return best;
}

// After turning the alarm on or changing its time: if that time already
// passed today, don't let the grace window make it ring immediately.
static void alarm_rearm_today(void)
{
    time_t now = time(NULL);
    struct tm t;
    time_t at = alarm_today(now, &t);
    alm_fired_day = (now >= at) ? day_key(&t) : -1;
}

static bool alarm_check_due(void)
{
    if (!alarm_due_now()) return false;
    time_t now = time(NULL);
    struct tm t;
    localtime_r(&now, &t);
    alm_fired_day = day_key(&t);
    alm_snooze_until = 0;
    alm_ringing = true;
    alm_ring_start_us = mono_us();
    alert_start(ALERT_ALARM);
    ESP_LOGW(TAG, "[ALARM] *** RINGING ***");
    return true;
}

static void alm_fmt(int h24, int m, char *hh, char *mm, const char **ampm)
{
    int h = h24;
    *ampm = "";
    if (!settings_get()->use_24h) {
        *ampm = (h24 >= 12) ? "PM" : "AM";
        h %= 12;
        if (h == 0) h = 12;
        snprintf(hh, 4, "%d", h);
    } else {
        snprintf(hh, 4, "%02d", h);
    }
    snprintf(mm, 4, "%02d", m);
}

static void alm_draw_time(void)
{
    watch_settings_t *cfg = settings_get();
    char hh[4], mm[4];
    const char *ampm;
    alm_fmt(cfg->alarm_hour, cfg->alarm_min, hh, mm, &ampm);

    uint16_t base = cfg->alarm_on ? COLOR_WHITE : UI_GRAY;
    const int y = 44;
    display_text_box(28, y, 80, hh, &font_num56, alm_edit == ALM_EDIT_HOUR ? UI_ORANGE : base, COLOR_BLACK, ALIGN_RIGHT);
    display_text_box(108, y, 24, ":", &font_num56, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
    display_text_box(132, y, 80, mm, &font_num56, alm_edit == ALM_EDIT_MIN ? UI_ORANGE : base, COLOR_BLACK, ALIGN_LEFT);
    display_text_box(60, 116, 120, ampm, &font_m18, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
}

static void alm_draw_status(void)
{
    char buf[40];
    long s = alarm_seconds_until();
    if (alm_snooze_until) {
        struct tm t;
        localtime_r(&alm_snooze_until, &t);
        char clk[16];
        format_clock(&t, clk, sizeof(clk));
        snprintf(buf, sizeof(buf), "Snoozed until %s", clk);
    } else if (!settings_get()->alarm_on || s < 0) {
        snprintf(buf, sizeof(buf), "Alarm is off");
    } else if (s < 3600) {
        snprintf(buf, sizeof(buf), "Rings in %ld min", (s + 59) / 60);
    } else {
        snprintf(buf, sizeof(buf), "Rings in %ld h %ld min", s / 3600, (s % 3600) / 60);
    }
    display_text_box(0, 198, LCD_WIDTH, buf, &font_s14, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
}

static void alm_draw_ringing(void)
{
    int phase = (int)(((mono_us() - alm_ring_start_us) / 500000ULL) % 2);
    if (phase == alm_last_ring_phase) return;
    alm_last_ring_phase = phase;

    uint16_t card = phase ? UI_PINK : ui_tint(UI_PINK);
    uint16_t text = phase ? COLOR_WHITE : UI_PINK;
    display_fill_round_rect(16, 44, LCD_WIDTH - 32, 136, 28, card, COLOR_BLACK);

    char hh[4], mm[4], line[16];
    const char *ampm;
    alm_fmt(settings_get()->alarm_hour, settings_get()->alarm_min, hh, mm, &ampm);
    snprintf(line, sizeof(line), "%s:%s", hh, mm);
    display_text_box(24, 60, LCD_WIDTH - 48, line, &font_xl40, text, card, ALIGN_CENTER);
    display_text_box(24, 110, LCD_WIDTH - 48, "Alarm", &font_l24, text, card, ALIGN_CENTER);
    display_text_box(24, 146, LCD_WIDTH - 48, ampm, &font_m18, text, card, ALIGN_CENTER);
}

static void alm_draw(void)
{
    ui_clear_screen();
    ui_header("Alarm", UI_PINK);
    alm_last_ring_phase = -1;

    if (alm_ringing) {
        alm_draw_ringing();
        ui_hint("SEL stop    UP/DN snooze");
        return;
    }

    alm_draw_time();
    if (alm_edit != ALM_EDIT_NONE) {
        display_text_box(0, 150, LCD_WIDTH, alm_edit == ALM_EDIT_HOUR ? "Hour" : "Minute",
                         &font_s14, UI_ORANGE, COLOR_BLACK, ALIGN_CENTER);
        ui_hint(alm_edit == ALM_EDIT_HOUR ? "UP/DN adjust   SEL next" : "Hold UP/DN +/-10   SEL save");
    } else {
        bool on = settings_get()->alarm_on;
        ui_pill(70, 148, 100, 40, on ? "On" : "Off", on ? UI_GREEN : UI_CARD_HI, on ? COLOR_BLACK : UI_GRAY);
        alm_draw_status();
        ui_hint("SEL on/off   Hold UP edit");
    }
}

static void alm_stop(bool snooze)
{
    alm_ringing = false;
    alert_stop();
    if (snooze) {
        alm_snooze_until = time(NULL) + ALARM_SNOOZE_S;
        ESP_LOGI(TAG, "[ALARM] Snoozed 9 min");
    } else {
        ESP_LOGI(TAG, "[ALARM] Stopped");
    }
    alm_draw();
}

static void alm_enter(void)
{
    alm_edit = ALM_EDIT_NONE;
    alm_redraw_ms = 0;
    alm_draw();
}

static void alm_exit(void)
{
    if (alm_edit != ALM_EDIT_NONE) {
        alm_edit = ALM_EDIT_NONE; // Changes are already saved as you go
    }
}

static void alm_button(btn_event_t evt)
{
    watch_settings_t *cfg = settings_get();

    if (alm_ringing) {
        alm_stop(evt.id != BTN_SELECT); // SEL = stop, UP/DOWN = snooze
        return;
    }

    if (alm_edit != ALM_EDIT_NONE) {
        if (evt.id == BTN_UP || evt.id == BTN_DOWN) {
            int sign = (evt.id == BTN_UP) ? 1 : -1;
            if (alm_edit == ALM_EDIT_HOUR) {
                if (evt.type != BTN_EVENT_SHORT) return; // The hold that opened the editor keeps repeating
                cfg->alarm_hour = (uint8_t)((cfg->alarm_hour + sign + 24) % 24);
            } else {
                int step = (evt.type == BTN_EVENT_SHORT) ? 1 : 10; // Hold = +/-10, keeps going
                cfg->alarm_min = (uint8_t)((cfg->alarm_min + sign * step + 60) % 60);
            }
            alm_draw_time();
        } else if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_SHORT) {
            if (alm_edit == ALM_EDIT_HOUR) {
                alm_edit = ALM_EDIT_MIN;
            } else {
                alm_edit = ALM_EDIT_NONE;
                cfg->alarm_on = true;          // Setting a time turns the alarm on
                alm_snooze_until = 0;
                alarm_rearm_today();
                settings_save();
                ESP_LOGI(TAG, "[ALARM] Set to %02d:%02d (on)", cfg->alarm_hour, cfg->alarm_min);
            }
            alm_draw();
        }
        return;
    }

    if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_SHORT) {
        cfg->alarm_on = !cfg->alarm_on;
        alm_snooze_until = 0;
        if (cfg->alarm_on) alarm_rearm_today();
        settings_save();
        ESP_LOGI(TAG, "[ALARM] %s", cfg->alarm_on ? "ON" : "OFF");
        alm_draw();
    } else if (evt.id == BTN_UP && evt.type == BTN_EVENT_LONG) {
        alm_edit = ALM_EDIT_HOUR;
        alm_draw();
    }
}

static void alm_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    if (alm_ringing) {
        if (mono_us() - alm_ring_start_us >= ALARM_RING_MAX_US) {
            alm_stop(true); // Ignored for 60 s -> snooze instead of giving up
            return;
        }
        alm_draw_ringing();
        return;
    }
    if (alm_edit == ALM_EDIT_NONE) {
        alm_redraw_ms += dt_ms;
        if (alm_redraw_ms >= 15000) { // Keep "Rings in ..." fresh
            alm_redraw_ms = 0;
            alm_draw_status();
        }
    }
}

static const watch_app_t app_alarm = {
    .name          = "Alarm",
    .icon          = &icon_alarm_grid,
    .color         = UI_PINK,
    .on_enter      = alm_enter,
    .on_exit       = alm_exit,
    .on_button     = alm_button,
    .on_double_tap = NULL,
    .on_tick       = alm_tick,
    .on_draw       = alm_draw,
};

// ---- Combined hooks for main.c (timer countdown + alarm) ----
uint32_t app_mgr_ms_until_alarm(void)
{
    uint32_t best = tmr_ms_until_alarm();
    long s = alarm_seconds_until();
    if (s >= 0) {
        uint64_t ms = (uint64_t)s * 1000ULL;
        if (ms == 0) ms = 1;
        if (ms > 0xFFFFFFF0ULL) ms = 0xFFFFFFF0ULL;
        if (best == 0 || ms < best) best = (uint32_t)ms;
    }
    return best;
}

bool app_mgr_alarm_due_now(void)
{
    return tmr_alarm_due_now() || alarm_due_now();
}

bool app_mgr_keep_awake(void)
{
    return tm_state == TM_RINGING || alm_ringing || wk_running() || sn_running();
}

// ============================================================================
// APP: IR REMOTE (TV-B-GONE DEFAULT + 4 NVS CUSTOM SLOTS)
// ============================================================================
// Flip these two if your ir_transceiver.c TX carrier is active-LOW (0 = LED ON)
#define IR_MARK_LEVEL   1
#define IR_SPACE_LEVEL  0

#define NUM_CUSTOM_IR_SLOTS  4
#define NUM_IR_MODES         (1 + NUM_CUSTOM_IR_SLOTS) // 0 = TV-B-Gone, 1..4 = Custom 1..4

static ir_signal_t custom_ir[NUM_CUSTOM_IR_SLOTS] = {0};
static int ir_slot_idx = 0; // Default to 0 (Generic TVs)

static inline void ir_set_sym(ir_signal_t *sig, size_t idx, uint16_t mark_us, uint16_t space_us)
{
    sig->symbols[idx].level0    = IR_MARK_LEVEL;
    sig->symbols[idx].duration0 = mark_us;
    sig->symbols[idx].level1    = IR_SPACE_LEVEL;
    sig->symbols[idx].duration1 = space_us;
}

// LG (NEC 32-bit, MSB-first): Power = 0x20DF10EF
static void ir_build_nec(ir_signal_t *sig, uint32_t code)
{
    size_t i = 0;
    ir_set_sym(sig, i++, 9000, 4500); // Header
    for (int bit = 31; bit >= 0; bit--) {
        bool one = (code >> bit) & 1U;
        ir_set_sym(sig, i++, 560, one ? 1690 : 560);
    }
    ir_set_sym(sig, i++, 560, 0);     // Stop bit
    sig->num_symbols = i;
}

// Samsung (Samsung32, MSB-first): Power = 0xE0E040BF
static void ir_build_samsung(ir_signal_t *sig, uint32_t code)
{
    size_t i = 0;
    ir_set_sym(sig, i++, 4500, 4500); // Header
    for (int bit = 31; bit >= 0; bit--) {
        bool one = (code >> bit) & 1U;
        ir_set_sym(sig, i++, 560, one ? 1690 : 560);
    }
    ir_set_sym(sig, i++, 560, 0);     // Stop bit
    sig->num_symbols = i;
}

// Sony (SIRC 12-bit, MSB-first): Power = 0xA90
static void ir_build_sony12(ir_signal_t *sig, uint16_t code)
{
    size_t i = 0;
    ir_set_sym(sig, i++, 2400, 600);  // Header
    for (int bit = 11; bit >= 0; bit--) {
        bool one = (code >> bit) & 1U;
        ir_set_sym(sig, i++, one ? 1200 : 600, 600);
    }
    sig->num_symbols = i;
}

static void ir_nvs_load_all(void)
{
    nvs_handle_t h;
    if (nvs_open("ir_slots", NVS_READONLY, &h) != ESP_OK) return;

    for (int i = 0; i < NUM_CUSTOM_IR_SLOTS; i++) {
        char key[12];
        snprintf(key, sizeof(key), "slot_%d", i);
        size_t len = sizeof(ir_signal_t);
        if (nvs_get_blob(h, key, &custom_ir[i], &len) == ESP_OK) {
            ESP_LOGI(TAG, "[IR NVS] Loaded Custom %d (%u symbols)", i + 1, (unsigned)custom_ir[i].num_symbols);
        }
    }
    nvs_close(h);
}

static void ir_nvs_save_slot(int slot)
{
    nvs_handle_t h;
    if (nvs_open("ir_slots", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "[IR NVS] Failed to open NVS for write");
        return;
    }

    char key[12];
    snprintf(key, sizeof(key), "slot_%d", slot);
    esp_err_t err = nvs_set_blob(h, key, &custom_ir[slot], sizeof(ir_signal_t));
    if (err == ESP_OK) {
        nvs_commit(h);
        ESP_LOGI(TAG, "[IR NVS] Saved Custom %d to flash!", slot + 1);
    } else {
        ESP_LOGE(TAG, "[IR NVS] Save failed: %s", esp_err_to_name(err));
    }
    nvs_close(h);
}

static void ir_draw_action(bool sending)
{
    bool has_sig = (ir_slot_idx == 0) || (custom_ir[ir_slot_idx - 1].num_symbols > 0);
    if (sending) {
        ui_pill(40, 168, 160, 42, "Sending...", UI_CARD_HI, COLOR_WHITE);
    } else if (has_sig) {
        ui_pill(40, 168, 160, 42, "Send", UI_RED, COLOR_WHITE);
    } else {
        ui_pill(40, 168, 160, 42, "Empty", UI_CARD, UI_GRAY);
    }
}

static void ir_app_draw(void)
{
    ui_clear_screen();
    ui_header("IR Remote", UI_INDIGO);

    char title[20], sub[32];
    bool has_sig = true;
    if (ir_slot_idx == 0) {
        ESP_LOGI(TAG, "[IR REMOTE] [ TV-B-Gone: LG + Samsung + Sony ] | SEL:Blast | UP/DN:Slot | Hold SEL:Back");
        snprintf(title, sizeof(title), "TV-B-Gone");
        snprintf(sub, sizeof(sub), "LG   Samsung   Sony");
    } else {
        int c = ir_slot_idx - 1;
        has_sig = (custom_ir[c].num_symbols > 0);
        ESP_LOGI(TAG, "[IR REMOTE] [ Custom %d (%u syms) ] | SEL:Blast | Hold UP:Record | UP/DN:Slot | Hold SEL:Back",
                 ir_slot_idx, (unsigned)custom_ir[c].num_symbols);
        snprintf(title, sizeof(title), "Custom %d", ir_slot_idx);
        if (has_sig) snprintf(sub, sizeof(sub), "%u pulses saved", (unsigned)custom_ir[c].num_symbols);
        else         snprintf(sub, sizeof(sub), "Hold UP to record");
    }

    // Slot card with page dots
    display_fill_round_rect(12, 40, LCD_WIDTH - 24, 118, 22, UI_CARD, COLOR_BLACK);
    display_text_box(20, 60, LCD_WIDTH - 40, title, &font_l24, COLOR_WHITE, UI_CARD, ALIGN_CENTER);
    display_text_box(20, 98, LCD_WIDTH - 40, sub, &font_s14, has_sig ? UI_GRAY : UI_YELLOW, UI_CARD, ALIGN_CENTER);
    for (int i = 0; i < NUM_IR_MODES; i++) {
        int dx = LCD_WIDTH / 2 + (2 * i - (NUM_IR_MODES - 1)) * 7;
        display_fill_circle_aa(dx, 140, 3, (i == ir_slot_idx) ? COLOR_WHITE : UI_GRAY2, UI_CARD);
    }

    ir_draw_action(false);
    ui_hint(ir_slot_idx == 0 ? "UP/DN slot   SEL send" : "UP/DN slot   Hold UP record");
}

static void ir_app_enter(void)
{
    ir_slot_idx = 0; // Always default to Generic TVs
    ir_app_draw();
}

static void ir_app_blast_raw(void)
{
    if (ir_slot_idx == 0) {
        ir_signal_t tmp = {0};

        ESP_LOGI(TAG, "[IR REMOTE] >>> Blasting LG Power (0x20DF10EF)...");
        ir_build_nec(&tmp, 0x20DF10EF);
        ir_transmit(&tmp);
        vTaskDelay(pdMS_TO_TICKS(60));

        ESP_LOGI(TAG, "[IR REMOTE] >>> Blasting Samsung Power (0xE0E040BF)...");
        ir_build_samsung(&tmp, 0xE0E040BF);
        ir_transmit(&tmp);
        vTaskDelay(pdMS_TO_TICKS(60));

        ESP_LOGI(TAG, "[IR REMOTE] >>> Blasting Sony Power (0xA90 x3)...");
        ir_build_sony12(&tmp, 0xA90);
        for (int i = 0; i < 3; i++) {
            ir_transmit(&tmp);
            vTaskDelay(pdMS_TO_TICKS(25));
        }
        return;
    }

    int c = ir_slot_idx - 1;
    if (custom_ir[c].num_symbols == 0) {
        ESP_LOGW(TAG, "[IR REMOTE] Custom %d is empty! Hold UP to record first.", ir_slot_idx);
        return;
    }

    ESP_LOGI(TAG, "[IR REMOTE] >>> Blasting Custom %d (%u symbols, 3x)!",
             ir_slot_idx, (unsigned)custom_ir[c].num_symbols);
    for (int i = 0; i < 3; i++) {
        if (ir_transmit(&custom_ir[c]) != ESP_OK) {
            ESP_LOGE(TAG, "[IR REMOTE] TX failed on burst %d", i + 1);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

// Send with on-screen feedback (also used for double-tap)
static void ir_app_blast(void)
{
    bool has_sig = (ir_slot_idx == 0) || (custom_ir[ir_slot_idx - 1].num_symbols > 0);
    if (has_sig) {
        ir_draw_action(true);
        display_flush(); // Show "Sending..." while the IR bursts go out
    }
    ir_app_blast_raw();
    if (has_sig) ir_draw_action(false);
}

static void ir_app_button(btn_event_t evt)
{
    if (evt.type == BTN_EVENT_SHORT) {
        if (evt.id == BTN_UP) {
            ir_slot_idx = (ir_slot_idx - 1 + NUM_IR_MODES) % NUM_IR_MODES;
            ir_app_draw();
        } else if (evt.id == BTN_DOWN) {
            ir_slot_idx = (ir_slot_idx + 1) % NUM_IR_MODES;
            ir_app_draw();
        } else if (evt.id == BTN_SELECT) {
            ir_app_blast();
        }
    } else if (evt.type == BTN_EVENT_LONG && evt.id == BTN_UP) {
        if (ir_slot_idx == 0) {
            ESP_LOGW(TAG, "[IR REMOTE] Press UP/DOWN to pick Custom 1-4 before recording!");
            return;
        }
        int c = ir_slot_idx - 1;
        ESP_LOGI(TAG, "[IR REMOTE] Recording Custom %d (5 sec)... Point remote & press button!", ir_slot_idx);
        uint16_t rec = ui_tint(UI_RED);
        display_fill_round_rect(12, 40, LCD_WIDTH - 24, 118, 22, rec, COLOR_BLACK);
        display_text_box(20, 60, LCD_WIDTH - 40, "Listening...", &font_l24, UI_RED, rec, ALIGN_CENTER);
        display_text_box(20, 98, LCD_WIDTH - 40, "Point remote, press a button", &font_s14, COLOR_WHITE, rec, ALIGN_CENTER);
        ui_pill(40, 168, 160, 42, "5 seconds", UI_CARD_HI, COLOR_WHITE);
        display_flush(); // Show "Listening..." before the 5 s blocking receive
        if (ir_receive(&custom_ir[c], 5000) == ESP_OK) {
            ESP_LOGI(TAG, "[IR REMOTE] Captured %u symbols!", (unsigned)custom_ir[c].num_symbols);
            ir_nvs_save_slot(c);
        } else {
            ESP_LOGW(TAG, "[IR REMOTE] Timed out (no signal).");
        }
        ir_app_draw();
    }
}

static const watch_app_t app_ir_remote = {
    .name          = "IR Remote",
    .icon          = &icon_ir_grid,
    .color         = UI_INDIGO,
    .on_enter      = ir_app_enter,
    .on_exit       = NULL,
    .on_button     = ir_app_button,
    .on_double_tap = ir_app_blast,
    .on_tick       = NULL,
    .on_draw       = ir_app_draw,
};

// ============================================================================
// APP: MEDIA & CALL REMOTE (BLE HID)
// ============================================================================
static bool media_conn_shown = false;
static uint32_t media_poll_ms = 0;

#define MEDIA_CY     128
#define MEDIA_SIDE_R 24

static void media_draw_status(bool conn)
{
    display_fill_round_rect(56, 40, 128, 26, 13, UI_CARD, COLOR_BLACK);
    display_text_box(66, 43, 108, conn ? "Connected" : "Connecting...", &font_s14,
                     conn ? UI_GREEN : UI_YELLOW, UI_CARD, ALIGN_CENTER);
    media_conn_shown = conn;
}

static void media_side_button(int cx, const char *label, bool pressed)
{
    uint16_t fill = pressed ? UI_GRAY2 : UI_CARD_HI;
    display_fill_circle_aa(cx, MEDIA_CY, MEDIA_SIDE_R, fill, COLOR_BLACK);
    display_text_box(cx - 16, MEDIA_CY - font_l24.line_h / 2, 32, label, &font_l24, COLOR_WHITE, fill, ALIGN_CENTER);
}

static void media_draw(void)
{
    bool conn = ble_hid_is_connected();
    ESP_LOGI(TAG, "[MEDIA/CALL] %s | SEL:Play/Call | UP/DN:Vol | Hold UP:Skip | Hold DN:Prev | Hold SEL:Back",
             conn ? "CONNECTED" : "CONNECTING...");

    ui_clear_screen();
    ui_header("Media", UI_PURPLE);
    media_draw_status(conn);

    display_draw_image(LCD_WIDTH / 2 - icon_media_big.w / 2, MEDIA_CY - icon_media_big.h / 2, &icon_media_big);
    media_side_button(30, "-", false);
    media_side_button(LCD_WIDTH - 30, "+", false);

    display_text_box(6, MEDIA_CY + 30, 48, "DOWN", &font_s14, UI_GRAY2, COLOR_BLACK, ALIGN_CENTER);
    display_text_box(LCD_WIDTH - 54, MEDIA_CY + 30, 48, "UP", &font_s14, UI_GRAY2, COLOR_BLACK, ALIGN_CENTER);
    display_text_box(60, MEDIA_CY + 56, 120, "Play / Answer", &font_s14, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
    ui_hint("Hold UP/DN  skip track");
}

// Brief highlight so a press is visible even with the phone in a pocket
static void media_flash(int cx, const char *label)
{
    media_side_button(cx, label, true);
    display_flush();
    vTaskDelay(pdMS_TO_TICKS(90));
    media_side_button(cx, label, false);
}

static void media_enter(void)
{
    media_poll_ms = 0;
    ble_hid_mode_start();
    media_draw();
}

// Poll the BLE link 4x per second and update only the status pill when it changes
static void media_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    media_poll_ms += dt_ms;
    if (media_poll_ms < 250) return;
    media_poll_ms = 0;

    bool conn = ble_hid_is_connected();
    if (conn != media_conn_shown) {
        ESP_LOGI(TAG, "[MEDIA/CALL] %s", conn ? "Phone CONNECTED" : "Phone disconnected -> CONNECTING...");
        media_draw_status(conn);
    }
}

static void media_exit(void)
{
    ble_hid_mode_stop();
}

static void media_button(btn_event_t evt)
{
    if (evt.type == BTN_EVENT_SHORT) {
        if (evt.id == BTN_SELECT) {
            ESP_LOGI(TAG, "[MEDIA/CALL] >>> Play/Pause (or Answer/End Call)");
            ble_hid_send_key(BLE_HID_PLAY_PAUSE);
            ble_hid_send_key(BLE_HID_CALL_ANSWER_END);
        } else if (evt.id == BTN_UP) {
            ESP_LOGI(TAG, "[MEDIA/CALL] >>> Volume Up");
            ble_hid_send_key(BLE_HID_VOL_UP);
            media_flash(LCD_WIDTH - 30, "+");
        } else if (evt.id == BTN_DOWN) {
            ESP_LOGI(TAG, "[MEDIA/CALL] >>> Volume Down");
            ble_hid_send_key(BLE_HID_VOL_DOWN);
            media_flash(30, "-");
        }
    } else if (evt.type == BTN_EVENT_LONG) {
        if (evt.id == BTN_UP) {
            ESP_LOGI(TAG, "[MEDIA/CALL] >>> Next Track");
            ble_hid_send_key(BLE_HID_NEXT_TRACK);
        } else if (evt.id == BTN_DOWN) {
            ESP_LOGI(TAG, "[MEDIA/CALL] >>> Previous Track");
            ble_hid_send_key(BLE_HID_PREV_TRACK);
        }
    }
}

static const watch_app_t app_media = {
    .name          = "Media",
    .icon          = &icon_media_grid,
    .color         = UI_PURPLE,
    .on_enter      = media_enter,
    .on_exit       = media_exit,
    .on_button     = media_button,
    .on_double_tap = NULL,
    .block_double_tap = true,      // Wrist bumps must not pause music / hang up calls
    .on_tick       = media_tick,
    .on_draw       = media_draw,
};


// ============================================================================
// APP: SETTINGS
// ============================================================================
// UP/DOWN move the highlight, SELECT changes the value / runs the action,
// Hold SELECT goes back to the carousel. Every change is saved to NVS.
// "Set time" opens an editor: UP/DOWN = +/-1, SELECT = next / save.
// ============================================================================
typedef enum {
    ST_CLOCK = 0,
    ST_SET_TIME,
    ST_SYNC,
    ST_PAIR,
    ST_FORGET,
    ST_NOTIF,
    ST_NOTIF_SHOW,
    ST_ORDER,
    ST_TIMEOUT,
    ST_BRIGHTNESS,
    ST_RAISE_WAKE,
    ST_DTAP,
    ST_FLIP,
    ST_HOLD,
    ST_COUNT
} st_item_t;

typedef enum { ST_EDIT_NONE = 0, ST_EDIT_HOUR, ST_EDIT_MIN, ST_EDIT_ORDER } st_edit_t;

#define ST_ROW_Y0   36
#define ST_ROW_H    33   // 30 px card + 3 px gap
#define ST_VISIBLE  6    // Rows on screen; the list scrolls to keep the highlight visible

static const char *st_labels[ST_COUNT] = {
    "Clock", "Set time", "Sync time", "Pair phone", "Forget all", "Notifications", "Show", "App order", "Timeout", "Brightness", "Raise wake",
    "Double tap", "Flip UP/DN", "Hold time"
};

static int       st_sel = 0;
static int       st_top = 0;   // First visible row
static int64_t   st_forget_armed_us = 0;  // "Forget all" needs a 2nd press within 3 s
static int       st_shown_pair_left = -1;
static int       st_shown_bonds = -1;
#define ST_FORGET_CONFIRM_US 3000000LL
static st_edit_t st_edit = ST_EDIT_NONE;
static bool      st_shown_sync_active = false;
static time_t    st_shown_sync_time = 0;
static uint32_t  st_poll_ms = 0;
static uint32_t  st_edit_redraw_ms = 0;

static void st_value_text(int item, char *buf, size_t len)
{
    watch_settings_t *cfg = settings_get();
    switch (item) {
        case ST_CLOCK:      snprintf(buf, len, "%s", cfg->use_24h ? "24h" : "12h"); break;
        case ST_SET_TIME:   snprintf(buf, len, ">"); break;
        case ST_SYNC: {
            time_t last = ble_time_sync_last_success();
            if (ble_time_sync_is_active()) {
                snprintf(buf, len, "Pairing");
            } else if (last) {
                struct tm t;
                localtime_r(&last, &t);
                format_clock(&t, buf, len); // "Synced at" time
            } else {
                snprintf(buf, len, "Start");
            }
            break;
        }
        case ST_PAIR: {
            int left = ble_pairing_seconds_left();
            int n = ble_bonded_count();
            if (left > 0)    snprintf(buf, len, "Open %ds", left);
            else if (n == 0) snprintf(buf, len, "None");
            else             snprintf(buf, len, "%d paired", n);
            break;
        }
        case ST_FORGET:
            snprintf(buf, len, "%s", (st_forget_armed_us &&
                     esp_timer_get_time() - st_forget_armed_us < ST_FORGET_CONFIRM_US) ? "Again?" : "Clear");
            break;
        case ST_NOTIF:      snprintf(buf, len, "%s", cfg->notifications ? "On" : "Off"); break;
        case ST_NOTIF_SHOW: snprintf(buf, len, "%s", settings_notif_show_label()); break;
        case ST_ORDER:      snprintf(buf, len, ">"); break;
        case ST_TIMEOUT:    snprintf(buf, len, "%s", settings_timeout_label()); break;
        case ST_BRIGHTNESS: snprintf(buf, len, "%u%%", settings_brightness_pct()); break;
        case ST_RAISE_WAKE:
#if TILT_WAKE_ENABLED
            snprintf(buf, len, "%s", cfg->raise_wake ? "On" : "Off");
#else
            snprintf(buf, len, "N/A"); // Disabled in board_pins.h
#endif
            break;
        case ST_DTAP:       snprintf(buf, len, "%s", settings_dtap_label()); break;
        case ST_FLIP:       snprintf(buf, len, "%s", cfg->flip_updn ? "On" : "Off"); break;
        case ST_HOLD:       snprintf(buf, len, "%s", settings_hold_label()); break;
        default: buf[0] = '\0'; break;
    }
}

static void st_draw_row(int item)
{
    if (item < st_top || item >= st_top + ST_VISIBLE) return; // Scrolled off screen
    int y = ST_ROW_Y0 + (item - st_top) * ST_ROW_H;
    bool sel = (item == st_sel);
    uint16_t bg = sel ? UI_CARD_HI : UI_CARD;

    display_fill_round_rect(8, y, LCD_WIDTH - 20, 30, 10, bg, COLOR_BLACK);

    char val[16];
    st_value_text(item, val, sizeof(val));
    int vw = display_text_width(&font_m18, val);
    display_text_box(18, y + 3, LCD_WIDTH - 40 - vw - 8, st_labels[item], &font_m18, COLOR_WHITE, bg, ALIGN_LEFT);
    uint16_t vcol = UI_GRAY;
    if (item == ST_SYNC && ble_time_sync_is_active()) vcol = UI_BLUE;
    else if (item == ST_PAIR && ble_pairing_seconds_left() > 0) vcol = UI_BLUE;
    else if (item == ST_FORGET && strcmp(val, "Again?") == 0) vcol = UI_RED;
    else if (strcmp(val, "On") == 0) vcol = UI_GREEN;
    display_text_box(LCD_WIDTH - 22 - vw, y + 3, vw, val, &font_m18, vcol, bg, ALIGN_LEFT);
}

// Thin Apple-style scroll indicator on the right edge
static void st_draw_scrollbar(void)
{
    const int x = LCD_WIDTH - 8, top = ST_ROW_Y0, h = ST_VISIBLE * ST_ROW_H - 3;
    int thumb = h * ST_VISIBLE / ST_COUNT;
    int ty = top + (h - thumb) * st_top / (ST_COUNT - ST_VISIBLE);
    display_fill_rect(x - 1, top, 5, h, COLOR_BLACK);
    display_fill_round_rect(x, ty, 3, thumb, 1, UI_GRAY2, COLOR_BLACK);
}

static void st_draw_rows(void)
{
    for (int i = st_top; i < st_top + ST_VISIBLE && i < ST_COUNT; i++) {
        st_draw_row(i);
    }
    st_draw_scrollbar();
}

static void st_draw_editor(bool full)
{
    time_t now;
    struct tm t;
    time(&now);
    localtime_r(&now, &t);

    if (full) {
        ui_clear_screen();
        ui_header("Set Time", UI_GRAY);
        ui_hint(st_edit == ST_EDIT_HOUR ? "UP/DN adjust   SEL next" : "UP/DN adjust   SEL save");
    }

    int h = t.tm_hour;
    const char *ampm = "";
    if (!settings_get()->use_24h) {
        ampm = (h >= 12) ? "PM" : "AM";
        h %= 12;
        if (h == 0) h = 12;
    }
    char hh[4], mm[4];
    snprintf(hh, sizeof(hh), "%02d", h);
    snprintf(mm, sizeof(mm), "%02d", t.tm_min);

    // Edited field in orange (Apple's digital-crown highlight), the other in white
    const int y = 64;
    display_text_box(28, y, 80, hh, &font_num56, st_edit == ST_EDIT_HOUR ? UI_ORANGE : COLOR_WHITE, COLOR_BLACK, ALIGN_RIGHT);
    display_text_box(108, y, 24, ":", &font_num56, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
    display_text_box(132, y, 80, mm, &font_num56, st_edit == ST_EDIT_MIN ? UI_ORANGE : COLOR_WHITE, COLOR_BLACK, ALIGN_LEFT);
    display_text_box(60, 140, 120, ampm, &font_m18, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
    display_text_box(28, 172, 184, st_edit == ST_EDIT_HOUR ? "Hour" : "Minute", &font_s14, UI_ORANGE, COLOR_BLACK, ALIGN_CENTER);
}

// ---- App order editor: SEL picks an app up, UP/DN moves it, SEL drops it ----
#define ORD_VISIBLE 5
static int  ord_ids[16];
static int  ord_n = 0, ord_sel = 0, ord_top = 0;
static bool ord_moving = false;

static void ord_draw_row(int i)
{
    if (i < ord_top || i >= ord_top + ORD_VISIBLE) return;
    int y = ST_ROW_Y0 + (i - ord_top) * ST_ROW_H;
    const watch_app_t *a = reg_app(ord_ids[i]);
    bool sel = (i == ord_sel);
    uint16_t bg = (sel && ord_moving) ? ui_tint(UI_BLUE) : (sel ? UI_CARD_HI : UI_CARD);
    display_fill_round_rect(8, y, LCD_WIDTH - 16, 30, 10, bg, COLOR_BLACK);
    display_fill_circle_aa(26, y + 15, 7, a->color, bg);
    char num[12];
    snprintf(num, sizeof(num), "%d", i + 1);
    display_text_over(44, y + 3, a->name, &font_m18, COLOR_WHITE);
    const char *right = (sel && ord_moving) ? "Moving" : num;
    int rw = display_text_width(&font_s14, right);
    display_text_over(LCD_WIDTH - 20 - rw, y + 7, right, &font_s14, (sel && ord_moving) ? UI_BLUE : UI_GRAY2);
}

static void ord_draw_rows(void)
{
    display_fill_rect(0, ST_ROW_Y0, LCD_WIDTH, ORD_VISIBLE * ST_ROW_H, COLOR_BLACK);
    for (int i = ord_top; i < ord_top + ORD_VISIBLE && i < ord_n; i++) ord_draw_row(i);
}

static void ord_draw(void)
{
    ui_clear_screen();
    ui_header("App Order", UI_GRAY);
    ord_draw_rows();
    ui_hint(ord_moving ? "UP/DN move   SEL drop" : "SEL pick up an app");
}

static void ord_open(void)
{
    ord_n = reg_count();
    for (int i = 0; i < ord_n; i++) ord_ids[i] = app_order_id(i);
    ord_sel = 0;
    ord_top = 0;
    ord_moving = false;
    st_edit = ST_EDIT_ORDER;
    ord_draw();
}

static void ord_button(btn_event_t evt)
{
    if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_SHORT) {
        ord_moving = !ord_moving;
        if (!ord_moving) {
            app_order_save(ord_ids, ord_n); // Dropped: save the new order
            ESP_LOGI(TAG, "[SETTINGS] App order saved");
        }
        ord_draw_row(ord_sel);
        ui_hint(ord_moving ? "UP/DN move   SEL drop" : "SEL pick up an app");
        return;
    }
    if (!ui_is_nav(evt)) return;
    int d = (evt.id == BTN_UP) ? -1 : 1;
    int to = ord_sel + d;
    if (to < 0 || to >= ord_n) return;
    if (ord_moving) { // Carry the app along
        int t = ord_ids[ord_sel]; ord_ids[ord_sel] = ord_ids[to]; ord_ids[to] = t;
    }
    int old = ord_sel, old_top = ord_top;
    ord_sel = to;
    if (ord_sel < ord_top) ord_top = ord_sel;
    if (ord_sel >= ord_top + ORD_VISIBLE) ord_top = ord_sel - ORD_VISIBLE + 1;
    if (ord_top != old_top) {
        ord_draw_rows();
    } else {
        ord_draw_row(old);
        ord_draw_row(ord_sel);
    }
}

static void st_draw(void)
{
    if (st_edit == ST_EDIT_ORDER) {
        ord_draw();
        return;
    }
    if (st_edit != ST_EDIT_NONE) {
        st_draw_editor(true);
        return;
    }
    ESP_LOGI(TAG, "[SETTINGS] > %s", st_labels[st_sel]);
    ui_clear_screen();
    ui_header("Settings", UI_GRAY);
    st_draw_rows();

    st_shown_sync_active = ble_time_sync_is_active();
    st_shown_sync_time = ble_time_sync_last_success();
}

static void st_enter(void)
{
    st_edit = ST_EDIT_NONE;
    st_sel = 0;
    st_top = 0;
    st_poll_ms = 0;
    st_draw();
}

static void st_exit(void)
{
    st_edit = ST_EDIT_NONE; // Abandon the editor (time changes are already applied live)
}

static void st_activate(void)
{
    watch_settings_t *cfg = settings_get();

    switch (st_sel) {
        case ST_CLOCK:
            cfg->use_24h = !cfg->use_24h;
            break;
        case ST_SET_TIME:
            st_edit = ST_EDIT_HOUR;
            st_draw();
            return;
        case ST_SYNC:
            if (ble_time_sync_is_active()) {
                ble_time_sync_stop();
                ESP_LOGI(TAG, "[SETTINGS] BLE time sync cancelled");
            } else {
                ble_time_sync_start();
                ESP_LOGI(TAG, "[SETTINGS] BLE time sync started - open Bluetooth on your phone");
            }
            st_draw_row(ST_SYNC);
            return; // Nothing to save
        case ST_PAIR:
            if (ble_pairing_seconds_left() > 0) {
                ble_pair_cancel();
            } else {
                ble_pair_new_phone(60);
            }
            st_draw_row(ST_PAIR);
            return; // Nothing to save
        case ST_FORGET:
            if (st_forget_armed_us && esp_timer_get_time() - st_forget_armed_us < ST_FORGET_CONFIRM_US) {
                ble_forget_all_phones();
                st_forget_armed_us = 0;
                st_draw_row(ST_PAIR);
            } else {
                st_forget_armed_us = esp_timer_get_time();
            }
            st_draw_row(ST_FORGET);
            return;
        case ST_ORDER:
            ord_open();
            return;
        case ST_NOTIF:
            cfg->notifications = !cfg->notifications;
            ble_notif_enable(cfg->notifications);
            break;
        case ST_NOTIF_SHOW:
            cfg->notif_show = (cfg->notif_show + 1) % NOTIF_SHOW_COUNT;
            break;
        case ST_TIMEOUT:
            cfg->timeout_idx = (cfg->timeout_idx + 1) % SETTINGS_TIMEOUT_COUNT;
            break;
        case ST_BRIGHTNESS:
            cfg->brightness_idx = (cfg->brightness_idx + 1) % SETTINGS_BRIGHTNESS_COUNT;
            display_set_brightness(settings_brightness_pct());
            break;
        case ST_RAISE_WAKE:
#if TILT_WAKE_ENABLED
            cfg->raise_wake = !cfg->raise_wake;
            break;
#else
            return;
#endif
        case ST_DTAP:
            cfg->dtap_action = (cfg->dtap_action + 1) % DTAP_COUNT;
            break;
        case ST_FLIP:
            cfg->flip_updn = !cfg->flip_updn;
            break;
        case ST_HOLD:
            cfg->hold_idx = (cfg->hold_idx + 1) % SETTINGS_HOLD_COUNT;
            buttons_set_long_press_ms(settings_hold_ms());
            break;
        default:
            return;
    }
    settings_save();
    ESP_LOGI(TAG, "[SETTINGS] %s changed", st_labels[st_sel]);
    st_draw_row(st_sel);
    if (st_sel == ST_CLOCK) {
        st_draw_row(ST_SYNC); // Its "synced at" time uses the clock format too
    }
}

static void st_button(btn_event_t evt)
{
    bool nav = ui_is_nav(evt);
    bool sel = (evt.id == BTN_SELECT && evt.type == BTN_EVENT_SHORT);
    if (!nav && !sel) return;

    if (st_edit == ST_EDIT_ORDER) {
        ord_button(evt);
        return;
    }

    // --- Time editor ---
    if (st_edit == ST_EDIT_HOUR || st_edit == ST_EDIT_MIN) {
        if (nav) {
            int d = (evt.id == BTN_UP) ? 1 : -1;
            if (st_edit == ST_EDIT_HOUR) time_adjust(d, 0);
            else                         time_adjust(0, d);
            st_draw_editor(false);
        } else if (evt.id == BTN_SELECT) {
            if (st_edit == ST_EDIT_HOUR) {
                st_edit = ST_EDIT_MIN;
                st_draw_editor(true);
            } else {
                ESP_LOGI(TAG, "[SETTINGS] Time saved");
                st_edit = ST_EDIT_NONE;
                st_draw();
            }
        }
        return;
    }

    // --- Menu ---
    if (nav) {
        int old = st_sel, old_top = st_top;
        st_sel = (evt.id == BTN_UP) ? (st_sel - 1 + ST_COUNT) % ST_COUNT : (st_sel + 1) % ST_COUNT;
        if (st_sel < st_top) st_top = st_sel;
        if (st_sel >= st_top + ST_VISIBLE) st_top = st_sel - ST_VISIBLE + 1;
        if (st_top != old_top) {
            st_draw_rows();      // Scrolled: redraw the whole visible list
        } else {
            st_draw_row(old);
            st_draw_row(st_sel);
        }
    } else if (evt.id == BTN_SELECT) {
        st_activate();
    }
}

static void st_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    if (st_edit == ST_EDIT_ORDER) return;
    if (st_edit != ST_EDIT_NONE) {
        st_edit_redraw_ms += dt_ms;
        if (st_edit_redraw_ms >= 1000) { // Minute may roll over while editing
            st_edit_redraw_ms = 0;
            st_draw_editor(false);
        }
        return;
    }

    // Watch the BLE sync so its row updates when pairing finishes
    st_poll_ms += dt_ms;
    if (st_poll_ms < 300) return;
    st_poll_ms = 0;

    // Pairing countdown / paired count, and the "Forget all" confirm timeout
    int pair_left = ble_pairing_seconds_left();
    int bonds = ble_bonded_count();
    if (pair_left != st_shown_pair_left || bonds != st_shown_bonds) {
        st_shown_pair_left = pair_left;
        st_shown_bonds = bonds;
        st_draw_row(ST_PAIR);
    }
    if (st_forget_armed_us && esp_timer_get_time() - st_forget_armed_us >= ST_FORGET_CONFIRM_US) {
        st_forget_armed_us = 0;
        st_draw_row(ST_FORGET);
    }

    bool active = ble_time_sync_is_active();
    time_t last = ble_time_sync_last_success();
    if (active != st_shown_sync_active || last != st_shown_sync_time) {
        if (last != st_shown_sync_time) {
            ESP_LOGI(TAG, "[SETTINGS] Time synced from phone");
        }
        st_shown_sync_active = active;
        st_shown_sync_time = last;
        st_draw_row(ST_SYNC);
    }
}

static const watch_app_t app_settings = {
    .name          = "Settings",
    .icon          = &icon_settings_grid,
    .color         = UI_GRAY,
    .on_enter      = st_enter,
    .on_exit       = st_exit,
    .on_button     = st_button,
    .on_double_tap = NULL,
    .on_tick       = st_tick,
    .on_draw       = st_draw,
};


// ============================================================================
// APP: NOTIFICATIONS (iPhone Notification Center, refreshed while awake)
// ============================================================================
// UP/DN scroll, SEL open / back. The list is fetched in the background every
// time the watch wakes (see ble_time_sync.c ANCS client).
#define NTF_CARD_H   56   // 3 cards: 36..212, clear of the footer at 219
#define NTF_CARD_GAP 4
#define NTF_VISIBLE  3

static ble_notif_t ntf_list[BLE_NOTIF_MAX];
static int      ntf_n = 0;
static int      ntf_sel = 0, ntf_top = 0;
static bool     ntf_detail = false;
static uint32_t ntf_shown_version = 0;
static bool     ntf_shown_refreshing = false;
static uint32_t ntf_poll_ms = 0;

static uint16_t ntf_app_color(const ble_notif_t *n)
{
    switch (n->category) {
        case 1: case 2: case 3: return UI_GREEN;   // Calls / voicemail
        case 4:                 return UI_BLUE;    // Social / messages
        case 5:                 return UI_RED;     // Calendar
        case 6:                 return UI_BLUE;    // Email
        case 8:                 return UI_PINK;    // Health & fitness
        default:                return UI_GRAY;
    }
}

static void ntf_age(time_t when, char *buf, size_t len)
{
    if (!when) { buf[0] = '\0'; return; }
    long d = (long)(time(NULL) - when);
    if (d < 60)              snprintf(buf, len, "now");
    else if (d < 3600)       snprintf(buf, len, "%ldm ago", d / 60);
    else if (d < 86400)      snprintf(buf, len, "%ldh ago", d / 3600);
    else                     snprintf(buf, len, "%ldd ago", d / 86400);
}

// "Unseen" filter: newest notification time you've already looked at on the
// watch. Kept across deep sleep (RTC memory); a full power-off shows all again.
RTC_DATA_ATTR static time_t ntf_seen_until = 0;

static bool ntf_keep(const ble_notif_t *n)
{
    switch (settings_get()->notif_show) {
        case NOTIF_SHOW_UNSEEN:
            return n->when == 0 || n->when > ntf_seen_until;
        case NOTIF_SHOW_RECENT: {
            time_t now = time(NULL);
            if (now < 1700000000 || n->when == 0) return true;   // Clock not set yet: don't hide anything
            return now - n->when <= NOTIF_RECENT_S;
        }
        default:
            return true;
    }
}

// Copy the phone's list, keeping only what the "Show" setting allows
static int ntf_copy_filtered(ble_notif_t *out)
{
    static ble_notif_t raw[BLE_NOTIF_MAX];   // Static: ~3 KB, too big for the stack
    int n = ble_notif_copy(raw, BLE_NOTIF_MAX), k = 0;
    for (int i = 0; i < n; i++) {
        if (ntf_keep(&raw[i])) {
            if (out) out[k] = raw[i];
            k++;
        }
    }
    return k;
}

static void ntf_reload(void)
{
    ntf_n = ntf_copy_filtered(ntf_list);
    ntf_shown_version = ble_notif_version();
    if (ntf_sel >= ntf_n) ntf_sel = ntf_n ? ntf_n - 1 : 0;
    if (ntf_top > ntf_sel) ntf_top = ntf_sel;
}

static int ntf_badge(void)
{
    if (settings_get()->notif_show == NOTIF_SHOW_ALL) return ble_notif_count();
    return ntf_copy_filtered(NULL);
}

static void ntf_draw_card(int i)
{
    int slot = i - ntf_top;
    if (slot < 0 || slot >= NTF_VISIBLE) return;
    int y = UI_CONTENT_Y + 2 + slot * (NTF_CARD_H + NTF_CARD_GAP);
    const ble_notif_t *n = &ntf_list[i];
    uint16_t bg = (i == ntf_sel) ? UI_CARD_HI : UI_CARD;
    char buf[128], age[16];

    display_fill_round_rect(8, y, LCD_WIDTH - 16, NTF_CARD_H, 14, bg, COLOR_BLACK);
    ntf_age(n->when, age, sizeof(age));
    int age_w = display_text_width(&font_s14, age);
    // Transparent text so the three lines can sit close without clipping each other
    ui_fit_text(&font_s14, n->app, LCD_WIDTH - 48 - age_w, buf, sizeof(buf));
    display_text_over(18, y + 1, buf, &font_s14, ntf_app_color(n));
    display_text_over(LCD_WIDTH - 18 - age_w, y + 1, age, &font_s14, UI_GRAY2);
    ui_fit_text(&font_m18, n->title[0] ? n->title : n->app, LCD_WIDTH - 36, buf, sizeof(buf));
    display_text_over(18, y + 16, buf, &font_m18, COLOR_WHITE);
    ui_fit_text(&font_s14, n->message, LCD_WIDTH - 36, buf, sizeof(buf));
    display_text_over(18, y + 36, buf, &font_s14, UI_GRAY);
}

static void ntf_draw_footer(void)
{
    bool ref = ble_notif_refreshing();
    ntf_shown_refreshing = ref;
    if (ntf_n > NTF_VISIBLE || ref) {
        char buf[32];
        if (ref) snprintf(buf, sizeof(buf), "Updating from iPhone...");
        else     snprintf(buf, sizeof(buf), "%d of %d", ntf_sel + 1, ntf_n);
        display_text_box(0, LCD_HEIGHT - font_s14.line_h - 2, LCD_WIDTH, buf, &font_s14,
                         ref ? UI_BLUE : UI_GRAY2, COLOR_BLACK, ALIGN_CENTER);
    } else {
        display_fill_rect(0, LCD_HEIGHT - font_s14.line_h - 2, LCD_WIDTH, font_s14.line_h + 2, COLOR_BLACK);
    }
}

// Detail view: title + age, then the message in a scrolling window.
// DOWN scrolls the message; at its end DOWN goes to the next notification.
static int ntf_scroll = 0;       // First message line shown
static int ntf_msg_lines = 0;    // Total message lines
static int ntf_msg_rows = 0;     // Lines that fit on screen
static int ntf_rows0 = 1;        // Lines that fit on the first page (it also has the title)

static void ntf_draw_detail(void)
{
    const ble_notif_t *n = &ntf_list[ntf_sel];
    ui_clear_screen();
    char hdr[24];
    snprintf(hdr, sizeof(hdr), "%s", n->app);
    ui_header(hdr, ntf_app_color(n));

    char age[16];
    ntf_age(n->when, age, sizeof(age));
    const int bottom = LCD_HEIGHT - font_s14.line_h - 4;   // Above the hint line
    int y = UI_CONTENT_Y + 2;
    if (ntf_scroll == 0) {
        y = ui_draw_wrapped(12, y, LCD_WIDTH - 24, n->title, &font_m18, COLOR_WHITE, COLOR_BLACK, 2);
        display_text_box(12, y, LCD_WIDTH - 24, age, &font_s14, UI_GRAY2, COLOR_BLACK, ALIGN_LEFT);
        y += font_s14.line_h + 4;
    }
    ntf_msg_rows = (bottom - y) / font_s14.line_h;
    if (ntf_msg_rows < 1) ntf_msg_rows = 1;
    if (ntf_scroll == 0) ntf_rows0 = ntf_msg_rows;
    ui_draw_wrapped_ex(12, y, LCD_WIDTH - 24, n->message, &font_s14, COLOR_WHITE, COLOR_BLACK,
                       ntf_scroll, ntf_msg_rows, &ntf_msg_lines);

    bool more = ntf_scroll + ntf_msg_rows < ntf_msg_lines;
    char hint[40];
    snprintf(hint, sizeof(hint), "%s   %d/%d", more ? "DN more" : "UP/DN next", ntf_sel + 1, ntf_n);
    ui_hint(hint);
}

static void ntf_draw(void)
{
    if (ntf_detail && ntf_n > 0) {
        ntf_draw_detail();
        return;
    }
    ntf_detail = false;
    ui_clear_screen();
    ui_header("Notifications", UI_RED);
    if (ntf_n == 0) {
        const watch_settings_t *cfg = settings_get();
        const char *sub = !cfg->notifications                    ? "Turned off in Settings"
                        : cfg->notif_show == NOTIF_SHOW_UNSEEN   ? "Showing unseen only"
                        : cfg->notif_show == NOTIF_SHOW_RECENT   ? "Showing last 2 hours"
                        :                                          "Shows your iPhone's alerts";
        display_text_box(0, 104, LCD_WIDTH, cfg->notif_show == NOTIF_SHOW_ALL ? "No Notifications" : "Nothing New",
                         &font_m18, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
        display_text_box(0, 132, LCD_WIDTH, sub, &font_s14, UI_GRAY2, COLOR_BLACK, ALIGN_CENTER);
    } else {
        for (int i = ntf_top; i < ntf_top + NTF_VISIBLE && i < ntf_n; i++) {
            ntf_draw_card(i);
        }
    }
    ntf_draw_footer();
}

static void ntf_enter(void)
{
    ble_notif_set_live(true); // Stay connected while open: new notifications show up as they arrive
    ntf_sel = 0;
    ntf_top = 0;
    ntf_detail = false;
    ntf_poll_ms = 0;
    ntf_reload();
    ntf_draw();
}

// Everything that was on screen now counts as seen
static void ntf_mark_seen(void)
{
    for (int i = 0; i < ntf_n; i++) {
        if (ntf_list[i].when > ntf_seen_until) ntf_seen_until = ntf_list[i].when;
    }
}

static void ntf_exit(void)
{
    ntf_mark_seen();
    ble_notif_set_live(false); // Hang up (unless Media etc. still needs the link)
}

static void ntf_button(btn_event_t evt)
{
    if (ntf_n == 0) return;
    if (evt.id == BTN_SELECT) {
        if (evt.type != BTN_EVENT_SHORT) return;
        ntf_detail = !ntf_detail;
        ntf_scroll = 0;
        if (!ntf_detail && ble_notif_version() != ntf_shown_version) {
            ntf_reload(); // Something new arrived while reading
            ntf_sel = 0;
            ntf_top = 0;
        }
        ntf_draw();
        return;
    }
    if (!ui_is_nav(evt)) return;
    if (ntf_detail) {
        // Scroll the message first; past its ends, move to the next/previous one
        if (evt.id == BTN_DOWN && ntf_scroll + ntf_msg_rows < ntf_msg_lines) {
            int step = ntf_msg_rows - 1;          // Keep one line of overlap
            ntf_scroll += step < 1 ? 1 : step;
            ntf_draw_detail();
            return;
        }
        if (evt.id == BTN_UP && ntf_scroll > 0) {
            int step = ntf_msg_rows - 1;
            ntf_scroll -= step < 1 ? 1 : step;
            if (ntf_scroll <= ntf_rows0 - 1) ntf_scroll = 0;   // Back to the page with the title
            ntf_draw_detail();
            return;
        }
        ntf_scroll = 0;
    }
    int old = ntf_sel, old_top = ntf_top;
    if (evt.id == BTN_UP && ntf_sel > 0) ntf_sel--;
    if (evt.id == BTN_DOWN && ntf_sel < ntf_n - 1) ntf_sel++;
    if (ntf_sel == old) return;
    if (ntf_detail) {
        ntf_draw_detail();
        return;
    }
    if (ntf_sel < ntf_top) ntf_top = ntf_sel;
    if (ntf_sel >= ntf_top + NTF_VISIBLE) ntf_top = ntf_sel - NTF_VISIBLE + 1;
    if (ntf_top != old_top) {
        display_fill_rect(0, UI_CONTENT_Y, LCD_WIDTH, NTF_VISIBLE * (NTF_CARD_H + NTF_CARD_GAP) + 2, COLOR_BLACK);
        for (int i = ntf_top; i < ntf_top + NTF_VISIBLE && i < ntf_n; i++) ntf_draw_card(i);
    } else {
        ntf_draw_card(old);
        ntf_draw_card(ntf_sel);
    }
    ntf_draw_footer();
}

static void ntf_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    ntf_poll_ms += dt_ms;
    if (ntf_poll_ms < 300) return;
    ntf_poll_ms = 0;
    if (ble_notif_version() != ntf_shown_version && !ntf_detail) {
        // New/removed notification (live update). While reading one, wait until it's closed.
        ntf_reload();
        if (ntf_sel >= ntf_n) ntf_sel = ntf_n ? ntf_n - 1 : 0;
        if (ntf_top > ntf_sel) ntf_top = ntf_sel;
        ntf_draw();
    } else if (ble_notif_refreshing() != ntf_shown_refreshing && !ntf_detail) {
        ntf_draw_footer();
    }
}

static const watch_app_t app_notifs = {
    .name          = "Notifications",
    .icon          = &icon_notifs_grid,
    .color         = UI_RED,
    .on_enter      = ntf_enter,
    .on_exit       = ntf_exit,
    .on_button     = ntf_button,
    .on_tick       = ntf_tick,
    .on_draw       = ntf_draw,
    .badge         = ntf_badge,
};

// ============================================================================
// APP: WORKOUT (interval timer)
// ============================================================================
// Setup: UP/DN pick a row, SEL changes it / starts.
// Running: SEL pause/resume, DOWN (paused) ends. 3-2-1 LED ticks before each
// phase change, a double pulse when it changes (haptics later via alert.c).
typedef enum { WK_SETUP = 0, WK_READY, WK_WORK, WK_REST, WK_DONE } wk_phase_t;
enum { WK_ROW_WORK = 0, WK_ROW_REST, WK_ROW_ROUNDS, WK_ROW_START, WK_ROW_COUNT };

#define WK_READY_S   3
#define WK_RING_CX   120
#define WK_RING_CY   124
#define WK_RING_R    86

static wk_phase_t wk_phase = WK_SETUP;
static int        wk_row = WK_ROW_START;
static int        wk_round = 1;
static bool       wk_paused = false;
static uint64_t   wk_phase_start_us = 0, wk_phase_len_us = 0, wk_pause_left_us = 0;
static uint64_t   wk_total_start_us = 0;
static int        wk_last_sec = -1, wk_last_sweep = -1;

static void wk_fmt_secs(int s, char *buf, size_t len)
{
    snprintf(buf, len, "%d:%02d", s / 60, s % 60);
}

static uint64_t wk_left_us(void)
{
    if (wk_paused) return wk_pause_left_us;
    uint64_t el = mono_us() - wk_phase_start_us;
    return el >= wk_phase_len_us ? 0 : wk_phase_len_us - el;
}

static void wk_draw_setup_row(int r)
{
    int y = UI_CONTENT_Y + 4 + r * 38;
    bool sel = (r == wk_row);
    if (r == WK_ROW_START) {
        ui_pill(40, y + 8, LCD_WIDTH - 80, 40, "Start", sel ? UI_GREEN : ui_tint(UI_GREEN), sel ? COLOR_BLACK : UI_GREEN);
        return;
    }
    static const char *labels[] = { "Work", "Rest", "Rounds" };
    char val[16];
    if (r == WK_ROW_WORK)   wk_fmt_secs(settings_wk_work_s(), val, sizeof(val));
    if (r == WK_ROW_REST)   wk_fmt_secs(settings_wk_rest_s(), val, sizeof(val));
    if (r == WK_ROW_ROUNDS) snprintf(val, sizeof(val), "%d", settings_get()->wk_rounds);
    uint16_t bg = sel ? UI_CARD_HI : UI_CARD;
    display_fill_round_rect(8, y, LCD_WIDTH - 16, 32, 10, bg, COLOR_BLACK);
    display_text_box(18, y + 4, 100, labels[r], &font_m18, COLOR_WHITE, bg, ALIGN_LEFT);
    display_text_box(120, y + 4, LCD_WIDTH - 138, val, &font_m18,
                     r == WK_ROW_WORK ? UI_GREEN : (r == WK_ROW_REST ? UI_BLUE : UI_GRAY), bg, ALIGN_RIGHT);
}

static void wk_draw_running(bool full)
{
    uint16_t col = (wk_phase == WK_WORK) ? UI_GREEN : (wk_phase == WK_REST ? UI_BLUE : UI_ORANGE);
    if (wk_paused) col = UI_GRAY;
    const char *label = (wk_phase == WK_WORK) ? "WORK" : (wk_phase == WK_REST ? "REST" : "GET READY");

    if (full) {
        display_text_box(WK_RING_CX - 60, WK_RING_CY - 42, 120, label, &font_m18, col, COLOR_BLACK, ALIGN_CENTER);
        char rnd[24];
        snprintf(rnd, sizeof(rnd), wk_paused ? "Paused" : "Round %d of %d", wk_round, settings_get()->wk_rounds);
        display_text_box(WK_RING_CX - 60, WK_RING_CY + 24, 120, rnd, &font_s14, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
        wk_last_sec = -1;
        wk_last_sweep = -1;
    }

    uint64_t left = wk_left_us();
    int sec = (int)((left + 999999ULL) / 1000000ULL);
    if (sec != wk_last_sec) {
        wk_last_sec = sec;
        char buf[12];
        wk_fmt_secs(sec, buf, sizeof(buf));
        display_text_box(WK_RING_CX - 58, WK_RING_CY - 22, 116, buf, &font_xl40, COLOR_WHITE, COLOR_BLACK, ALIGN_CENTER);
    }
    int sweep = wk_phase_len_us ? (int)((left * 360ULL) / wk_phase_len_us) : 0;
    if (sweep != wk_last_sweep) {
        wk_last_sweep = sweep;
        display_draw_ring(WK_RING_CX, WK_RING_CY, WK_RING_R, 8, sweep, col, UI_TRACK, COLOR_BLACK);
    }
}

static void wk_draw(void)
{
    ui_clear_screen();
    ui_header("Workout", UI_GREEN);
    if (wk_phase == WK_SETUP) {
        for (int r = 0; r < WK_ROW_COUNT; r++) wk_draw_setup_row(r);
        ui_hint("UP/DN select   SEL change");
    } else if (wk_phase == WK_DONE) {
        display_fill_round_rect(16, 56, LCD_WIDTH - 32, 120, 28, ui_tint(UI_GREEN), COLOR_BLACK);
        display_text_box(24, 72, LCD_WIDTH - 48, "Done!", &font_xl40, UI_GREEN, ui_tint(UI_GREEN), ALIGN_CENTER);
        char buf[32];
        int total = (int)((mono_us() - wk_total_start_us) / 1000000ULL);
        snprintf(buf, sizeof(buf), "%d rounds  %d:%02d", settings_get()->wk_rounds, total / 60, total % 60);
        display_text_box(24, 128, LCD_WIDTH - 48, buf, &font_m18, COLOR_WHITE, ui_tint(UI_GREEN), ALIGN_CENTER);
        ui_hint("SEL new workout");
    } else {
        wk_draw_running(true);
        ui_hint(wk_paused ? "SEL resume   DN end" : "SEL pause");
    }
}

static void wk_start_phase(wk_phase_t p, int seconds)
{
    wk_phase = p;
    wk_phase_start_us = mono_us();
    wk_phase_len_us = (uint64_t)seconds * 1000000ULL;
    if (p != WK_READY) alert_start(ALERT_PHASE);
}

static void wk_next_phase(void)
{
    if (wk_phase == WK_READY) {
        wk_start_phase(WK_WORK, settings_wk_work_s());
    } else if (wk_phase == WK_WORK) {
        if (wk_round >= settings_get()->wk_rounds) {
            wk_phase = WK_DONE;
            alert_start(ALERT_PHASE);
            ESP_LOGI(TAG, "[WORKOUT] Complete");
        } else {
            wk_start_phase(WK_REST, settings_wk_rest_s());
        }
    } else if (wk_phase == WK_REST) {
        wk_round++;
        wk_start_phase(WK_WORK, settings_wk_work_s());
    }
    wk_draw();
}

static void wk_enter(void)
{
    if (wk_phase == WK_DONE) wk_phase = WK_SETUP;
    wk_draw();
}

static void wk_button(btn_event_t evt)
{
    watch_settings_t *cfg = settings_get();
    if (wk_phase == WK_SETUP && ui_is_nav(evt)) {
        int old = wk_row;
        wk_row = (evt.id == BTN_UP) ? (wk_row + WK_ROW_COUNT - 1) % WK_ROW_COUNT : (wk_row + 1) % WK_ROW_COUNT;
        wk_draw_setup_row(old);
        wk_draw_setup_row(wk_row);
        return;
    }
    if (evt.type != BTN_EVENT_SHORT) return;

    if (wk_phase == WK_SETUP) {
        if (evt.id == BTN_UP || evt.id == BTN_DOWN) {
            int old = wk_row;
            wk_row = (evt.id == BTN_UP) ? (wk_row + WK_ROW_COUNT - 1) % WK_ROW_COUNT : (wk_row + 1) % WK_ROW_COUNT;
            wk_draw_setup_row(old);
            wk_draw_setup_row(wk_row);
        } else if (evt.id == BTN_SELECT) {
            if (wk_row == WK_ROW_START) {
                wk_round = 1;
                wk_paused = false;
                wk_total_start_us = mono_us();
                wk_start_phase(WK_READY, WK_READY_S);
                ESP_LOGI(TAG, "[WORKOUT] Start: %d x (%ds work / %ds rest)", cfg->wk_rounds,
                         settings_wk_work_s(), settings_wk_rest_s());
                wk_draw();
                return;
            }
            if (wk_row == WK_ROW_WORK)   cfg->wk_work_idx = (cfg->wk_work_idx + 1) % WK_WORK_COUNT;
            if (wk_row == WK_ROW_REST)   cfg->wk_rest_idx = (cfg->wk_rest_idx + 1) % WK_REST_COUNT;
            if (wk_row == WK_ROW_ROUNDS) cfg->wk_rounds = (cfg->wk_rounds % 20) + 1;
            settings_save();
            wk_draw_setup_row(wk_row);
        }
        return;
    }

    if (wk_phase == WK_DONE) {
        if (evt.id == BTN_SELECT) {
            wk_phase = WK_SETUP;
            wk_draw();
        }
        return;
    }

    // Running
    if (evt.id == BTN_SELECT) {
        if (wk_paused) {
            wk_phase_start_us = mono_us() - (wk_phase_len_us - wk_pause_left_us);
            wk_paused = false;
        } else {
            wk_pause_left_us = wk_left_us();
            wk_paused = true;
        }
        wk_draw();
    } else if (evt.id == BTN_DOWN && wk_paused) {
        wk_phase = WK_SETUP;
        wk_paused = false;
        wk_draw();
    }
}

static void wk_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    if (wk_phase == WK_SETUP || wk_phase == WK_DONE || wk_paused) return;
    uint64_t left = wk_left_us();
    int sec = (int)((left + 999999ULL) / 1000000ULL);
    if (sec != wk_last_sec && sec >= 1 && sec <= 3) {
        alert_start(ALERT_TICK); // 3-2-1 countdown cue
    }
    if (left == 0) {
        wk_next_phase();
        return;
    }
    wk_draw_running(false);
}

static bool wk_running(void)
{
    return (wk_phase == WK_READY || wk_phase == WK_WORK || wk_phase == WK_REST) && !wk_paused;
}

static const watch_app_t app_workout = {
    .name          = "Workout",
    .icon          = &icon_workout_grid,
    .color         = UI_GREEN,
    .on_enter      = wk_enter,
    .on_button     = wk_button,
    .on_tick       = wk_tick,
    .on_draw       = wk_draw,
};

// ============================================================================
// APP: FLASHLIGHT
// ============================================================================
// Full white screen. UP/DN = brighter / dimmer. Leaving restores your normal
// brightness. The normal screen timeout still applies (saves battery).
static const uint8_t fl_levels[] = { 25, 50, 75, 100 };
#define FL_LEVEL_COUNT (sizeof(fl_levels) / sizeof(fl_levels[0]))
static int fl_level = FL_LEVEL_COUNT - 1; // Start at 100 %

static void fl_draw(void)
{
    ui_clear_screen();
    ui_hide_status();
    display_fill_color(COLOR_WHITE);
    char buf[24];
    snprintf(buf, sizeof(buf), "%u%%", fl_levels[fl_level]);
    display_text_box(0, LCD_HEIGHT - font_m18.line_h - 22, LCD_WIDTH, buf, &font_m18,
                     UI_RGB565(170, 170, 170), COLOR_WHITE, ALIGN_CENTER);
    display_text_box(0, LCD_HEIGHT - font_s14.line_h - 4, LCD_WIDTH, "UP brighter   DN dimmer", &font_s14,
                     UI_RGB565(200, 200, 200), COLOR_WHITE, ALIGN_CENTER);
    display_set_brightness(fl_levels[fl_level]);
}

static void fl_enter(void)
{
    fl_level = FL_LEVEL_COUNT - 1;
    fl_draw();
}

static void fl_exit(void)
{
    display_set_brightness(settings_brightness_pct());
}

static void fl_button(btn_event_t evt)
{
    if (evt.type != BTN_EVENT_SHORT) return;
    if (evt.id == BTN_UP && fl_level < (int)FL_LEVEL_COUNT - 1) fl_level++;
    if (evt.id == BTN_DOWN && fl_level > 0) fl_level--;
    fl_draw();
}

static const watch_app_t app_flashlight = {
    .name          = "Flashlight",
    .icon          = &icon_flashlight_grid,
    .color         = UI_RGB565(255, 204, 0),
    .on_enter      = fl_enter,
    .on_exit       = fl_exit,
    .on_button     = fl_button,
    .on_draw       = fl_draw,
};

// ============================================================================
// APP: CAMERA REMOTE
// ============================================================================
// Open the iPhone Camera app, then: SEL / UP = take photo, DOWN = 3 s timer.
// Works because iPhone's camera treats a Bluetooth "Volume Up" as the shutter.
#define CAM_CY 126
static bool     cam_conn_shown = false;
static uint32_t cam_poll_ms = 0;
static int      cam_countdown = 0;       // Seconds left on the self-timer (0 = off)
static uint64_t cam_next_us = 0;

static void cam_draw_status(bool conn)
{
    display_fill_round_rect(56, 40, 128, 26, 13, UI_CARD, COLOR_BLACK);
    display_text_box(66, 43, 108, conn ? "Connected" : "Connecting...", &font_s14,
                     conn ? UI_GREEN : UI_YELLOW, UI_CARD, ALIGN_CENTER);
    cam_conn_shown = conn;
}

static void cam_draw_shutter(bool pressed, int countdown)
{
    display_fill_circle_aa(LCD_WIDTH / 2, CAM_CY, 48, COLOR_BLACK, COLOR_BLACK);
    display_draw_ring(LCD_WIDTH / 2, CAM_CY, 46, 4, 360, COLOR_WHITE, COLOR_WHITE, COLOR_BLACK);
    uint16_t inner = pressed ? UI_GRAY : COLOR_WHITE;
    display_fill_circle_aa(LCD_WIDTH / 2, CAM_CY, 37, inner, COLOR_BLACK);
    if (countdown > 0) {
        char buf[12];
        snprintf(buf, sizeof(buf), "%d", countdown);
        int tw = display_text_width(&font_xl40, buf);
        display_text_over(LCD_WIDTH / 2 - tw / 2, CAM_CY - 25, buf, &font_xl40, COLOR_BLACK);
    }
}

static void cam_draw(void)
{
    ui_clear_screen();
    ui_header("Camera", UI_BLUE);
    cam_draw_status(ble_hid_is_connected());
    cam_draw_shutter(false, cam_countdown);
    display_text_box(0, 186, LCD_WIDTH, "Open Camera on iPhone", &font_s14, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
    ui_hint("SEL shoot   DN 3 s timer");
}

static void cam_shoot(void)
{
    ESP_LOGI(TAG, "[CAMERA] Shutter");
    ble_hid_send_key(BLE_HID_VOL_UP);
    cam_draw_shutter(true, 0);
    display_flush();
    vTaskDelay(pdMS_TO_TICKS(120));
    cam_draw_shutter(false, 0);
}

static void cam_enter(void)
{
    cam_poll_ms = 0;
    cam_countdown = 0;
    ble_hid_mode_start();
    cam_draw();
}

static void cam_exit(void)
{
    cam_countdown = 0;
    ble_hid_mode_stop();
}

static void cam_button(btn_event_t evt)
{
    if (evt.type != BTN_EVENT_SHORT) return;
    if (cam_countdown > 0) {           // Any button cancels the self-timer
        cam_countdown = 0;
        cam_draw_shutter(false, 0);
        return;
    }
    if (evt.id == BTN_SELECT || evt.id == BTN_UP) {
        cam_shoot();
    } else if (evt.id == BTN_DOWN) {
        cam_countdown = 3;
        cam_next_us = mono_us() + 1000000ULL;
        alert_start(ALERT_TICK);
        cam_draw_shutter(false, cam_countdown);
    }
}

static void cam_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    if (cam_countdown > 0 && mono_us() >= cam_next_us) {
        cam_countdown--;
        cam_next_us += 1000000ULL;
        if (cam_countdown == 0) {
            cam_shoot();
        } else {
            alert_start(ALERT_TICK);
            cam_draw_shutter(false, cam_countdown);
        }
    }
    cam_poll_ms += dt_ms;
    if (cam_poll_ms >= 250) {
        cam_poll_ms = 0;
        bool conn = ble_hid_is_connected();
        if (conn != cam_conn_shown) cam_draw_status(conn);
    }
}

static const watch_app_t app_camera = {
    .name          = "Camera",
    .icon          = &icon_camera_grid,
    .color         = UI_BLUE,
    .on_enter      = cam_enter,
    .on_exit       = cam_exit,
    .on_button     = cam_button,
    .on_tick       = cam_tick,
    .on_draw       = cam_draw,
};

// ============================================================================
// APP: SNAKE
// ============================================================================
// UP = turn left, DOWN = turn right (relative to the snake), SEL = start/pause.
#define SN_COLS   18
#define SN_ROWS   15
#define SN_CELL   12
#define SN_X0     ((LCD_WIDTH - SN_COLS * SN_CELL) / 2)
#define SN_Y0     40
#define SN_MAXLEN (SN_COLS * SN_ROWS)

typedef enum { SN_READY = 0, SN_RUN, SN_PAUSE, SN_OVER } sn_state_t;

RTC_DATA_ATTR static int sn_best = 0;
static sn_state_t sn_state = SN_READY;
static uint8_t  sn_x[SN_MAXLEN], sn_y[SN_MAXLEN];
static int      sn_len, sn_head;          // Ring buffer: head index, length
static int      sn_dir;                   // 0 right, 1 down, 2 left, 3 up
static int      sn_pending_turn = 0;      // -1 left, +1 right
static int      sn_food_x, sn_food_y;
static int      sn_score;
static uint32_t sn_step_ms, sn_accum_ms;

static void sn_cell(int cx, int cy, uint16_t color)
{
    int x = SN_X0 + cx * SN_CELL, y = SN_Y0 + cy * SN_CELL;
    if (color == UI_CARD) {
        display_fill_rect(x, y, SN_CELL, SN_CELL, UI_CARD);
    } else {
        display_fill_round_rect(x + 1, y + 1, SN_CELL - 2, SN_CELL - 2, 3, color, UI_CARD);
    }
}

static bool sn_on_snake(int x, int y)
{
    for (int i = 0; i < sn_len; i++) {
        int k = (sn_head - i + SN_MAXLEN) % SN_MAXLEN;
        if (sn_x[k] == x && sn_y[k] == y) return true;
    }
    return false;
}

static void sn_pick_food(void)
{
    do {
        sn_food_x = (int)(esp_random() % SN_COLS);
        sn_food_y = (int)(esp_random() % SN_ROWS);
    } while (sn_on_snake(sn_food_x, sn_food_y));
}

static void sn_place_food(void)
{
    sn_pick_food();
    sn_cell(sn_food_x, sn_food_y, UI_RED);
}

static void sn_draw_score(void)
{
    char buf[24];
    snprintf(buf, sizeof(buf), "Snake  %d", sn_score);
    display_text_box(UI_MARGIN, UI_HEADER_Y, 110, buf, &font_m18, UI_TEAL, COLOR_BLACK, ALIGN_LEFT);
}

static void sn_reset(void)
{
    sn_len = 3;
    sn_head = 2;
    for (int i = 0; i < 3; i++) { sn_x[i] = (uint8_t)(4 + i); sn_y[i] = SN_ROWS / 2; }
    sn_dir = 0;
    sn_pending_turn = 0;
    sn_score = 0;
    sn_step_ms = 180;
    sn_accum_ms = 0;
}

static void sn_draw_board(void)
{
    display_fill_round_rect(SN_X0 - 4, SN_Y0 - 4, SN_COLS * SN_CELL + 8, SN_ROWS * SN_CELL + 8, 8, UI_CARD, COLOR_BLACK);
    for (int i = 0; i < sn_len; i++) {
        int k = (sn_head - i + SN_MAXLEN) % SN_MAXLEN;
        sn_cell(sn_x[k], sn_y[k], i == 0 ? UI_GREEN : UI_RGB565(30, 160, 70));
    }
    sn_cell(sn_food_x, sn_food_y, UI_RED);
}

static void sn_overlay(const char *title, const char *sub)
{
    display_fill_round_rect(34, 84, LCD_WIDTH - 68, 84, 18, UI_CARD_HI, UI_CARD);
    display_text_box(40, 96, LCD_WIDTH - 80, title, &font_l24, COLOR_WHITE, UI_CARD_HI, ALIGN_CENTER);
    display_text_box(40, 132, LCD_WIDTH - 80, sub, &font_s14, UI_GRAY, UI_CARD_HI, ALIGN_CENTER);
}

static void sn_draw(void)
{
    ui_clear_screen();
    ui_header("Snake", UI_TEAL);
    sn_draw_score();
    sn_draw_board();
    if (sn_state == SN_READY) sn_overlay("Snake", "SEL start  UP/DN turn");
    if (sn_state == SN_PAUSE) sn_overlay("Paused", "SEL resume");
    if (sn_state == SN_OVER) {
        char sub[32];
        snprintf(sub, sizeof(sub), "Score %d   Best %d", sn_score, sn_best);
        sn_overlay("Game Over", sub);
    }
}

static void sn_enter(void)
{
    if (sn_state != SN_PAUSE) {
        sn_reset();
        sn_state = SN_READY;
        sn_food_x = SN_COLS - 4;
        sn_food_y = SN_ROWS / 2;
    }
    sn_draw();
}

static void sn_exit(void)
{
    if (sn_state == SN_RUN) sn_state = SN_PAUSE;
}

static void sn_button(btn_event_t evt)
{
    if (evt.type != BTN_EVENT_SHORT) return;
    if (evt.id == BTN_SELECT) {
        if (sn_state == SN_RUN) {
            sn_state = SN_PAUSE;
        } else if (sn_state == SN_OVER || sn_state == SN_READY) {
            sn_reset();
            sn_state = SN_RUN;
            sn_pick_food();   // Choose the food first so the fresh board shows only one
            sn_draw();
            return;
        } else {
            sn_state = SN_RUN;
        }
        sn_draw();
    } else if (sn_state == SN_RUN) {
        sn_pending_turn = (evt.id == BTN_UP) ? -1 : 1;
    }
}

static void sn_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    if (sn_state != SN_RUN) return;
    sn_accum_ms += dt_ms;
    if (sn_accum_ms < sn_step_ms) return;
    sn_accum_ms = 0;

    if (sn_pending_turn) {
        sn_dir = (sn_dir + sn_pending_turn + 4) % 4;
        sn_pending_turn = 0;
    }
    static const int dx[] = { 1, 0, -1, 0 }, dy[] = { 0, 1, 0, -1 };
    int nx = sn_x[sn_head] + dx[sn_dir], ny = sn_y[sn_head] + dy[sn_dir];
    bool grow = (nx == sn_food_x && ny == sn_food_y);

    // Tail moves out of the way this step unless we grow
    int tail = (sn_head - sn_len + 1 + SN_MAXLEN) % SN_MAXLEN;
    bool hit_self = false;
    for (int i = 0; i < sn_len - (grow ? 0 : 1); i++) {
        int k = (sn_head - i + SN_MAXLEN) % SN_MAXLEN;
        if (sn_x[k] == nx && sn_y[k] == ny) hit_self = true;
    }
    if (nx < 0 || ny < 0 || nx >= SN_COLS || ny >= SN_ROWS || hit_self) {
        sn_state = SN_OVER;
        if (sn_score > sn_best) sn_best = sn_score;
        alert_start(ALERT_PHASE);
        ESP_LOGI(TAG, "[SNAKE] Game over, score %d", sn_score);
        sn_draw();
        return;
    }

    sn_cell(sn_x[sn_head], sn_y[sn_head], UI_RGB565(30, 160, 70)); // Old head becomes body
    if (!grow) {
        sn_cell(sn_x[tail], sn_y[tail], UI_CARD);
    }
    sn_head = (sn_head + 1) % SN_MAXLEN;
    sn_x[sn_head] = (uint8_t)nx;
    sn_y[sn_head] = (uint8_t)ny;
    sn_cell(nx, ny, UI_GREEN);

    if (grow) {
        sn_len++;
        sn_score++;
        if (sn_step_ms > 80) sn_step_ms -= 6; // Speed up
        sn_draw_score();
        if (sn_len < SN_MAXLEN) sn_place_food();
    }
}

static bool sn_running(void)
{
    return sn_state == SN_RUN;
}

static const watch_app_t app_snake = {
    .name          = "Snake",
    .icon          = &icon_snake_grid,
    .color         = UI_TEAL,
    .on_enter      = sn_enter,
    .on_exit       = sn_exit,
    .on_button     = sn_button,
    .on_tick       = sn_tick,
    .on_draw       = sn_draw,
};

// ============================================================================
// WATCH FACE, APP GRID, POWER-OFF OVERLAY & APP MANAGER
// ============================================================================
// Screens:  FACE (home: date, big time, complications)
//           GRID (3x3 pages of app icons)
//           APP  (an app is running)
// Buttons:  FACE  SEL apps | UP/DN notifications | hold SEL power off
//           GRID  UP/DN move (hold = keep moving) | SEL open | hold SEL face
//           APP   hold SEL back (to the face or grid, wherever you came from)

// Every app, in a FIXED order: the index is the app's saved ID for
// "App order". Never reorder this list - add new apps at the end.
static const watch_app_t *const all_apps[] = {
    &app_notifs,      // 0
    &app_timers,      // 1
    &app_alarm,       // 2
    &app_workout,     // 3
    &app_media,       // 4
    &app_camera,      // 5
    &app_ir_remote,   // 6
    &app_flashlight,  // 7
    &app_snake,       // 8
    &app_settings,    // 9
};
#define REG_COUNT ((int)(sizeof(all_apps) / sizeof(all_apps[0])))

typedef enum { VIEW_FACE = 0, VIEW_GRID, VIEW_APP } view_t;

static const watch_app_t *apps[REG_COUNT];   // Current (user) order
static int  num_apps = 0;
static int  current_idx = 0;                 // Selected / running app (index into apps[])
static view_t view = VIEW_FACE;
static bool app_from_face = false;           // Leaving the app returns to the face
static bool sleep_overlay_active = false;
static int  sleep_tap_count = 0;
static int64_t sleep_first_tap_us = 0;
#define SLEEP_CONFIRM_WINDOW_US  2000000 // 2 seconds between 1st and 2nd tap

// ---- App order (used by Settings > App order) ----
static int reg_count(void) { return REG_COUNT; }
static const watch_app_t *reg_app(int id) { return (id >= 0 && id < REG_COUNT) ? all_apps[id] : NULL; }

static int reg_id_of(const watch_app_t *a)
{
    for (int i = 0; i < REG_COUNT; i++) if (all_apps[i] == a) return i;
    return -1;
}

// Build apps[] from the saved order; anything missing (e.g. a newly added
// app after a firmware update) is appended so nothing ever disappears.
static void app_order_apply(void)
{
    watch_settings_t *cfg = settings_get();
    bool used[REG_COUNT] = { false };
    num_apps = 0;
    for (int i = 0; i < cfg->app_order_n && i < (int)sizeof(cfg->app_order); i++) {
        int id = cfg->app_order[i];
        if (id < REG_COUNT && !used[id]) {
            used[id] = true;
            apps[num_apps++] = all_apps[id];
        }
    }
    for (int id = 0; id < REG_COUNT; id++) {
        if (!used[id]) apps[num_apps++] = all_apps[id];
    }
}

static int app_order_id(int pos) { return (pos >= 0 && pos < num_apps) ? reg_id_of(apps[pos]) : -1; }

static void app_order_save(const int *ids, int n)
{
    watch_settings_t *cfg = settings_get();
    if (n > (int)sizeof(cfg->app_order)) n = sizeof(cfg->app_order);
    for (int i = 0; i < n; i++) cfg->app_order[i] = (uint8_t)ids[i];
    cfg->app_order_n = (uint8_t)n;
    settings_save();
    app_order_apply();
}

static int app_index_of(const watch_app_t *a)
{
    for (int i = 0; i < num_apps; i++) if (apps[i] == a) return i;
    return 0;
}

// ---- Watch face ----
#define FACE_DATE_Y   8
#define FACE_TIME_Y   34
#define FACE_COMP_CY  190
#define FACE_COMP_R   30

static int  face_last_min = -1;
static char face_comp_cache[3][24];

static void face_comp_values(char v[3][24], uint16_t col[3])
{
    // 1: notifications waiting
    int n = ntf_badge();
    snprintf(v[0], 24, "%d", n);
    col[0] = n ? COLOR_WHITE : UI_GRAY;

    // 2: next alarm
    watch_settings_t *cfg = settings_get();
    if (alm_snooze_until) {
        snprintf(v[1], 24, "Snz");
        col[1] = UI_PINK;
    } else if (cfg->alarm_on) {
        struct tm t = { .tm_hour = cfg->alarm_hour, .tm_min = cfg->alarm_min };
        format_clock_short(&t, v[1], 24);
        col[1] = COLOR_WHITE;
    } else {
        snprintf(v[1], 24, "Off");
        col[1] = UI_GRAY;
    }

    // 3: running countdown, else running stopwatch
    int ts = timers_status_seconds();
    if (ts >= 0) {
        snprintf(v[2], 24, "%d:%02d", ts / 60 > 99 ? 99 : ts / 60, ts % 60);
        col[2] = UI_ORANGE;
    } else if (sw_running) {
        uint32_t s = (uint32_t)(sw_elapsed_us() / 1000000ULL);
        snprintf(v[2], 24, "%lu:%02lu", (unsigned long)(s / 60 % 100), (unsigned long)(s % 60));
        col[2] = UI_GREEN;
    } else {
        snprintf(v[2], 24, "--");
        col[2] = UI_GRAY;
    }
}

static void face_draw_comp(int i, const char *val, uint16_t col)
{
    static const ui_image_t *glyphs[3] = { &glyph_bell, &glyph_alarm, &glyph_timer };
    int cx = LCD_WIDTH / 2 + (i - 1) * 68;
    display_fill_circle_aa(cx, FACE_COMP_CY, FACE_COMP_R + 1, COLOR_BLACK, COLOR_BLACK);
    display_fill_circle_aa(cx, FACE_COMP_CY, FACE_COMP_R, UI_CARD, COLOR_BLACK);
    display_draw_image(cx - glyphs[i]->w / 2, FACE_COMP_CY - 23, glyphs[i]);
    int tw = display_text_width(&font_s14, val);
    display_text_over(cx - tw / 2, FACE_COMP_CY + 1, val, &font_s14, col);
}

static void face_draw(bool full)
{
    time_t now;
    struct tm t;
    time(&now);
    localtime_r(&now, &t);

    if (full) {
        ui_clear_screen();
        ui_hide_status(); // The face shows the time itself
        face_last_min = -1;
        memset(face_comp_cache, 0, sizeof(face_comp_cache));
    }

    if (t.tm_min != face_last_min) {
        face_last_min = t.tm_min;
        static const char *wd[] = { "SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT" };
        static const char *mo[] = { "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC" };
        char buf[24];
        snprintf(buf, sizeof(buf), "%s %s %d", wd[t.tm_wday], mo[t.tm_mon], t.tm_mday);
        display_text_box(0, FACE_DATE_Y, LCD_WIDTH, buf, &font_m18, UI_ORANGE, COLOR_BLACK, ALIGN_CENTER);
        format_clock_short(&t, buf, sizeof(buf));
        display_text_box(0, FACE_TIME_Y, LCD_WIDTH, buf, &font_time84, COLOR_WHITE, COLOR_BLACK, ALIGN_CENTER);
    }

    char v[3][24];
    uint16_t col[3];
    face_comp_values(v, col);
    for (int i = 0; i < 3; i++) {
        if (strcmp(v[i], face_comp_cache[i]) != 0) {
            strcpy(face_comp_cache[i], v[i]);
            face_draw_comp(i, v[i], col[i]);
        }
    }
}

// ---- App grid ----
#define GRID_COLS     3
#define GRID_ROWS     3
#define GRID_PER_PAGE (GRID_COLS * GRID_ROWS)
#define GRID_CX0      48
#define GRID_DX       72
#define GRID_CY0      70
#define GRID_DY       62
#define GRID_DOTS_Y   232

static int grid_shown_page = -1;

static void grid_cell_center(int idx, int *cx, int *cy)
{
    int slot = idx % GRID_PER_PAGE;
    *cx = GRID_CX0 + (slot % GRID_COLS) * GRID_DX;
    *cy = GRID_CY0 + (slot / GRID_COLS) * GRID_DY;
}

static void grid_draw_cell(int idx)
{
    int cx, cy;
    grid_cell_center(idx, &cx, &cy);
    // Each cell owns exactly a GRID_DX x GRID_DY tile, so clearing it never
    // touches neighbors and always removes the old selection ring.
    display_fill_rect(cx - GRID_DX / 2, cy - GRID_DY / 2, GRID_DX, GRID_DY, COLOR_BLACK);
    const ui_image_t *ic = apps[idx]->icon;
    display_draw_image(cx - ic->w / 2, cy - ic->h / 2, ic);
    if (idx == current_idx) {
        display_draw_ring(cx, cy, 30, 3, 360, COLOR_WHITE, COLOR_WHITE, COLOR_BLACK);
    }
    if (apps[idx]->badge) {
        int n = apps[idx]->badge();
        if (n > 0) {
            char b[12];
            snprintf(b, sizeof(b), "%d", n > 9 ? 9 : n);
            display_fill_circle_aa(cx + 20, cy - 20, 10, COLOR_BLACK, COLOR_BLACK);
            display_fill_circle_aa(cx + 20, cy - 20, 9, UI_RED, COLOR_BLACK);
            int tw = display_text_width(&font_s14, b);
            display_text_over(cx + 20 - tw / 2, cy - 20 - font_s14.line_h / 2, b, &font_s14, COLOR_WHITE);
        }
    }
}

static void grid_draw_header(void)
{
    display_fill_rect(0, 0, UI_TIME_BOX_X, 30, COLOR_BLACK);
    ui_header(apps[current_idx]->name, apps[current_idx]->color);
}

static void grid_draw(bool full)
{
    int page = current_idx / GRID_PER_PAGE;
    int pages = (num_apps + GRID_PER_PAGE - 1) / GRID_PER_PAGE;
    if (full || page != grid_shown_page) {
        ui_clear_screen();
        grid_shown_page = page;
        int first = page * GRID_PER_PAGE;
        for (int i = first; i < first + GRID_PER_PAGE && i < num_apps; i++) grid_draw_cell(i);
        for (int p = 0; p < pages && pages > 1; p++) {
            int dx = LCD_WIDTH / 2 + (2 * p - (pages - 1)) * 7;
            display_fill_circle_aa(dx, GRID_DOTS_Y, 3, p == page ? COLOR_WHITE : UI_GRAY2, COLOR_BLACK);
        }
    }
    grid_draw_header();
    ESP_LOGI(TAG, "[APPS] page %d/%d  [%s]", page + 1, pages, apps[current_idx]->name);
}

static void grid_move(int delta)
{
    int old = current_idx;
    current_idx = (current_idx + delta + num_apps) % num_apps;
    if (current_idx / GRID_PER_PAGE == old / GRID_PER_PAGE) {
        grid_draw_cell(old);          // Same page: just move the ring
        grid_draw_cell(current_idx);
        grid_draw_header();
    } else {
        grid_draw(true);              // Flipped to another page
    }
}

// ---- Power-off overlay ----
static void draw_sleep_overlay(void)
{
    ESP_LOGW(TAG, "[POWER] Sleep?  Press SELECT twice to confirm | UP/DOWN to cancel");
    ui_clear_screen();
    ui_header(NULL, COLOR_WHITE);
    ui_pill(20, 70, LCD_WIDTH - 40, 56, "Power Off", UI_RED, COLOR_WHITE);
    display_text_box(0, 146, LCD_WIDTH, "Press SELECT twice", &font_m18, COLOR_WHITE, COLOR_BLACK, ALIGN_CENTER);
    display_text_box(0, 176, LCD_WIDTH, "UP / DOWN to cancel", &font_s14, UI_GRAY, COLOR_BLACK, ALIGN_CENTER);
}

// ---- Navigation helpers ----
static void show_face(void)
{
    view = VIEW_FACE;
    face_draw(true);
}

static void show_grid(void)
{
    view = VIEW_GRID;
    grid_draw(true);
}

static void open_app(int idx, bool from_face)
{
    current_idx = idx;
    view = VIEW_APP;
    app_from_face = from_face;
    ESP_LOGI(TAG, ">>> Opening [%s]", apps[current_idx]->name);
    if (apps[current_idx]->on_enter) apps[current_idx]->on_enter();
}

// Called right before deep sleep (screen timeout skips the app's on_exit)
void app_mgr_before_sleep(void)
{
    if (view == VIEW_APP && apps[current_idx] == &app_notifs) ntf_mark_seen();
}

static void close_app(void)
{
    if (apps[current_idx]->on_exit) apps[current_idx]->on_exit();
    if (app_from_face) show_face(); else show_grid();
}

static void redraw_current_screen(void)
{
    if (view == VIEW_APP && apps[current_idx]->on_draw) apps[current_idx]->on_draw();
    else if (view == VIEW_GRID) grid_draw(true);
    else face_draw(true);
}

// Jump straight into an app (used when the countdown or the alarm goes off)
static void open_app_for_alert(const watch_app_t *app)
{
    sleep_overlay_active = false;
    sleep_tap_count = 0;
    int idx = app_index_of(app);
    if (view == VIEW_APP && current_idx != idx && apps[current_idx]->on_exit) {
        apps[current_idx]->on_exit();
    }
    open_app(idx, true);
    ui_commit();
}

static void check_alerts(void)
{
    if (timers_check_due()) {
        open_app_for_alert(&app_timers);
    } else if (alarm_check_due()) {
        open_app_for_alert(&app_alarm);
    }
}

void app_mgr_init(sleep_request_cb_t sleep_cb)
{
    rtc_ensure_valid_time();
    ir_nvs_load_all();
    app_order_apply();
    display_set_brightness(settings_brightness_pct());
    on_sleep_request = sleep_cb;
    current_idx = 0;
    view = VIEW_FACE;
    sleep_overlay_active = false;
    sleep_tap_count = 0;

    // Woken up by the countdown / alarm (or it went off while we were booting)?
    if (tm_state == TM_RINGING || alm_ringing) {
        // Was already ringing before a reset: pick it back up
        if (tm_state == TM_RINGING) { ring_start_us = mono_us(); alert_start(ALERT_TIMER); open_app_for_alert(&app_timers); }
        else { alm_ring_start_us = mono_us(); alert_start(ALERT_ALARM); open_app_for_alert(&app_alarm); }
        return;
    }
    check_alerts();
    if (view == VIEW_APP) {
        return;
    }

    show_face();
    ui_commit();
}

static bool is_nav_event(btn_event_t evt)
{
    return (evt.id == BTN_UP || evt.id == BTN_DOWN) &&
           (evt.type == BTN_EVENT_SHORT || evt.type == BTN_EVENT_LONG || evt.type == BTN_EVENT_REPEAT);
}

void app_mgr_handle_button(btn_event_t evt)
{
    // "Flip UP/DN" setting: swap the two buttons everywhere
    if (settings_get()->flip_updn && evt.id != BTN_SELECT) {
        evt.id = (evt.id == BTN_UP) ? BTN_DOWN : BTN_UP;
    }

    // --- 0. RINGING: buttons only stop/snooze the alert ---
    if (tm_state == TM_RINGING) {
        if (!(view == VIEW_APP && apps[current_idx] == &app_timers)) open_app_for_alert(&app_timers);
        if (evt.type != BTN_EVENT_REPEAT) tmr_dismiss_ring();
        ui_commit();
        return;
    }
    if (alm_ringing) {
        if (!(view == VIEW_APP && apps[current_idx] == &app_alarm)) open_app_for_alert(&app_alarm);
        if (evt.type != BTN_EVENT_REPEAT) alm_button(evt);
        ui_commit();
        return;
    }

    // --- 1. POWER-OFF CONFIRMATION ---
    if (sleep_overlay_active) {
        if (evt.type == BTN_EVENT_REPEAT) return;
        if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_SHORT) {
            int64_t now_us = esp_timer_get_time();
            if (sleep_tap_count == 1 && (now_us - sleep_first_tap_us) <= SLEEP_CONFIRM_WINDOW_US) {
                ESP_LOGW(TAG, "[SLEEP?] Confirmed!");
                sleep_overlay_active = false;
                if (on_sleep_request) {
                    on_sleep_request("User Confirmed Sleep");
                }
            } else {
                sleep_tap_count = 1;
                sleep_first_tap_us = now_us;
                ESP_LOGW(TAG, "[SLEEP?] Tap SELECT once more within 2s to shut down...");
                display_text_box(0, 146, LCD_WIDTH, "Press SELECT again", &font_m18, UI_RED, COLOR_BLACK, ALIGN_CENTER);
            }
        } else {
            ESP_LOGI(TAG, "[SLEEP?] Cancelled.");
            sleep_overlay_active = false;
            sleep_tap_count = 0;
            redraw_current_screen();
        }
        ui_commit();
        return;
    }

    // --- 2. WATCH FACE ---
    if (view == VIEW_FACE) {
        if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_SHORT) {
            show_grid();
        } else if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_LONG) {
            sleep_overlay_active = true;
            sleep_tap_count = 0;
            draw_sleep_overlay();
        } else if (evt.type == BTN_EVENT_SHORT) { // UP or DOWN: notifications
            open_app(app_index_of(&app_notifs), true);
        }
        ui_commit();
        return;
    }

    // --- 3. APP GRID ---
    if (view == VIEW_GRID) {
        if (is_nav_event(evt)) {
            grid_move(evt.id == BTN_UP ? -1 : 1);
        } else if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_SHORT) {
            open_app(current_idx, false);
        } else if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_LONG) {
            show_face();
        }
        ui_commit();
        return;
    }

    // --- 4. ACTIVE APP ---
    if (evt.id == BTN_SELECT && evt.type == BTN_EVENT_LONG) {
        close_app(); // Hold SELECT = back
        ui_commit();
        return;
    }
    if (apps[current_idx]->on_button) {
        apps[current_idx]->on_button(evt);
    }
    ui_commit();
}

// Double-tap acts like a button press, chosen in Settings > Double tap
void app_mgr_handle_double_tap(void)
{
    if (app_mgr_keep_awake() || sleep_overlay_active) {
        return; // Never silence an alarm or confirm power-off by bumping the wrist
    }
    uint8_t action = settings_get()->dtap_action;
    if (action == DTAP_OFF) return;
    if (view == VIEW_APP && apps[current_idx]->block_double_tap) return; // e.g. Media: no accidental skips

    if (action == DTAP_SELECT) {
        app_mgr_handle_button((btn_event_t){ .id = BTN_SELECT, .type = BTN_EVENT_SHORT });
    } else if (action == DTAP_BACK && view == VIEW_APP) {
        app_mgr_handle_button((btn_event_t){ .id = BTN_SELECT, .type = BTN_EVENT_LONG });
    }
}

void app_mgr_tick(uint32_t dt_ms, const imu_euler_t *euler, const imu_calib_t *calib)
{
    static uint32_t face_ms = 0;
    alert_tick(); // Animate LED (later: buzzer / haptics) while ringing

    // Countdown / alarm went off while the user was somewhere else -> take them to it
    check_alerts();

    if (!sleep_overlay_active) {
        if (view == VIEW_APP && apps[current_idx]->on_tick) {
            apps[current_idx]->on_tick(dt_ms, euler, calib);
        } else if (view == VIEW_FACE) {
            face_ms += dt_ms;
            if (face_ms >= 250) { // Time + complications (only changed parts redraw)
                face_ms = 0;
                face_draw(false);
            }
        }
    }

    ui_commit(); // Cheap: only redraws when the minute / timer second changes
}
