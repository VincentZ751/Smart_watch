#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "nvs_flash.h"
#include "driver/rtc_io.h"
#include "board_pins.h"
#include "buttons.h"
#include "power_mgr.h"
#include "imu_bno055.h"
#include "ir_transceiver.h"
#include "display_st7789.h"
#include "watch_apps.h"
#include "settings.h"
#include "ble_time_sync.h"

static const char *TAG = "WATCH_MAIN";

RTC_DATA_ATTR static int boot_count = 0;

// Screen timeout now comes from Settings (15 s .. 5 min)
#define TILT_WAKE_TIMEOUT_MS    15000   // Shorter "glance" timeout after a wrist-raise wake (until any button/tap)

// Wrist-raise confirmation (runs before the screen turns on)
#define TILT_CONFIRM_WINDOW_MS  1500    // How long to watch for the raise after motion wakes us
#define TILT_SAMPLE_MS          50
#define TILT_FACE_UP_MIN_Z      8.0f    // m/s^2 on Z  (~35 deg cone, same as the double-tap viewing angle)
#define TILT_FACE_UP_HOLD_MS    150     // Must stay face-up this long
#define TILT_REQUIRE_RAISE      1       // 1 = must see face-NOT-up first, then face-up (ignores desk bumps / typing)
#define TILT_EARLY_DECIDE_MS    300     // Give up after this long if it clearly isn't a raise
#define TILT_MIN_RISE_MS2       2.0f    // ...i.e. Z hasn't climbed at least this much toward face-up

// Back-off: each rejected motion wake in a row doubles how long motion is ignored.
// Running/walking -> cooldown climbs to 30 s. A real raise or a button press resets it.
#define TILT_COOLDOWN_MIN_MS    3000
#define TILT_COOLDOWN_MAX_MS    30000

RTC_DATA_ATTR static uint32_t tilt_cooldown_ms = TILT_COOLDOWN_MIN_MS; // Survives deep sleep
#define LOOP_PERIOD_MS          20      // 50 Hz loop
#define ANGLE_CHECK_MS          100     // 10 Hz orientation check

// Double-tap tuning
#define TAP_THRESHOLD_MS2       6.5f
#define TAP_QUIET_MS2           2.0f
#define TAP_MAX_DURATION_MS     80
#define TAP_MIN_GAP_MS          100
#define TAP_MAX_GAP_MS          450

typedef enum {
    TAP_IDLE,
    TAP_1_ACTIVE,
    TAP_WAIT_2
} tap_state_t;

static void blink_led(int ms)
{
    gpio_set_level(PIN_LED_BUZZER, 0);
    vTaskDelay(pdMS_TO_TICKS(ms));
    gpio_set_level(PIN_LED_BUZZER, 1);
}

static void go_to_sleep(const char *reason)
{
    ESP_LOGI(TAG, "=========================================");
    ESP_LOGI(TAG, "ENTERING SLEEP (%s)", reason);
    ESP_LOGI(TAG, "=========================================");

    app_mgr_before_sleep(); // e.g. remember which notifications were seen
    ble_prepare_sleep(); // Drop the phone link cleanly
    display_sleep();

    gpio_set_level(PIN_LED_BUZZER, 0);
    vTaskDelay(pdMS_TO_TICKS(300));
    gpio_set_level(PIN_LED_BUZZER, 1);
    vTaskDelay(pdMS_TO_TICKS(300));
    gpio_set_level(PIN_LED_BUZZER, 0);
    gpio_hold_en(PIN_LED_BUZZER); // Keep the LED pin latched LOW through deep sleep

    // Let go of SELECT *before* arming the IMU, so the hand movement of
    // releasing the button doesn't instantly re-trigger a motion wake.
    power_mgr_wait_for_release(PIN_BTN_SELECT);

    gpio_num_t imu_wake_pin = GPIO_NUM_NC;
#if TILT_WAKE_ENABLED
    if (!settings_get()->raise_wake) {
        imu_sleep(); // Turned off in Settings
    } else if (imu_enable_wake_on_motion() == ESP_OK) {
        imu_wake_pin = PIN_IMU_INT;
    } else {
        ESP_LOGW(TAG, "Wake-on-motion failed -> button-only wake");
        imu_sleep();
    }
#else
    imu_sleep();
#endif

    // A running countdown must still go off while we sleep
    uint32_t alarm_ms = app_mgr_ms_until_alarm();
    if (alarm_ms) {
        ESP_LOGI(TAG, "Countdown running: timer wake in %lu ms", (unsigned long)alarm_ms);
    }

    ESP_LOGI(TAG, "ESP32-C6 -> DEEP SLEEP. Press SELECT (GPIO1)%s to wake.",
             imu_wake_pin != GPIO_NUM_NC ? " or raise wrist" : "");
    vTaskDelay(pdMS_TO_TICKS(100));
    power_mgr_enter_deep_sleep(PIN_BTN_SELECT, imu_wake_pin, alarm_ms);
}

#if TILT_WAKE_ENABLED
// Called right after the BNO055 motion interrupt woke us. The screen is still
// off. Watch the accelerometer briefly and decide if this was a real wrist
// raise (watch face turning up toward the user) or just random motion.
static bool tilt_wake_confirmed(void)
{
    if (imu_attach(PIN_I2C_SDA, PIN_I2C_SCL, PIN_I2C_PWR) != ESP_OK) {
        return true; // Can't talk to the IMU -> wake fully so the error is visible
    }

    bool seen_not_up = !TILT_REQUIRE_RAISE;
    bool have_first = false;
    bool face_up = false;
    float z_first = 0.0f;
    float z_max = -100.0f;
    int up_ms = 0;
    imu_vec3_t a = {0};

    for (int t = 0; t < TILT_CONFIRM_WINDOW_MS; t += TILT_SAMPLE_MS) {
        if (imu_read_accel(&a) == ESP_OK) {
            if (!have_first) {
                z_first = a.z;
                have_first = true;
            }
            if (a.z > z_max) {
                z_max = a.z;
            }

            face_up = (a.z >= TILT_FACE_UP_MIN_Z);
            if (!face_up) {
                seen_not_up = true;
                up_ms = 0;
            } else if (seen_not_up) {
                up_ms += TILT_SAMPLE_MS;
                if (up_ms >= TILT_FACE_UP_HOLD_MS) {
                    return true;
                }
            }
        }

        // Early exit: after a short look, bail out if this clearly isn't a raise
        if (have_first && t >= TILT_EARLY_DECIDE_MS) {
            if (!seen_not_up) {
                ESP_LOGI(TAG, "Reject @%d ms: already face-up (bump/typing), z=%.1f", t, a.z);
                return false;
            }
            if (!face_up && (z_max - z_first) < TILT_MIN_RISE_MS2) {
                ESP_LOGI(TAG, "Reject @%d ms: not turning face-up (z %.1f -> max %.1f)", t, z_first, z_max);
                return false;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(TILT_SAMPLE_MS));
    }
    ESP_LOGI(TAG, "Reject @%d ms: never held face-up. Last accel: x=%.1f y=%.1f z=%.1f m/s^2",
             TILT_CONFIRM_WINDOW_MS, a.x, a.y, a.z);
    return false;
}

// Handles wakes that should NOT turn the watch on. Returns only if we should
// continue a normal boot. The display backlight and LED pins are still
// latched LOW from the previous sleep, so these quick wakes stay invisible.
static void handle_quiet_wakes(uint64_t ext1_pins, uint32_t causes)
{
    bool by_button = ext1_pins & (1ULL << PIN_BTN_SELECT);
    bool by_imu    = ext1_pins & (1ULL << PIN_IMU_INT);
    bool by_timer  = causes & BIT(ESP_SLEEP_WAKEUP_TIMER);

    if (by_button) {
        tilt_cooldown_ms = TILT_COOLDOWN_MIN_MS; // User is active -> reset back-off
        return; // Button always wins
    }

    if (by_timer && app_mgr_alarm_due_now()) {
        ESP_LOGI(TAG, "Boot #%d: countdown finished -> waking up to ring", boot_count);
        return;
    }

    if (by_timer && !by_imu) {
        // Cooldown after a rejected motion wake is over: re-arm motion wake.
        ESP_LOGI(TAG, "Boot #%d: motion cooldown over -> re-arming wrist-raise wake", boot_count);
        if (imu_attach(PIN_I2C_SDA, PIN_I2C_SCL, PIN_I2C_PWR) == ESP_OK) {
            imu_clear_interrupt();
            power_mgr_enter_deep_sleep(PIN_BTN_SELECT, PIN_IMU_INT, app_mgr_ms_until_alarm());
        }
        return; // IMU unreachable -> boot normally
    }

    if (by_imu) {
        if (tilt_wake_confirmed()) {
            ESP_LOGI(TAG, "Boot #%d: wrist raise confirmed -> waking up", boot_count);
            tilt_cooldown_ms = TILT_COOLDOWN_MIN_MS;
            return;
        }
        uint32_t cooldown = tilt_cooldown_ms;
        uint32_t alarm_ms = app_mgr_ms_until_alarm();
        uint32_t sleep_ms = (alarm_ms && alarm_ms < cooldown) ? alarm_ms : cooldown; // Never sleep past the countdown
        ESP_LOGI(TAG, "Boot #%d: motion was not a wrist raise -> back to sleep (%lu ms cooldown)",
                 boot_count, (unsigned long)cooldown);
        // Next false wake in a row waits twice as long (capped)
        tilt_cooldown_ms = (cooldown * 2 > TILT_COOLDOWN_MAX_MS) ? TILT_COOLDOWN_MAX_MS : cooldown * 2;
        imu_clear_interrupt();
        // Button-only + timer: motion can't wake us again until the cooldown ends
        power_mgr_enter_deep_sleep(PIN_BTN_SELECT, GPIO_NUM_NC, sleep_ms);
    }
}
#endif

void app_main(void)
{
    boot_count++;

    uint32_t causes = esp_sleep_get_wakeup_causes();
    uint64_t ext1_pins = power_mgr_get_ext1_wake_pins();
    rtc_gpio_deinit(PIN_IMU_INT); // Hand the IMU INT pin back to normal GPIO after sleep
    gpio_hold_dis(PIN_IMU_INT);    // ...and drop the sleep-time pull-down hold

#if TILT_WAKE_ENABLED
    handle_quiet_wakes(ext1_pins, causes); // May go straight back to sleep
#endif
    bool woke_by_tilt = !(ext1_pins & (1ULL << PIN_BTN_SELECT)) && (ext1_pins & (1ULL << PIN_IMU_INT));

    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << PIN_LED_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&led_cfg);
    gpio_set_level(PIN_LED_BUZZER, 1);
    gpio_hold_dis(PIN_LED_BUZZER); // Release the deep-sleep hold (set level first so it doesn't glitch)

    const char *wake_str = "Power-On / Reset";
    if (woke_by_tilt) {
        wake_str = "Wrist Raise (IMU)";
    } else if (causes & BIT(ESP_SLEEP_WAKEUP_EXT1)) {
        wake_str = "SELECT Button (from Deep Sleep)";
    } else if (causes & BIT(ESP_SLEEP_WAKEUP_TIMER)) {
        wake_str = "Timer";
    }
    ESP_LOGI(TAG, "WATCH AWAKE! Boot #%d | Wakeup: %s", boot_count, wake_str);

    if (!woke_by_tilt) { // Skip the hello-blinks on wrist raise so the screen comes up faster
        for (int i = 0; i < 3; i++) {
            blink_led(60);
            vTaskDelay(pdMS_TO_TICKS(60));
        }
    }

    buttons_init(PIN_BTN_SELECT, PIN_BTN_UP, PIN_BTN_DOWN);

    // Initialize NVS flash (required before any nvs_open calls, e.g. IR slot persistence)
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES || nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition full/outdated, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);
    settings_load();
    buttons_set_long_press_ms(settings_hold_ms());

    // Display first, so later init failures can be shown on screen
    display_pins_t lcd_pins = {
        .sck  = PIN_LCD_SCK,
        .mosi = PIN_LCD_MOSI,
        .cs   = PIN_LCD_CS,
        .dc   = PIN_LCD_DC,
        .rst  = PIN_LCD_RST,
        .bl   = PIN_LCD_BL,
    };
    display_init(&lcd_pins);
    display_fill_color(COLOR_BLACK);
    display_flush(); // Push black before the backlight comes on (no garbage flash)
    display_set_brightness(settings_brightness_pct());
    display_set_backlight(true);

    if (imu_init(PIN_I2C_SDA, PIN_I2C_SCL, PIN_I2C_PWR) != ESP_OK) {
        // Don't blink forever (that would drain a battery). Show the error,
        // then deep sleep with button-only wake so the user can retry.
        ESP_LOGE(TAG, "IMU init FAILED! Showing error, sleeping in 5 s (press SELECT to retry).");
        display_fill_color(COLOR_BLACK);
        display_draw_text_centered(76, "IMU ERROR", COLOR_RED, COLOR_BLACK, 3);
        display_draw_text_centered(116, "BNO055 not responding", COLOR_WHITE, COLOR_BLACK, 1);
        display_draw_text_centered(136, "Check SDA/SCL/3V wiring", COLOR_GRAY, COLOR_BLACK, 1);
        display_draw_text_centered(176, "Sleeping... SELECT = retry", COLOR_YELLOW, COLOR_BLACK, 1);
        display_flush();
        for (int i = 0; i < 8; i++) {
            blink_led(150);
            vTaskDelay(pdMS_TO_TICKS(475));
        }
        display_sleep();
        gpio_set_level(PIN_LED_BUZZER, 0);
        gpio_hold_en(PIN_LED_BUZZER);
        power_mgr_enter_deep_sleep(PIN_BTN_SELECT, GPIO_NUM_NC, 0);
    }

    ESP_ERROR_CHECK(ir_init(PIN_IR_TX, PIN_IR_RX));
    ESP_ERROR_CHECK(ble_time_sync_init());

    app_mgr_init(go_to_sleep);
    ble_notif_enable(settings_get()->notifications); // Connect to the phone and read notifications while awake

    btn_event_t evt;
    imu_euler_t euler = {0};
    imu_vec3_t accel = {0};
    imu_calib_t calib = {0};

    bool glance_mode = woke_by_tilt; // Short timeout until the user actually interacts
    TickType_t last_activity    = xTaskGetTickCount();
    TickType_t last_tick        = xTaskGetTickCount();
    TickType_t last_angle_check = xTaskGetTickCount();
    TickType_t tap_start_tick   = 0;

    tap_state_t tap_state = TAP_IDLE;
    bool in_viewing_angle = false;

    while (1) {
        if (buttons_get_event(&evt, pdMS_TO_TICKS(LOOP_PERIOD_MS))) {
            if (evt.type != BTN_EVENT_REPEAT) blink_led(50); // No LED flicker storm while scrolling
            app_mgr_handle_button(evt);
            last_activity = xTaskGetTickCount();
            glance_mode = false; // User is interacting -> normal timeout
            continue;
        }

        TickType_t now = xTaskGetTickCount();
        uint32_t dt_ms = (now - last_tick) * portTICK_PERIOD_MS;
        last_tick = now;

        // --- 1. Orientation & Calibration Read (10 Hz) ---
        if (((now - last_angle_check) * portTICK_PERIOD_MS) >= ANGLE_CHECK_MS) {
            last_angle_check = now;
            if (imu_read_euler(&euler) == ESP_OK) {
                in_viewing_angle = (fabsf(euler.roll) < 35.0f && fabsf(euler.pitch) < 35.0f);
            }
            imu_read_calib(&calib);
        }

        // --- 2. Double-Tap Detection (50 Hz, only when facing up) ---
        if (!in_viewing_angle) {
            tap_state = TAP_IDLE;
        } else if (imu_read_linear_accel(&accel) == ESP_OK) {
            float mag = sqrtf(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);
            uint32_t tap_dt = (now - tap_start_tick) * portTICK_PERIOD_MS;

            switch (tap_state) {
                case TAP_IDLE:
                    if (mag >= TAP_THRESHOLD_MS2) {
                        tap_state = TAP_1_ACTIVE;
                        tap_start_tick = now;
                    }
                    break;

                case TAP_1_ACTIVE:
                    if (mag < TAP_QUIET_MS2) {
                        tap_state = TAP_WAIT_2;
                    } else if (tap_dt > TAP_MAX_DURATION_MS) {
                        tap_state = TAP_IDLE;
                    }
                    break;

                case TAP_WAIT_2:
                    if (tap_dt > TAP_MAX_GAP_MS) {
                        tap_state = TAP_IDLE;
                    } else if (tap_dt >= TAP_MIN_GAP_MS && mag >= TAP_THRESHOLD_MS2) {
                        tap_state = TAP_IDLE;
                        last_activity = now;
                        glance_mode = false;
                        blink_led(60);
                        app_mgr_handle_double_tap();
                        vTaskDelay(pdMS_TO_TICKS(150));
                    }
                    break;
            }
        }

        // --- 3. Tick Active App ---
        app_mgr_tick(dt_ms, &euler, &calib);

        // --- 4. Inactivity Timeout (from Settings, or 15 s after a wrist-raise wake) ---
        if (app_mgr_keep_awake()) {
            last_activity = now; // e.g. timer alarm ringing
        }
        uint32_t idle_timeout_ms = settings_timeout_ms();
        if (glance_mode && TILT_WAKE_TIMEOUT_MS < idle_timeout_ms) {
            idle_timeout_ms = TILT_WAKE_TIMEOUT_MS;
        }
        if (((now - last_activity) * portTICK_PERIOD_MS) >= idle_timeout_ms) {
            go_to_sleep(glance_mode ? "Wrist-raise glance timeout" : "Inactivity Timeout");
        }
    }
}