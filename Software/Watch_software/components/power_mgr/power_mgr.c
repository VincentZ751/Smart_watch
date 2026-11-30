#include "power_mgr.h"
#include "driver/rtc_io.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "POWER_MGR";

uint32_t power_mgr_get_wakeup_causes(void)
{
    return esp_sleep_get_wakeup_causes();
}

uint64_t power_mgr_get_ext1_wake_pins(void)
{
    if (!(esp_sleep_get_wakeup_causes() & BIT(ESP_SLEEP_WAKEUP_EXT1))) {
        return 0;
    }
    return esp_sleep_get_ext1_wakeup_status();
}

void power_mgr_wait_for_release(gpio_num_t btn_pin)
{
    // Make sure the pin is readable even if buttons_init() hasn't run yet
    // (e.g. a quick motion-wake that goes straight back to sleep).
    gpio_set_direction(btn_pin, GPIO_MODE_INPUT);

    // Wait until the button is released (HIGH) so it doesn't wake us up immediately
    while (gpio_get_level(btn_pin) == 0) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    vTaskDelay(pdMS_TO_TICKS(50)); // Settle release bounce
}

void power_mgr_enter_deep_sleep(gpio_num_t btn_wake_pin, gpio_num_t imu_wake_pin, uint32_t timer_wake_ms)
{
    ESP_LOGI(TAG, "Preparing for Deep Sleep...");
    power_mgr_wait_for_release(btn_wake_pin);

    // Start from a clean slate, then add each pin with its own trigger level
    // (the ESP32-C6 supports a different EXT1 level per pin).
    esp_sleep_disable_ext1_wakeup_io(0);

    // Button: wake on LOW (external 3k pull-up keeps it HIGH while idle)
    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(1ULL << btn_wake_pin, ESP_EXT1_WAKEUP_ANY_LOW));

    if (imu_wake_pin != GPIO_NUM_NC) {
        // IMU INT: wake on HIGH. Weak pull-down keeps the pin LOW if the
        // BNO055 INT jumper isn't connected, so it can't float and false-wake.
        ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(1ULL << imu_wake_pin, ESP_EXT1_WAKEUP_ANY_HIGH));
        ESP_ERROR_CHECK(rtc_gpio_init(imu_wake_pin));
        ESP_ERROR_CHECK(rtc_gpio_set_direction(imu_wake_pin, RTC_GPIO_MODE_INPUT_ONLY));
        ESP_ERROR_CHECK(rtc_gpio_pullup_dis(imu_wake_pin));
        ESP_ERROR_CHECK(rtc_gpio_pulldown_en(imu_wake_pin));
        ESP_LOGI(TAG, "Wake sources: button GPIO%d (LOW) + IMU GPIO%d (HIGH)", btn_wake_pin, imu_wake_pin);
    } else {
        ESP_LOGI(TAG, "Wake source: button GPIO%d (LOW)", btn_wake_pin);
    }

    if (timer_wake_ms > 0) {
        ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup((uint64_t)timer_wake_ms * 1000ULL));
    }

    ESP_LOGI(TAG, "Entering Deep Sleep now.");
    vTaskDelay(pdMS_TO_TICKS(50)); // Let UART/USB log finish flushing

    esp_deep_sleep_start();
}
