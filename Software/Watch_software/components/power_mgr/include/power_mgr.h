#pragma once

#include "driver/gpio.h"
#include "esp_sleep.h"

uint32_t power_mgr_get_wakeup_causes(void);

// Bitmask of the EXT1 pins that caused the last wake (0 if not an EXT1 wake).
uint64_t power_mgr_get_ext1_wake_pins(void);

// Blocks until the (active-LOW) button is released, then waits out bounce.
void power_mgr_wait_for_release(gpio_num_t btn_pin);

// Arms wake sources and enters deep sleep (never returns).
//  btn_wake_pin : active-LOW button with external pull-up (wakes on LOW)
//  imu_wake_pin : active-HIGH IMU interrupt (wakes on HIGH), or GPIO_NUM_NC to skip
//  timer_wake_ms: also wake after this many ms (0 = no timer wake)
// Button/IMU pins must be LP GPIOs (GPIO0-7 on the ESP32-C6).
void power_mgr_enter_deep_sleep(gpio_num_t btn_wake_pin, gpio_num_t imu_wake_pin, uint32_t timer_wake_ms);
