#include "alert.h"
#include "board_pins.h"
#include "esp_rtc_time.h"

static alert_pattern_t s_pattern = ALERT_NONE;
static uint64_t s_start_us = 0;

// Returns true while the output should be ON at time t (ms since start)
static bool pattern_on(alert_pattern_t p, uint32_t t)
{
    switch (p) {
        case ALERT_TIMER:            // 125 ms on / 125 ms off
            return (t / 125) % 2 == 0;
        case ALERT_ALARM: {          // on 100, off 100, on 100, off 700  (1 s cycle)
            uint32_t c = t % 1000;
            return (c < 100) || (c >= 200 && c < 300);
        }
        case ALERT_TICK:             // 120 ms pulse
            return t < 120;
        case ALERT_PHASE:            // 250 on, 100 off, 250 on
            return t < 250 || (t >= 350 && t < 600);
        default:
            return false;
    }
}

static bool pattern_one_shot(alert_pattern_t p, uint32_t t)
{
    return (p == ALERT_TICK && t >= 120) || (p == ALERT_PHASE && t >= 600);
}

// on = "alerting right now". The LED is normally lit while the watch is awake,
// so it blinks OFF during pulses to stay visible.
static void outputs_set(bool on)
{
    gpio_set_level(PIN_LED_BUZZER, on ? 0 : 1);
    // Future PCB:
    //   gpio_set_level(PIN_HAPTIC, on);            // vibration motor via MOSFET
    //   ledc duty on PIN_BUZZER (e.g. 2.7 kHz)     // piezo buzzer tone
}

void alert_start(alert_pattern_t pattern)
{
    s_pattern = pattern;
    s_start_us = esp_rtc_get_time_us();
    outputs_set(true);
}

void alert_stop(void)
{
    s_pattern = ALERT_NONE;
    outputs_set(false); // Buzzer/haptics off, LED back to its normal "awake" state
}

bool alert_active(void)
{
    return s_pattern != ALERT_NONE;
}

void alert_tick(void)
{
    if (s_pattern == ALERT_NONE) return;
    uint32_t t = (uint32_t)((esp_rtc_get_time_us() - s_start_us) / 1000ULL);
    if (pattern_one_shot(s_pattern, t)) {
        alert_stop();
        return;
    }
    outputs_set(pattern_on(s_pattern, t));
}
