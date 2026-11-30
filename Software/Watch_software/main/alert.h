#pragma once

#include <stdbool.h>

// "Get the user's attention" output, shared by the Timer and the Alarm.
// Today it only drives the status LED. When the PCB gets a buzzer and a
// haptic motor, add them in alert.c (alert_tick) - nothing else changes.
typedef enum {
    ALERT_NONE = 0,
    ALERT_TIMER,    // Fast urgent flashing
    ALERT_ALARM,    // "beep-beep ... beep-beep" double pulses
    ALERT_TICK,     // One short pulse, then stops (countdown "3-2-1")
    ALERT_PHASE,    // Long double pulse, then stops (workout phase change)
} alert_pattern_t;

void alert_start(alert_pattern_t pattern);
void alert_stop(void);          // Silences outputs, LED back to its normal "awake" state
bool alert_active(void);
void alert_tick(void);          // Call often (every UI tick) to animate the pattern
