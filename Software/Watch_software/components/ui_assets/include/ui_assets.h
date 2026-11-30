#pragma once
// Generated UI assets: Inter fonts (SIL OFL 1.1) and original round app icons.
// Regenerate with gen_assets.py.
#include "display_st7789.h"

extern const font_t font_s14;     // Small: hints, secondary text
extern const font_t font_m18;     // Header / list labels
extern const font_t font_l24;     // App names, card titles
extern const font_t font_xl40;    // Big values
extern const font_t font_num56;   // Huge digits only: " .:-0123456789" (tabular)
extern const font_t font_time84;  // Watch-face time: " :0123456789" (tabular)

// 52 px home-grid icons
extern const ui_image_t icon_notifs_grid, icon_timers_grid, icon_alarm_grid, icon_workout_grid,
                        icon_media_grid, icon_camera_grid, icon_ir_grid, icon_flashlight_grid,
                        icon_snake_grid, icon_settings_grid;
// 104 px (Media app's center button)
extern const ui_image_t icon_media_big;

// 22 px white glyphs on the card color, for watch-face complications
extern const ui_image_t glyph_bell, glyph_alarm, glyph_timer;
