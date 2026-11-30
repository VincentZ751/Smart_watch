#include "display_st7789.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "driver/ledc.h"

static const char *TAG = "DISPLAY";

#define LCD_SPI_HOST        SPI2_HOST
// 40 MHz: full-screen push ~25 ms. If you see garbled pixels on long breadboard
// jumpers, drop this to 20 or 26 MHz (short PCB traces handle 40+ easily).
#define LCD_PIXEL_CLOCK_HZ  (40 * 1000 * 1000)

static esp_lcd_panel_handle_t panel_handle = NULL;
static gpio_num_t bl_pin = GPIO_NUM_NC;
static bool bl_on = false;
static bool bl_pwm_ready = false;
static uint8_t bl_brightness_pct = 100;

// Backlight PWM (LEDC). 5 kHz is above visible flicker; 10-bit duty.
#define BL_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define BL_LEDC_TIMER    LEDC_TIMER_0
#define BL_LEDC_CHANNEL  LEDC_CHANNEL_0
#define BL_LEDC_RES      LEDC_TIMER_10_BIT
#define BL_LEDC_FREQ_HZ  5000
#define BL_DUTY_MAX      ((1 << 10) - 1)
// Full-screen framebuffer in internal (DMA-capable) RAM, pixels byte-swapped for
// the panel. All drawing goes here; display_flush() pushes the changed rows in
// one DMA burst, so the user never sees a screen being painted top-to-bottom.
static uint16_t *fb = NULL;
static int dirty_y0 = LCD_HEIGHT, dirty_y1 = 0;   // Changed rows [y0, y1)
static SemaphoreHandle_t trans_done_sem = NULL;

static bool IRAM_ATTR on_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                          esp_lcd_panel_io_event_data_t *edata,
                                          void *user_ctx)
{
    BaseType_t high_task_wakeup = pdFALSE;
    if (trans_done_sem) {
        xSemaphoreGiveFromISR(trans_done_sem, &high_task_wakeup);
    }
    return (high_task_wakeup == pdTRUE);
}

static inline uint16_t swap16(uint16_t c)
{
    return (uint16_t)((c >> 8) | (c << 8));
}

static inline void mark_dirty(int y0, int y1)
{
    if (y0 < dirty_y0) dirty_y0 = y0;
    if (y1 > dirty_y1) dirty_y1 = y1;
}

void display_flush(void)
{
    if (!panel_handle || !fb || dirty_y0 >= dirty_y1) return;
    int y0 = dirty_y0, y1 = dirty_y1;
    dirty_y0 = LCD_HEIGHT;
    dirty_y1 = 0;

    // Full-width rows are contiguous in the framebuffer -> one transfer.
    // Wait for it to finish so nothing draws into rows still being sent.
    xSemaphoreTake(trans_done_sem, portMAX_DELAY);
    if (esp_lcd_panel_draw_bitmap(panel_handle, 0, y0, LCD_WIDTH, y1, fb + y0 * LCD_WIDTH) != ESP_OK) {
        xSemaphoreGive(trans_done_sem);
        return;
    }
    xSemaphoreTake(trans_done_sem, portMAX_DELAY);
    xSemaphoreGive(trans_done_sem);
}

static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // '!'
    {0x00, 0x07, 0x00, 0x07, 0x00}, // '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // '$'
    {0x23, 0x13, 0x08, 0x64, 0x62}, // '%'
    {0x36, 0x49, 0x55, 0x22, 0x50}, // '&'
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '''
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // '('
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // ')'
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // '+'
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ','
    {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x20, 0x10, 0x08, 0x04, 0x02}, // '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ';'
    {0x08, 0x14, 0x22, 0x41, 0x00}, // '<'
    {0x14, 0x14, 0x14, 0x14, 0x14}, // '='
    {0x00, 0x41, 0x22, 0x14, 0x08}, // '>'
    {0x02, 0x01, 0x51, 0x09, 0x06}, // '?'
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // '@'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // '['
    {0x02, 0x04, 0x08, 0x10, 0x20}, // '\'
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // ']'
    {0x04, 0x02, 0x01, 0x02, 0x04}, // '^'
    {0x40, 0x40, 0x40, 0x40, 0x40}, // '_'
    {0x00, 0x01, 0x02, 0x04, 0x00}, // '`'
    {0x20, 0x54, 0x54, 0x54, 0x78}, // 'a'
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // 'b'
    {0x38, 0x44, 0x44, 0x44, 0x20}, // 'c'
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // 'd'
    {0x38, 0x54, 0x54, 0x54, 0x18}, // 'e'
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // 'f'
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, // 'g'
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // 'h'
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // 'i'
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // 'j'
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // 'k'
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // 'l'
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // 'm'
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // 'n'
    {0x38, 0x44, 0x44, 0x44, 0x38}, // 'o'
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // 'p'
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // 'q'
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // 'r'
    {0x48, 0x54, 0x54, 0x54, 0x20}, // 's'
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // 't'
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // 'u'
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // 'v'
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // 'w'
    {0x44, 0x28, 0x10, 0x28, 0x44}, // 'x'
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // 'y'
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // 'z'
    {0x00, 0x08, 0x36, 0x41, 0x00}, // '{'
    {0x00, 0x00, 0x7F, 0x00, 0x00}, // '|'
    {0x00, 0x41, 0x36, 0x08, 0x00}, // '}'
    {0x10, 0x08, 0x08, 0x10, 0x08}, // '~'
};

void display_init(const display_pins_t *pins)
{
    bl_pin = pins->bl;

    // 1. Configure backlight pin (start OFF so we don't flash random RAM noise)
    if (bl_pin != GPIO_NUM_NC) {
        gpio_config_t bl_cfg = {
            .pin_bit_mask = (1ULL << bl_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&bl_cfg);
        gpio_set_level(bl_pin, 0);
        gpio_hold_dis(bl_pin); // Release the deep-sleep hold set in display_sleep()

        // Hand the pin to LEDC for dimmable brightness (starts at 0 % = off)
        ledc_timer_config_t tcfg = {
            .speed_mode      = BL_LEDC_MODE,
            .duty_resolution = BL_LEDC_RES,
            .timer_num       = BL_LEDC_TIMER,
            .freq_hz         = BL_LEDC_FREQ_HZ,
            .clk_cfg         = LEDC_AUTO_CLK,
        };
        ledc_channel_config_t ccfg = {
            .gpio_num   = bl_pin,
            .speed_mode = BL_LEDC_MODE,
            .channel    = BL_LEDC_CHANNEL,
            .timer_sel  = BL_LEDC_TIMER,
            .duty       = 0,
            .hpoint     = 0,
        };
        if (ledc_timer_config(&tcfg) == ESP_OK && ledc_channel_config(&ccfg) == ESP_OK) {
            bl_pwm_ready = true;
        } else {
            ESP_LOGW(TAG, "Backlight PWM unavailable, using plain on/off");
        }
    }

    // 2. Initialize SPI bus
    spi_bus_config_t buscfg = {
        .sclk_io_num = pins->sck,
        .mosi_io_num = pins->mosi,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_WIDTH * LCD_HEIGHT * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    // 3. Attach LCD to SPI bus
    trans_done_sem = xSemaphoreCreateBinary();
    xSemaphoreGive(trans_done_sem);

    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num = pins->dc,
        .cs_gpio_num = pins->cs,
        .pclk_hz = LCD_PIXEL_CLOCK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
        .on_color_trans_done = on_color_trans_done,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_config, &io_handle));

    // 4. Install ST7789 panel driver
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = pins->rst,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_config, &panel_handle));

    // 5. Reset, init, and turn on display
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true)); // ST7789 IPS panels usually need invert=true
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    fb = heap_caps_malloc(LCD_WIDTH * LCD_HEIGHT * sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!fb) {
        ESP_LOGE(TAG, "Failed to allocate %d-byte framebuffer!", LCD_WIDTH * LCD_HEIGHT * 2);
    } else {
        memset(fb, 0, LCD_WIDTH * LCD_HEIGHT * sizeof(uint16_t));
    }
    ESP_LOGI(TAG, "ST7789 initialized.");
}

static void bl_apply(void)
{
    if (bl_pin == GPIO_NUM_NC) return;
    if (bl_pwm_ready) {
        uint32_t duty = bl_on ? (BL_DUTY_MAX * bl_brightness_pct) / 100 : 0;
        // Plain set + update (ledc_set_duty_and_update needs the fade service installed)
        ledc_set_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL, duty);
        ledc_update_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL);
    } else {
        gpio_set_level(bl_pin, bl_on ? 1 : 0);
    }
}

void display_set_backlight(bool on)
{
    bl_on = on;
    bl_apply();
}

void display_set_brightness(uint8_t percent)
{
    if (percent < 5) percent = 5;     // Never fully dark while "on"
    if (percent > 100) percent = 100;
    bl_brightness_pct = percent;
    bl_apply();
}

void display_sleep(void)
{
    // Let any in-flight DMA transfer finish before sending commands
    if (trans_done_sem) {
        xSemaphoreTake(trans_done_sem, pdMS_TO_TICKS(100));
        xSemaphoreGive(trans_done_sem);
    }

    display_set_backlight(false);
    if (panel_handle) {
        esp_lcd_panel_disp_on_off(panel_handle, false);
        esp_lcd_panel_disp_sleep(panel_handle, true); // ST7789 SLPIN: panel draws only a few uA
    }

    // Deep sleep releases normal GPIO outputs, and many ST7789 modules pull BLK
    // HIGH when it floats -> backlight turns back ON while "asleep".
    // Stop the PWM, take the pin back as a plain GPIO driven LOW, and latch it.
    if (bl_pin != GPIO_NUM_NC) {
        if (bl_pwm_ready) {
            ledc_stop(BL_LEDC_MODE, BL_LEDC_CHANNEL, 0);
        }
        gpio_config_t bl_cfg = {
            .pin_bit_mask = (1ULL << bl_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&bl_cfg);
        gpio_set_level(bl_pin, 0);
        gpio_hold_en(bl_pin);
    }
}

void display_fill_rect(int x, int y, int w, int h, uint16_t color_rgb565)
{
    if (!fb || w <= 0 || h <= 0) return;

    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    if (x + w > LCD_WIDTH) w = LCD_WIDTH - x;
    if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;
    if (w <= 0 || h <= 0) return;

    uint16_t swapped = swap16(color_rgb565);
    for (int yy = y; yy < y + h; yy++) {
        uint16_t *row = fb + yy * LCD_WIDTH + x;
        for (int i = 0; i < w; i++) row[i] = swapped;
    }
    mark_dirty(y, y + h);
}

void display_fill_color(uint16_t color_rgb565)
{
    display_fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, color_rgb565);
}

void display_draw_hline(int x, int y, int w, uint16_t color_rgb565)
{
    display_fill_rect(x, y, w, 1, color_rgb565);
}

void display_draw_vline(int x, int y, int h, uint16_t color_rgb565)
{
    display_fill_rect(x, y, 1, h, color_rgb565);
}

void display_draw_rect(int x, int y, int w, int h, uint16_t color_rgb565)
{
    if (w <= 0 || h <= 0) return;
    display_draw_hline(x, y, w, color_rgb565);
    display_draw_hline(x, y + h - 1, w, color_rgb565);
    display_draw_vline(x, y, h, color_rgb565);
    display_draw_vline(x + w - 1, y, h, color_rgb565);
}

void display_draw_circle(int cx, int cy, int r, uint16_t color_rgb565)
{
    int f = 1 - r;
    int ddF_x = 1;
    int ddF_y = -2 * r;
    int x = 0;
    int y = r;

    display_fill_rect(cx, cy + r, 1, 1, color_rgb565);
    display_fill_rect(cx, cy - r, 1, 1, color_rgb565);
    display_fill_rect(cx + r, cy, 1, 1, color_rgb565);
    display_fill_rect(cx - r, cy, 1, 1, color_rgb565);

    while (x < y) {
        if (f >= 0) {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        display_fill_rect(cx + x, cy + y, 1, 1, color_rgb565);
        display_fill_rect(cx - x, cy + y, 1, 1, color_rgb565);
        display_fill_rect(cx + x, cy - y, 1, 1, color_rgb565);
        display_fill_rect(cx - x, cy - y, 1, 1, color_rgb565);
        display_fill_rect(cx + y, cy + x, 1, 1, color_rgb565);
        display_fill_rect(cx - y, cy + x, 1, 1, color_rgb565);
        display_fill_rect(cx + y, cy - x, 1, 1, color_rgb565);
        display_fill_rect(cx - y, cy - x, 1, 1, color_rgb565);
    }
}

void display_fill_circle(int cx, int cy, int r, uint16_t color_rgb565)
{
    display_draw_vline(cx, cy - r, 2 * r + 1, color_rgb565);
    int f = 1 - r;
    int ddF_x = 1;
    int ddF_y = -2 * r;
    int x = 0;
    int y = r;

    while (x < y) {
        if (f >= 0) {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        display_draw_vline(cx + x, cy - y, 2 * y + 1, color_rgb565);
        display_draw_vline(cx - x, cy - y, 2 * y + 1, color_rgb565);
        display_draw_vline(cx + y, cy - x, 2 * x + 1, color_rgb565);
        display_draw_vline(cx - y, cy - x, 2 * x + 1, color_rgb565);
    }
}

void display_draw_char(int x, int y, char c, uint16_t fg, uint16_t bg, int scale)
{
    if (!fb || scale < 1) return;
    if (c < 0x20 || c > 0x7E) c = '?';

    int char_w = 6 * scale; // 5px glyph + 1px spacing
    int char_h = 7 * scale;
    if (x < 0 || y < 0 || x + char_w > LCD_WIDTH || y + char_h > LCD_HEIGHT) return;

    uint16_t fg_sw = swap16(fg);
    uint16_t bg_sw = swap16(bg);
    const uint8_t *glyph = font5x7[c - 0x20];

    for (int py = 0; py < char_h; py++) {
        int row = py / scale;
        uint16_t *dst = fb + (y + py) * LCD_WIDTH + x;
        for (int px = 0; px < char_w; px++) {
            int col = px / scale;
            bool on = (col < 5) && ((glyph[col] >> row) & 1);
            dst[px] = on ? fg_sw : bg_sw;
        }
    }
    mark_dirty(y, y + char_h);
}

void display_draw_text(int x, int y, const char *str, uint16_t fg, uint16_t bg, int scale)
{
    if (!str || scale < 1) return;
    int cur_x = x;
    int cur_y = y;
    int step_x = 6 * scale;
    int step_y = 8 * scale;

    while (*str) {
        if (*str == '\n') {
            cur_x = x;
            cur_y += step_y;
        } else {
            display_draw_char(cur_x, cur_y, *str, fg, bg, scale);
            cur_x += step_x;
        }
        str++;
    }
}

void display_draw_text_centered(int y, const char *str, uint16_t fg, uint16_t bg, int scale)
{
    if (!str || scale < 1) return;
    int len = (int)strlen(str);
    int total_w = len * 6 * scale;
    int x = (LCD_WIDTH - total_w) / 2;
    if (x < 0) x = 0;
    display_draw_text(x, y, str, fg, bg, scale);
}

// ============================================================================
// ANTI-ALIASED UI PRIMITIVES
// ============================================================================
// Everything renders straight into the framebuffer, blending against a known
// background color through a 16-step palette. display_flush() sends it.
#include <math.h>


// 16-entry palette from bg (0) to fg (15), byte-swapped for the panel
static void make_palette(uint16_t *pal, uint16_t fg, uint16_t bg)
{
    int fr = (fg >> 11) & 0x1F, fgc = (fg >> 5) & 0x3F, fb = fg & 0x1F;
    int br = (bg >> 11) & 0x1F, bgc = (bg >> 5) & 0x3F, bb = bg & 0x1F;
    for (int a = 0; a < 16; a++) {
        int r = br + ((fr - br) * a + 7) / 15;
        int g = bgc + ((fgc - bgc) * a + 7) / 15;
        int b = bb + ((fb - bb) * a + 7) / 15;
        pal[a] = swap16((uint16_t)((r << 11) | (g << 5) | b));
    }
}

// Blend two byte-swapped RGB565 pixels: a = 0 (all dst) .. 15 (all src)
static inline uint16_t blend_sw(uint16_t src_sw, uint16_t dst_sw, int a)
{
    if (a >= 15) return src_sw;
    if (a <= 0) return dst_sw;
    uint16_t s = swap16(src_sw), d = swap16(dst_sw);
    int r = ((d >> 11) & 0x1F) + ((((s >> 11) & 0x1F) - ((d >> 11) & 0x1F)) * a + 7) / 15;
    int g = ((d >> 5) & 0x3F)  + ((((s >> 5) & 0x3F)  - ((d >> 5) & 0x3F))  * a + 7) / 15;
    int b = (d & 0x1F)         + (((s & 0x1F)         - (d & 0x1F))         * a + 7) / 15;
    return swap16((uint16_t)((r << 11) | (g << 5) | b));
}

static inline int cov_to_alpha(float c)
{
    if (c <= 0.0f) return 0;
    if (c >= 1.0f) return 15;
    return (int)(c * 15.0f + 0.5f);
}

typedef void (*row_fill_fn)(uint16_t *row, int y, int x0, int w, void *ctx);

// Clip a region to the screen, then let the callback fill each framebuffer row.
static void render_region(int x, int y, int w, int h, row_fill_fn fill, void *ctx)
{
    if (!fb) return;
    int x1 = x + w, y1 = y + h;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x1 > LCD_WIDTH) x1 = LCD_WIDTH;
    if (y1 > LCD_HEIGHT) y1 = LCD_HEIGHT;
    w = x1 - x;
    h = y1 - y;
    if (w <= 0 || h <= 0) return;

    for (int yy = y; yy < y1; yy++) {
        fill(fb + yy * LCD_WIDTH + x, yy, x, w, ctx);
    }
    mark_dirty(y, y1);
}

// ---------------------------------------------------------------- text
#define TEXT_MAX_GLYPHS 48

static const font_glyph_t *glyph_for(const font_t *f, char c)
{
    uint8_t code = (uint8_t)c;
    if (code < f->first || code > f->last) code = '?';
    if (code < f->first || code > f->last) code = f->first;
    return &f->glyphs[code - f->first];
}

int display_text_width(const font_t *font, const char *str)
{
    int w = 0;
    for (const char *p = str; p && *p; p++) {
        w += glyph_for(font, *p)->adv;
    }
    return w;
}

typedef struct {
    const font_t *font;
    const font_glyph_t *g[TEXT_MAX_GLYPHS];
    int gx[TEXT_MAX_GLYPHS];   // Absolute x of each glyph's bitmap
    int n;
    int top;                   // Absolute y of the line box
    uint16_t pal[16];
} text_ctx_t;

static void text_fill_row(uint16_t *row, int y, int x0, int w, void *vctx)
{
    text_ctx_t *c = (text_ctx_t *)vctx;
    uint16_t bgc = c->pal[0];
    for (int i = 0; i < w; i++) row[i] = bgc;

    int ly = y - c->top;
    for (int k = 0; k < c->n; k++) {
        const font_glyph_t *g = c->g[k];
        int gy = ly - g->yo;
        if (g->w == 0 || gy < 0 || gy >= g->h) continue;
        const uint8_t *bm = c->font->bitmap + g->off;
        int base = gy * g->w;
        for (int gx = 0; gx < g->w; gx++) {
            int px = c->gx[k] + gx - x0;
            if (px < 0 || px >= w) continue;
            int idx = base + gx;
            uint8_t b = bm[idx >> 1];
            int a = (idx & 1) ? (b & 0x0F) : (b >> 4);
            if (a) row[px] = c->pal[a];
        }
    }
}

void display_text_box(int x, int y, int w, const char *str, const font_t *font,
                      uint16_t fg, uint16_t bg, ui_align_t align)
{
    if (!font || !str || w <= 0) return;
    static text_ctx_t ctx; // Large-ish: keep off the task stack (UI runs on one task)
    ctx.font = font;
    ctx.top = y;
    ctx.n = 0;
    make_palette(ctx.pal, fg, bg);

    int tw = display_text_width(font, str);
    int pen = x;
    if (align == ALIGN_CENTER) pen = x + (w - tw) / 2;
    else if (align == ALIGN_RIGHT) pen = x + w - tw;

    for (const char *p = str; *p && ctx.n < TEXT_MAX_GLYPHS; p++) {
        const font_glyph_t *g = glyph_for(font, *p);
        ctx.g[ctx.n] = g;
        ctx.gx[ctx.n] = pen + g->xo;
        ctx.n++;
        pen += g->adv;
    }
    render_region(x, y, w, font->line_h, text_fill_row, &ctx);
}

static void text_blend_row(uint16_t *row, int y, int x0, int w, void *vctx)
{
    text_ctx_t *c = (text_ctx_t *)vctx;
    int ly = y - c->top;
    for (int k = 0; k < c->n; k++) {
        const font_glyph_t *g = c->g[k];
        int gy = ly - g->yo;
        if (g->w == 0 || gy < 0 || gy >= g->h) continue;
        const uint8_t *bm = c->font->bitmap + g->off;
        int base = gy * g->w;
        for (int gx = 0; gx < g->w; gx++) {
            int px = c->gx[k] + gx - x0;
            if (px < 0 || px >= w) continue;
            int idx = base + gx;
            uint8_t b = bm[idx >> 1];
            int a = (idx & 1) ? (b & 0x0F) : (b >> 4);
            if (a) row[px] = blend_sw(c->pal[15], row[px], a);
        }
    }
}

void display_text_over(int x, int y, const char *str, const font_t *font, uint16_t fg)
{
    if (!font || !str) return;
    static text_ctx_t ctx;
    ctx.font = font;
    ctx.top = y;
    ctx.n = 0;
    make_palette(ctx.pal, fg, fg);
    int pen = x;
    for (const char *p = str; *p && ctx.n < TEXT_MAX_GLYPHS; p++) {
        const font_glyph_t *g = glyph_for(font, *p);
        ctx.g[ctx.n] = g;
        ctx.gx[ctx.n] = pen + g->xo;
        ctx.n++;
        pen += g->adv;
    }
    render_region(x, y, pen - x, font->line_h, text_blend_row, &ctx);
}

void display_text(int x, int y, const char *str, const font_t *font, uint16_t fg, uint16_t bg)
{
    display_text_box(x, y, display_text_width(font, str), str, font, fg, bg, ALIGN_LEFT);
}

void display_text_centered(int y, const char *str, const font_t *font, uint16_t fg, uint16_t bg)
{
    int tw = display_text_width(font, str);
    display_text_box((LCD_WIDTH - tw) / 2, y, tw, str, font, fg, bg, ALIGN_LEFT);
}

void display_text_right(int x_right, int y, const char *str, const font_t *font, uint16_t fg, uint16_t bg)
{
    int tw = display_text_width(font, str);
    display_text_box(x_right - tw, y, tw, str, font, fg, bg, ALIGN_LEFT);
}

// ---------------------------------------------------------------- shapes
typedef struct {
    float cx, cy, r;          // circle
    float hx, hy, hw, hh;     // round rect: center + half size
    uint16_t pal[16];
} shape_ctx_t;

static void circle_fill_row(uint16_t *row, int y, int x0, int w, void *vctx)
{
    shape_ctx_t *c = (shape_ctx_t *)vctx;
    float dy = (y + 0.5f) - c->cy;
    for (int i = 0; i < w; i++) {
        float dx = (x0 + i + 0.5f) - c->cx;
        float d = sqrtf(dx * dx + dy * dy);
        int a = cov_to_alpha(c->r - d + 0.5f);
        if (a) row[i] = blend_sw(c->pal[15], row[i], a); // Only touch covered pixels
    }
}

void display_fill_circle_aa(int cx, int cy, int r, uint16_t color, uint16_t bg)
{
    shape_ctx_t ctx = { .cx = cx + 0.5f, .cy = cy + 0.5f, .r = (float)r };
    make_palette(ctx.pal, color, bg);
    render_region(cx - r - 1, cy - r - 1, 2 * r + 3, 2 * r + 3, circle_fill_row, &ctx);
}

static void rrect_fill_row(uint16_t *row, int y, int x0, int w, void *vctx)
{
    shape_ctx_t *c = (shape_ctx_t *)vctx;
    float qy = fabsf((y + 0.5f) - c->hy) - (c->hh - c->r);
    for (int i = 0; i < w; i++) {
        float qx = fabsf((x0 + i + 0.5f) - c->hx) - (c->hw - c->r);
        float ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
        float inside = (qx > qy ? qx : qy);
        if (inside > 0) inside = 0;
        float d = sqrtf(ox * ox + oy * oy) + inside - c->r;
        int a = cov_to_alpha(0.5f - d);
        if (a) row[i] = blend_sw(c->pal[15], row[i], a); // Only touch covered pixels
    }
}

void display_fill_round_rect(int x, int y, int w, int h, int r, uint16_t color, uint16_t bg)
{
    if (w <= 0 || h <= 0) return;
    if (r * 2 > w) r = w / 2;
    if (r * 2 > h) r = h / 2;
    shape_ctx_t ctx = { .hx = x + w / 2.0f, .hy = y + h / 2.0f, .hw = w / 2.0f, .hh = h / 2.0f, .r = (float)r };
    make_palette(ctx.pal, color, bg);
    render_region(x, y, w, h, rrect_fill_row, &ctx);
}

// ---------------------------------------------------------------- ring
// Rendered one row-span at a time (left and right halves separately) so the
// inside of the ring is never touched.
void display_draw_ring(int cx, int cy, int r_out, int thick, int sweep_deg,
                       uint16_t color, uint16_t track, uint16_t bg)
{
    if (!fb || r_out <= 0) return;
    uint16_t pal_on[16], pal_off[16];
    make_palette(pal_on, color, bg);
    make_palette(pal_off, track, bg);

    const float fcx = cx + 0.5f, fcy = cy + 0.5f;
    const float ro = (float)r_out, ri = (float)(r_out - thick);
    const float sweep = (float)sweep_deg;

    for (int y = cy - r_out - 1; y <= cy + r_out + 1; y++) {
        if (y < 0 || y >= LCD_HEIGHT) continue;
        float dy = (y + 0.5f) - fcy;
        if (fabsf(dy) > ro + 1.0f) continue;

        float xo = sqrtf(fmaxf(ro * ro - dy * dy, 0.0f)) + 1.5f;
        float xi = (fabsf(dy) < ri - 1.0f) ? sqrtf(ri * ri - dy * dy) - 1.5f : -1.0f;

        // Up to two spans: [-xo, -xi] and [xi, xo] (one span if the row misses the hole)
        int spans[2][2];
        int ns = 0;
        if (xi > 0) {
            spans[ns][0] = (int)floorf(fcx - xo); spans[ns][1] = (int)ceilf(fcx - xi); ns++;
            spans[ns][0] = (int)floorf(fcx + xi); spans[ns][1] = (int)ceilf(fcx + xo); ns++;
        } else {
            spans[ns][0] = (int)floorf(fcx - xo); spans[ns][1] = (int)ceilf(fcx + xo); ns++;
        }

        for (int s = 0; s < ns; s++) {
            int a = spans[s][0], b = spans[s][1];
            if (a < 0) a = 0;
            if (b > LCD_WIDTH) b = LCD_WIDTH;
            int w = b - a;
            if (w <= 0) continue;

            uint16_t *dst = fb + y * LCD_WIDTH + a;
            for (int i = 0; i < w; i++) {
                float dx = (a + i + 0.5f) - fcx;
                float d = sqrtf(dx * dx + dy * dy);
                float cov = fminf(ro - d + 0.5f, d - ri + 0.5f);
                int al = cov_to_alpha(cov);
                if (al == 0) continue; // Leave pixels outside the ring untouched
                if (sweep >= 360.0f) {
                    dst[i] = blend_sw(pal_on[15], dst[i], al);
                } else {
                    float ang = atan2f(dx, -dy) * (180.0f / (float)M_PI); // 0 = 12 o'clock, clockwise
                    if (ang < 0) ang += 360.0f;
                    dst[i] = blend_sw((ang <= sweep) ? pal_on[15] : pal_off[15], dst[i], al);
                }
            }
        }
    }
    mark_dirty(cy - r_out - 1 < 0 ? 0 : cy - r_out - 1, cy + r_out + 2 > LCD_HEIGHT ? LCD_HEIGHT : cy + r_out + 2);
}

// ---------------------------------------------------------------- images
typedef struct {
    const ui_image_t *img;
    int ix, iy;  // Image origin on screen
} img_ctx_t;

static void image_fill_row(uint16_t *row, int y, int x0, int w, void *vctx)
{
    img_ctx_t *c = (img_ctx_t *)vctx;
    const uint16_t *src = c->img->px + (y - c->iy) * c->img->w + (x0 - c->ix);
    memcpy(row, src, (size_t)w * sizeof(uint16_t));
}

void display_draw_image(int x, int y, const ui_image_t *img)
{
    if (!img) return;
    img_ctx_t ctx = { .img = img, .ix = x, .iy = y };
    render_region(x, y, img->w, img->h, image_fill_row, &ctx);
}
