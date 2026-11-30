#include "imu_bno055.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "IMU_BNO055";

#define BNO055_ADDR         0x28 // Default address (0x29 if ADR pin is HIGH)
#define BNO055_REG_CHIP_ID  0x00
#define BNO055_REG_EULER_H  0x1A // 6 bytes: Heading, Roll, Pitch (LSB/MSB)
#define BNO055_REG_OPR_MODE 0x3D

#define BNO055_CHIP_ID_VAL  0xA0
#define BNO055_MODE_NDOF    0x0C
#define BNO055_REG_LIA_X    0x28 // 6 bytes: Linear Acceleration X, Y, Z
#define BNO055_REG_CALIB    0x35 // 1 byte: SYS[7:6], GYR[5:4], ACC[3:2], MAG[1:0]

#define BNO055_REG_PWR_MODE 0x3E

#define BNO055_MODE_CONFIG  0x00
#define BNO055_MODE_ACCONLY 0x01
#define BNO055_PWR_NORMAL   0x00
#define BNO055_PWR_LOW      0x01
#define BNO055_PWR_SUSPEND  0x02

#define BNO055_REG_PAGE_ID     0x07 // Register map page select (0 or 1)
#define BNO055_REG_ACC_DATA_X  0x08 // 6 bytes: raw Accel X, Y, Z (incl. gravity), 1 m/s^2 = 100 LSB
#define BNO055_REG_INT_STA     0x37
#define BNO055_REG_SYS_TRIGGER 0x3F
#define BNO055_SYS_TRIG_RST_INT 0x40 // Resets the latched INT pin

// Page 1 registers
#define BNO055_P1_INT_MSK      0x0F // Route interrupt to INT pin
#define BNO055_P1_INT_EN       0x10 // Enable interrupt
#define BNO055_P1_ACC_AM_THRES 0x11 // Any-motion threshold (1 LSB = 7.81 mg in default 4G range)
#define BNO055_P1_ACC_INT_SET  0x12 // [1:0] AM duration (N+1 samples), [4:2] X/Y/Z axis enables
#define BNO055_INT_ACC_AM      0x40 // Any-motion bit in INT_MSK / INT_EN

// --- Wake-on-motion tuning ---
// Threshold: bigger = needs a firmer wrist flick, fewer false wakes.
// 0x0C ~= 94 mg (very twitchy), 0x14 ~= 156 mg (BNO055 default), 0x1A ~= 203 mg.
#define WAKE_AM_THRESHOLD      0x14
// Any-motion must last (WAKE_AM_DURATION + 1) consecutive samples.
#define WAKE_AM_DURATION       0x01
// LOW_POWER mode = accel sleeps between samples (lowest current).
// If wake-on-motion never fires on your board, try BNO055_PWR_NORMAL here.
#define WAKE_PWR_MODE          BNO055_PWR_LOW

static i2c_master_bus_handle_t bus_handle = NULL;
static i2c_master_dev_handle_t dev_handle = NULL;

static esp_err_t bno_read(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev_handle, &reg, 1, data, len, 100);
}

static esp_err_t bno_write_byte(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev_handle, buf, sizeof(buf), 100);
}

static esp_err_t imu_bus_setup(gpio_num_t sda_pin, gpio_num_t scl_pin, gpio_num_t pwr_pin)
{
    if (dev_handle) {
        return ESP_OK; // Already set up
    }

    // 1. Enable Feather's onboard I2C power / pull-ups
    if (pwr_pin != GPIO_NUM_NC) {
        gpio_config_t pwr_cfg = {
            .pin_bit_mask = (1ULL << pwr_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&pwr_cfg);
        gpio_set_level(pwr_pin, 1);
        vTaskDelay(pdMS_TO_TICKS(10)); // Let rail stabilize
    }

    // 2. Initialize I2C Master Bus
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = sda_pin,
        .scl_io_num = scl_pin,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus_handle);
    if (err != ESP_OK) return err;

    // 3. Attach BNO055 device
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BNO055_ADDR,
        .scl_speed_hz = 100000, // 100 kHz for BNO055 clock stretching
    };
    return i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
}

// Poll the chip ID until the BNO055 answers. After a cold power-on it needs
// ~650 ms; after deep sleep it is already running and answers immediately.
static esp_err_t imu_wait_for_chip(uint8_t *out_chip_id)
{
    uint8_t chip_id = 0;
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 20; i++) { // up to ~1 s
        err = bno_read(BNO055_REG_CHIP_ID, &chip_id, 1);
        if (err == ESP_OK && chip_id == BNO055_CHIP_ID_VAL) {
            if (out_chip_id) *out_chip_id = chip_id;
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_LOGE(TAG, "BNO055 not found! err=%s, chip_id=0x%02X (expected 0xA0)",
             esp_err_to_name(err), chip_id);
    return ESP_FAIL;
}

esp_err_t imu_attach(gpio_num_t sda_pin, gpio_num_t scl_pin, gpio_num_t pwr_pin)
{
    esp_err_t err = imu_bus_setup(sda_pin, scl_pin, pwr_pin);
    if (err != ESP_OK) return err;
    return imu_wait_for_chip(NULL);
}

esp_err_t imu_init(gpio_num_t sda_pin, gpio_num_t scl_pin, gpio_num_t pwr_pin)
{
    ESP_ERROR_CHECK(imu_bus_setup(sda_pin, scl_pin, pwr_pin));

    // 4. Verify Chip ID
    uint8_t chip_id = 0;
    if (imu_wait_for_chip(&chip_id) != ESP_OK) {
        return ESP_FAIL;
    }

    // 5. Switch to CONFIG -> NORMAL power -> NDOF fusion mode
    ESP_ERROR_CHECK(bno_write_byte(BNO055_REG_PAGE_ID, 0));
    ESP_ERROR_CHECK(bno_write_byte(BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG));
    vTaskDelay(pdMS_TO_TICKS(25));

    // Turn off the wake-on-motion interrupt left over from deep sleep
    ESP_ERROR_CHECK(bno_write_byte(BNO055_REG_PAGE_ID, 1));
    ESP_ERROR_CHECK(bno_write_byte(BNO055_P1_INT_EN, 0x00));
    ESP_ERROR_CHECK(bno_write_byte(BNO055_P1_INT_MSK, 0x00));
    ESP_ERROR_CHECK(bno_write_byte(BNO055_REG_PAGE_ID, 0));
    imu_clear_interrupt();

    ESP_ERROR_CHECK(bno_write_byte(BNO055_REG_PWR_MODE, BNO055_PWR_NORMAL));
    vTaskDelay(pdMS_TO_TICKS(10));

    esp_err_t err = bno_write_byte(BNO055_REG_OPR_MODE, BNO055_MODE_NDOF);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set NDOF mode");
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(25));

    ESP_LOGI(TAG, "BNO055 AWAKE (Chip ID: 0x%02X, Power: NORMAL, Mode: NDOF)", chip_id);
    return ESP_OK;
}

esp_err_t imu_read_euler(imu_euler_t *out_euler)
{
    uint8_t raw[6] = {0};
    esp_err_t err = bno_read(BNO055_REG_EULER_H, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    int16_t h = (int16_t)((raw[1] << 8) | raw[0]);
    int16_t r = (int16_t)((raw[3] << 8) | raw[2]);
    int16_t p = (int16_t)((raw[5] << 8) | raw[4]);

    // BNO055 datasheet: 1 degree = 16 LSB
    out_euler->heading = h / 16.0f;
    out_euler->roll    = r / 16.0f;
    out_euler->pitch   = p / 16.0f;

    return ESP_OK;
}
esp_err_t imu_read_linear_accel(imu_vec3_t *out_accel)
{
    uint8_t raw[6] = {0};
    esp_err_t err = bno_read(BNO055_REG_LIA_X, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    int16_t x = (int16_t)((raw[1] << 8) | raw[0]);
    int16_t y = (int16_t)((raw[3] << 8) | raw[2]);
    int16_t z = (int16_t)((raw[5] << 8) | raw[4]);

    // BNO055 datasheet: 1 m/s^2 = 100 LSB
    out_accel->x = x / 100.0f;
    out_accel->y = y / 100.0f;
    out_accel->z = z / 100.0f;

    return ESP_OK;
}

esp_err_t imu_read_accel(imu_vec3_t *out_accel)
{
    uint8_t raw[6] = {0};
    esp_err_t err = bno_read(BNO055_REG_ACC_DATA_X, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    int16_t x = (int16_t)((raw[1] << 8) | raw[0]);
    int16_t y = (int16_t)((raw[3] << 8) | raw[2]);
    int16_t z = (int16_t)((raw[5] << 8) | raw[4]);

    // BNO055 datasheet: 1 m/s^2 = 100 LSB
    out_accel->x = x / 100.0f;
    out_accel->y = y / 100.0f;
    out_accel->z = z / 100.0f;

    return ESP_OK;
}

esp_err_t imu_read_calib(imu_calib_t *out_calib)
{
    uint8_t val = 0;
    esp_err_t err = bno_read(BNO055_REG_CALIB, &val, 1);
    if (err != ESP_OK) {
        return err;
    }

    out_calib->sys   = (val >> 6) & 0x03;
    out_calib->gyro  = (val >> 4) & 0x03;
    out_calib->accel = (val >> 2) & 0x03;
    out_calib->mag   = val & 0x03;

    return ESP_OK;
}
esp_err_t imu_sleep(void)
{
    // Must enter CONFIG mode before changing power mode
    esp_err_t err = bno_write_byte(BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enter CONFIG mode before sleep");
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(25));

    err = bno_write_byte(BNO055_REG_PWR_MODE, BNO055_PWR_SUSPEND);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set BNO055 Suspend mode");
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    ESP_LOGI(TAG, "BNO055 ASLEEP (Power: SUSPEND ~40uA)");
    return ESP_OK;
}

esp_err_t imu_clear_interrupt(void)
{
    uint8_t sta = 0;
    bno_read(BNO055_REG_INT_STA, &sta, 1); // Reading also clears status bits
    return bno_write_byte(BNO055_REG_SYS_TRIGGER, BNO055_SYS_TRIG_RST_INT);
}

esp_err_t imu_enable_wake_on_motion(void)
{
    esp_err_t err;

    // 1. CONFIG mode (required before changing power mode / interrupt settings)
    err = bno_write_byte(BNO055_REG_PAGE_ID, 0);
    if (err == ESP_OK) err = bno_write_byte(BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wake-on-motion: failed to enter CONFIG mode");
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(25));

    // 2. Page 1: any-motion threshold, duration, all 3 axes, route to INT pin
    err = bno_write_byte(BNO055_REG_PAGE_ID, 1);
    if (err == ESP_OK) err = bno_write_byte(BNO055_P1_ACC_AM_THRES, WAKE_AM_THRESHOLD);
    if (err == ESP_OK) err = bno_write_byte(BNO055_P1_ACC_INT_SET, 0x1C | (WAKE_AM_DURATION & 0x03));
    if (err == ESP_OK) err = bno_write_byte(BNO055_P1_INT_MSK, BNO055_INT_ACC_AM);
    if (err == ESP_OK) err = bno_write_byte(BNO055_P1_INT_EN, BNO055_INT_ACC_AM);
    bno_write_byte(BNO055_REG_PAGE_ID, 0); // Always return to page 0
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wake-on-motion: failed to configure any-motion interrupt");
        return err;
    }

    // 3. Low-power, accelerometer-only operation
    err = bno_write_byte(BNO055_REG_PWR_MODE, WAKE_PWR_MODE);
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(10));
        err = bno_write_byte(BNO055_REG_OPR_MODE, BNO055_MODE_ACCONLY);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wake-on-motion: failed to enter ACCONLY mode");
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(25));

    // 4. Start with the INT line released (LOW)
    imu_clear_interrupt();

    ESP_LOGI(TAG, "BNO055 WAKE-ON-MOTION armed (ACCONLY, %s power, AM thres 0x%02X)",
             WAKE_PWR_MODE == BNO055_PWR_LOW ? "LOW" : "NORMAL", WAKE_AM_THRESHOLD);
    return ESP_OK;
}
