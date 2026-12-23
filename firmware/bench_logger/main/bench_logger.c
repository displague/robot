/*
 * bench_logger.c - ESP32-S3-DevKitC-1 N16R8 bench logger and drive firmware (docs/53, D-021).
 *
 * Streams 500 Hz CSV over USB Serial/JTAG with the 12 docs/53 columns plus raw counts:
 *   t_s,v_bus_v,duty,i_a,enc_motor_rad,enc_gear_rad,enc_drum_rad,enc_lever_rad,
 *   f1_n,f2_n,temp_can_c,temp_gear_c,raw_i_adc,raw_hx1,raw_hx2,raw_enc_gear,raw_enc_drum,raw_enc_lever,fault_code
 *
 * IMPORTANT:
 * - A software current/temperature limit does NOT replace the 40 A fuse and hardware latching E-stop.
 * - The 1 ms over-current cut-off is a design target until measured on hardware.
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bench_safety.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Pinout verified against ESP32-S3-WROOM-1 N16R8 datasheet:
 * - Avoids GPIO 35-37 (Octal SPI PSRAM), GPIO 26-32 (internal SPI flash/PSRAM),
 *   GPIO 0/3/45/46 (strapping), GPIO 19/20 (native USB), GPIO 43/44 (UART0). */
#define PIN_ADC_CURRENT    ADC_CHANNEL_3  /* GPIO 4 */
#define PIN_ADC_VBUS       ADC_CHANNEL_4  /* GPIO 5 */
#define PIN_ADC_ENC3_AN    ADC_CHANNEL_5  /* GPIO 6: AS5600 #3 analog OUT */

#define PIN_RPWM           GPIO_NUM_7
#define PIN_LPWM           GPIO_NUM_8
#define PIN_MOTOR_EN       GPIO_NUM_9     /* external 10 kOhm pull-down keeps motor OFF at boot */
#define PIN_ESTOP_IN       GPIO_NUM_10    /* active-low NC E-stop sense with pull-up */

#define PIN_I2C0_SDA       GPIO_NUM_11    /* AS5600 #1: gear output */
#define PIN_I2C0_SCL       GPIO_NUM_12
#define PIN_I2C1_SDA       GPIO_NUM_13    /* AS5600 #2: drum */
#define PIN_I2C1_SCL       GPIO_NUM_14

#define PIN_HX1_DOUT       GPIO_NUM_15
#define PIN_HX1_SCK        GPIO_NUM_16
#define PIN_HX2_DOUT       GPIO_NUM_17
#define PIN_HX2_SCK        GPIO_NUM_18
#define PIN_HX_RATE        GPIO_NUM_21    /* HIGH = 80 SPS, LOW = 10 SPS */

#define PIN_TEMP_CAN_DQ    GPIO_NUM_38    /* DS18B20 motor can */
#define PIN_TEMP_GEAR_DQ   GPIO_NUM_39    /* DS18B20 gearbox ring */

#define AS5600_ADDR        0x36
#define AS5600_RAW_ANGLE   0x0C
#define TICK_PERIOD_US     2000ULL        /* 500 Hz */

typedef struct {
    float acs_zero_adc;
    float acs_a_per_count;
    float vbus_v_per_count;
    float hx1_offset;
    float hx1_n_per_count;
    float hx2_offset;
    float hx2_n_per_count;
} bench_cal_t;

typedef struct {
    bool initialized;
    uint16_t last_raw;
    int32_t turns;
    double rad;
} unwrap_state_t;

static bench_cal_t g_cal = {
    .acs_zero_adc = 2048.0f,
    .acs_a_per_count = 0.040f,
    .vbus_v_per_count = 0.0044f,
    .hx1_offset = 0.0f,
    .hx1_n_per_count = 0.001f,
    .hx2_offset = 0.0f,
    .hx2_n_per_count = 0.001f,
};

static bench_safety_state_t g_safety;
static adc_oneshot_unit_handle_t g_adc1;
static unwrap_state_t g_unwrap_gear, g_unwrap_drum, g_unwrap_lever;
static int32_t g_last_hx1 = 0, g_last_hx2 = 0;
static float g_last_f1 = 0.0f, g_last_f2 = 0.0f;
static float g_last_temp_can = 25.0f, g_last_temp_gear = 25.0f;
static bool g_temp_can_valid = true;

static double unwrap_as5600(unwrap_state_t *u, uint16_t raw12) {
    raw12 &= 0x0FFF;
    if (!u->initialized) {
        u->initialized = true;
        u->last_raw = raw12;
        u->turns = 0;
    } else {
        int32_t diff = (int32_t)raw12 - (int32_t)u->last_raw;
        if (diff > 2048) u->turns--;
        else if (diff < -2048) u->turns++;
        u->last_raw = raw12;
    }
    u->rad = ((double)u->turns * 4096.0 + (double)raw12) * (2.0 * M_PI / 4096.0);
    return u->rad;
}

static bool read_as5600_i2c(i2c_port_t port, uint16_t *out_raw) {
    uint8_t reg = AS5600_RAW_ANGLE;
    uint8_t buf[2] = {0, 0};
    if (i2c_master_write_read_device(port, AS5600_ADDR, &reg, 1, buf, 2, pdMS_TO_TICKS(2)) != ESP_OK) {
        return false;
    }
    *out_raw = ((uint16_t)(buf[0] & 0x0F) << 8) | buf[1];
    return true;
}

static bool read_hx711_nonblocking(gpio_num_t dout, gpio_num_t sck, int32_t *out_raw) {
    if (gpio_get_level(dout) != 0) return false;
    int32_t val = 0;
    for (int i = 0; i < 24; i++) {
        gpio_set_level(sck, 1);
        esp_rom_delay_us(1);
        val = (val << 1) | gpio_get_level(dout);
        gpio_set_level(sck, 0);
        esp_rom_delay_us(1);
    }
    /* 25th pulse selects Channel A, gain 128 */
    gpio_set_level(sck, 1);
    esp_rom_delay_us(1);
    gpio_set_level(sck, 0);
    if (val & 0x800000) val |= ~0xFFFFFF;
    *out_raw = val;
    return true;
}

static void apply_motor_output(bool enable, float duty) {
    if (!enable || fabsf(duty) < 1e-4f) {
        gpio_set_level(PIN_MOTOR_EN, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        return;
    }
    uint32_t max_pwm = 1023U;
    uint32_t pwm = (uint32_t)(fabsf(duty) * (float)max_pwm);
    if (pwm > max_pwm) pwm = max_pwm;
    gpio_set_level(PIN_MOTOR_EN, 1);
    if (duty >= 0.0f) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, pwm);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
    } else {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, pwm);
    }
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

static void handle_serial_line(const char *line, uint64_t now_us, bool *hb_seen) {
    if (strncmp(line, "HB", 2) == 0) {
        *hb_seen = true;
    } else if (strncmp(line, "STOP", 4) == 0) {
        bench_safety_disarm(&g_safety);
    } else if (strncmp(line, "DUTY ", 5) == 0) {
        float d = strtof(line + 5, NULL);
        bench_safety_set_command(&g_safety, BENCH_MODE_DUTY, d, g_safety.cfg.max_current_a, now_us);
    } else if (strncmp(line, "ILIM ", 5) == 0) {
        float duty = 0.0f, ilim = 0.0f;
        if (sscanf(line + 5, "%f %f", &duty, &ilim) == 2) {
            bench_safety_set_command(&g_safety, BENCH_MODE_CURRENT_LIMIT, duty, ilim, now_us);
        }
    } else if (strncmp(line, "RAMP ", 5) == 0) {
        float target_i = strtof(line + 5, NULL);
        bench_safety_set_command(&g_safety, BENCH_MODE_RAMP, 1.0f, target_i, now_us);
    } else if (strncmp(line, "RATE ", 5) == 0) {
        int sps = atoi(line + 5);
        gpio_set_level(PIN_HX_RATE, sps >= 80 ? 1 : 0);
    }
}

void app_main(void) {
    gpio_set_level(PIN_MOTOR_EN, 0);
    gpio_set_direction(PIN_MOTOR_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_ESTOP_IN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_ESTOP_IN, GPIO_PULLUP_ONLY);
    gpio_set_direction(PIN_HX_RATE, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_HX_RATE, 1); /* default 80 SPS */

    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 20000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tcfg);
    ledc_channel_config_t ch0 = {.gpio_num = PIN_RPWM, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0};
    ledc_channel_config_t ch1 = {.gpio_num = PIN_LPWM, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_0};
    ledc_channel_config(&ch0);
    ledc_channel_config(&ch1);
    apply_motor_output(false, 0.0f);

    adc_oneshot_unit_init_cfg_t adc_cfg = {.unit_id = ADC_UNIT_1};
    adc_oneshot_new_unit(&adc_cfg, &g_adc1);
    adc_oneshot_chan_cfg_t ch_cfg = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    adc_oneshot_config_channel(g_adc1, PIN_ADC_CURRENT, &ch_cfg);
    adc_oneshot_config_channel(g_adc1, PIN_ADC_VBUS, &ch_cfg);
    adc_oneshot_config_channel(g_adc1, PIN_ADC_ENC3_AN, &ch_cfg);

    i2c_config_t i2c0 = {.mode = I2C_MODE_MASTER, .sda_io_num = PIN_I2C0_SDA, .scl_io_num = PIN_I2C0_SCL, .sda_pullup_en = GPIO_PULLUP_ENABLE, .scl_pullup_en = GPIO_PULLUP_ENABLE, .master.clk_speed = 400000};
    i2c_param_config(I2C_NUM_0, &i2c0);
    i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);

    i2c_config_t i2c1 = {.mode = I2C_MODE_MASTER, .sda_io_num = PIN_I2C1_SDA, .scl_io_num = PIN_I2C1_SCL, .sda_pullup_en = GPIO_PULLUP_ENABLE, .scl_pullup_en = GPIO_PULLUP_ENABLE, .master.clk_speed = 400000};
    i2c_param_config(I2C_NUM_1, &i2c1);
    i2c_driver_install(I2C_NUM_1, I2C_MODE_MASTER, 0, 0, 0);

    esp_task_wdt_add(NULL);
    uint64_t t0_us = (uint64_t)esp_timer_get_time();
    bench_safety_config_t scfg = bench_safety_default_config();
    bench_safety_init(&g_safety, &scfg, t0_us);

    printf("t_s,v_bus_v,duty,i_a,enc_motor_rad,enc_gear_rad,enc_drum_rad,enc_lever_rad,"
           "f1_n,f2_n,temp_can_c,temp_gear_c,raw_i_adc,raw_hx1,raw_hx2,raw_enc_gear,raw_enc_drum,raw_enc_lever,fault_code\n");

    char cmd_buf[128];
    size_t cmd_len = 0;
    uint64_t next_tick_us = t0_us;

    while (1) {
        esp_task_wdt_reset();
        uint64_t now_us = (uint64_t)esp_timer_get_time();
        bool hb_seen = false;
        int ch;
        while ((ch = getchar()) != EOF) {
            if (ch == '\n' || ch == '\r') {
                if (cmd_len > 0) {
                    cmd_buf[cmd_len] = '\0';
                    handle_serial_line(cmd_buf, now_us, &hb_seen);
                    cmd_len = 0;
                }
            } else if (cmd_len + 1 < sizeof(cmd_buf)) {
                cmd_buf[cmd_len++] = (char)ch;
            }
        }

        int raw_i = 0, raw_vbus = 0, raw_enc3 = 0;
        bool i_ok = (adc_oneshot_read(g_adc1, PIN_ADC_CURRENT, &raw_i) == ESP_OK);
        adc_oneshot_read(g_adc1, PIN_ADC_VBUS, &raw_vbus);
        adc_oneshot_read(g_adc1, PIN_ADC_ENC3_AN, &raw_enc3);
        float i_a = ((float)raw_i - g_cal.acs_zero_adc) * g_cal.acs_a_per_count;
        float v_bus = (float)raw_vbus * g_cal.vbus_v_per_count;

        uint16_t raw_gear = 0, raw_drum = 0;
        if (read_as5600_i2c(I2C_NUM_0, &raw_gear)) unwrap_as5600(&g_unwrap_gear, raw_gear);
        if (read_as5600_i2c(I2C_NUM_1, &raw_drum)) unwrap_as5600(&g_unwrap_drum, raw_drum);
        unwrap_as5600(&g_unwrap_lever, (uint16_t)raw_enc3);

        if (read_hx711_nonblocking(PIN_HX1_DOUT, PIN_HX1_SCK, &g_last_hx1)) {
            g_last_f1 = ((float)g_last_hx1 - g_cal.hx1_offset) * g_cal.hx1_n_per_count;
        }
        if (read_hx711_nonblocking(PIN_HX2_DOUT, PIN_HX2_SCK, &g_last_hx2)) {
            g_last_f2 = ((float)g_last_hx2 - g_cal.hx2_offset) * g_cal.hx2_n_per_count;
        }

        bench_sensor_input_t sin = {
            .now_us = now_us,
            .estop_asserted = (gpio_get_level(PIN_ESTOP_IN) == 0),
            .usb_heartbeat_seen = hb_seen,
            .i_a = i_a,
            .raw_i_adc = raw_i,
            .current_valid = i_ok,
            .temp_can_c = g_last_temp_can,
            .temp_valid = g_temp_can_valid,
            .temp_updated = true,
        };
        bench_safety_step(&g_safety, &sin);
        apply_motor_output(g_safety.motor_enable, g_safety.out_duty);

        double t_s = (double)(now_us - t0_us) * 1e-6;
        printf("%.4f,%.3f,%.4f,%.3f,,%.5f,%.5f,%.5f,%.3f,%.3f,%.2f,%.2f,%d,%ld,%ld,%u,%u,%d,%d\n",
               t_s, v_bus, g_safety.out_duty, i_a,
               g_unwrap_gear.rad, g_unwrap_drum.rad, g_unwrap_lever.rad,
               g_last_f1, g_last_f2, g_last_temp_can, g_last_temp_gear,
               raw_i, (long)g_last_hx1, (long)g_last_hx2,
               raw_gear, raw_drum, raw_enc3, (int)g_safety.fault);

        next_tick_us += TICK_PERIOD_US;
        int64_t sleep_us = (int64_t)next_tick_us - (int64_t)esp_timer_get_time();
        if (sleep_us > 1000) vTaskDelay(pdMS_TO_TICKS(sleep_us / 1000));
    }
}
