/*
 * bench_logger.c - ESP32-S3-DevKitC-1 N16R8 bench logger and drive firmware (docs/53, D-021).
 *
 * Core 1: 1 kHz high-priority control/safety task (ADC1 current/Vbus/analog enc, E-stop, bench_safety_step).
 * Core 0: slow sensor task (I2C AS5600, HX711, DS18B20 1-Wire) + low-priority USB CSV log_task.
 * Independent 1 kHz hardware gptimer ISR cuts PIN_MOTOR_EN if Core 1 control_task stalls (> 5 ms).
 * Task watchdog configured with CONFIG_ESP_TASK_WDT_PANIC=y to reset the chip on hang.
 *
 * IMPORTANT:
 * - A software current/temperature limit does NOT replace the 40 A fuse and hardware latching E-stop.
 * - With a 1 kHz (1 ms period) software loop, worst-case cut-off is > 1 ms (~1.06 ms + driver turn-off);
 *   1 ms is a design target and is NOT met by a 1 kHz software loop alone.
 */
#include <fcntl.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "bench_safety.h"
#include "bench_sensors.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_rom_sys.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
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
#define PIN_ESTOP_IN       GPIO_NUM_10    /* NC contact to GND with pull-up: LOW = OK, HIGH = STOP */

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

static bench_cal_t g_cal = {
    .acs_zero_adc = 2048.0f,
    .acs_a_per_count = 0.0305f,
    .vbus_v_per_count = 0.0044f,
    .hx1_offset = 0.0f,
    .hx1_n_per_count = 0.001f,
    .hx2_offset = 0.0f,
    .hx2_n_per_count = 0.001f,
    .analog_adc_min = 410.0f,
    .analog_adc_max = 3685.0f,
};

static bench_safety_state_t g_safety;
static adc_oneshot_unit_handle_t g_adc1;
static QueueHandle_t g_log_queue;
static QueueHandle_t g_reply_queue;
static volatile int g_hx_rate_sps = 80;
static portMUX_TYPE g_ow_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE g_snap_mux = portMUX_INITIALIZER_UNLOCKED;
static bench_slow_snapshot_t g_snap;

/* 32-bit atomic tick counters for the hardware timer guard */
static volatile uint32_t g_control_ticks = 0;
static volatile uint32_t g_guard_last_ticks = 0;
static volatile uint32_t g_guard_missed_ms = 0;
static volatile bool g_guard_armed = false;
static volatile bool g_hw_watchdog_tripped = false;

static bench_unwrap_t g_unwrap_gear, g_unwrap_drum, g_unwrap_lever;

/* ------------------------------------------------------------------ 1-Wire DS18B20 driver (Core 0) */

static bool ow_reset(gpio_num_t pin) {
    gpio_set_direction(pin, GPIO_MODE_OUTPUT_OD);
    gpio_set_level(pin, 0);
    esp_rom_delay_us(480);
    portENTER_CRITICAL(&g_ow_mux);
    gpio_set_level(pin, 1);
    esp_rom_delay_us(70);
    int presence = gpio_get_level(pin);
    portEXIT_CRITICAL(&g_ow_mux);
    esp_rom_delay_us(410);
    return presence == 0;
}

static void ow_write_byte(gpio_num_t pin, uint8_t b) {
    for (int i = 0; i < 8; i++) {
        portENTER_CRITICAL(&g_ow_mux);
        gpio_set_level(pin, 0);
        if (b & 1U) {
            esp_rom_delay_us(6);
            gpio_set_level(pin, 1);
            portEXIT_CRITICAL(&g_ow_mux);
            esp_rom_delay_us(64);
        } else {
            esp_rom_delay_us(60);
            gpio_set_level(pin, 1);
            portEXIT_CRITICAL(&g_ow_mux);
            esp_rom_delay_us(10);
        }
        b >>= 1;
    }
}

static uint8_t ow_read_byte(gpio_num_t pin) {
    uint8_t b = 0;
    for (int i = 0; i < 8; i++) {
        portENTER_CRITICAL(&g_ow_mux);
        gpio_set_level(pin, 0);
        esp_rom_delay_us(3);
        gpio_set_level(pin, 1);
        esp_rom_delay_us(10);
        int bit = gpio_get_level(pin);
        portEXIT_CRITICAL(&g_ow_mux);
        esp_rom_delay_us(53);
        if (bit) b |= (uint8_t)(1U << i);
    }
    return b;
}

static void ds18b20_start_convert(gpio_num_t pin) {
    if (!ow_reset(pin)) return;
    ow_write_byte(pin, 0xCC);
    ow_write_byte(pin, 0x44);
}

static bool ds18b20_read_temp(gpio_num_t pin, float *out_c) {
    if (!ow_reset(pin)) return false;
    ow_write_byte(pin, 0xCC);
    ow_write_byte(pin, 0xBE);
    uint8_t sp[9];
    for (int i = 0; i < 9; i++) sp[i] = ow_read_byte(pin);
    return bench_ds18b20_parse(sp, out_c);
}

/* ------------------------------------------------------------------ I2C & HX711 (Core 0) */

static bool read_as5600_i2c(i2c_port_t port, uint16_t *out_raw) {
    uint8_t reg = AS5600_RAW_ANGLE;
    uint8_t buf[2] = {0, 0};
    if (i2c_master_write_read_device(port, AS5600_ADDR, &reg, 1, buf, 2, pdMS_TO_TICKS(1)) != ESP_OK) {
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
    gpio_set_level(sck, 1);
    esp_rom_delay_us(1);
    gpio_set_level(sck, 0);
    if (val & 0x800000) val |= ~0xFFFFFF;
    *out_raw = val;
    return true;
}

static void sensor_task(void *arg) {
    (void)arg;
    ds18b20_start_convert(PIN_TEMP_CAN_DQ);
    ds18b20_start_convert(PIN_TEMP_GEAR_DQ);
    uint64_t last_temp_us = (uint64_t)esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2)); /* 500 Hz slow-bus polling on Core 0 */
        uint64_t now_us = (uint64_t)esp_timer_get_time();

        uint16_t raw_gear = 0, raw_drum = 0;
        bool gear_ok = read_as5600_i2c(I2C_NUM_0, &raw_gear);
        bool drum_ok = read_as5600_i2c(I2C_NUM_1, &raw_drum);
        double gear_rad = gear_ok ? bench_unwrap_i2c12(&g_unwrap_gear, raw_gear) : 0.0;
        double drum_rad = drum_ok ? bench_unwrap_i2c12(&g_unwrap_drum, raw_drum) : 0.0;

        int32_t hx1 = 0, hx2 = 0;
        bool hx1_ok = read_hx711_nonblocking(PIN_HX1_DOUT, PIN_HX1_SCK, &hx1);
        bool hx2_ok = read_hx711_nonblocking(PIN_HX2_DOUT, PIN_HX2_SCK, &hx2);

        float tc = NAN, tg = NAN;
        bool tc_new = false, tg_new = false;
        if (now_us - last_temp_us >= 1000000ULL) {
            tc_new = ds18b20_read_temp(PIN_TEMP_CAN_DQ, &tc);
            tg_new = ds18b20_read_temp(PIN_TEMP_GEAR_DQ, &tg);
            ds18b20_start_convert(PIN_TEMP_CAN_DQ);
            ds18b20_start_convert(PIN_TEMP_GEAR_DQ);
            last_temp_us = now_us;
        }

        portENTER_CRITICAL(&g_snap_mux);
        g_snap.gear_valid = gear_ok;
        if (gear_ok) {
            g_snap.raw_enc_gear = raw_gear;
            g_snap.enc_gear_rad = gear_rad;
        }
        g_snap.drum_valid = drum_ok;
        if (drum_ok) {
            g_snap.raw_enc_drum = raw_drum;
            g_snap.enc_drum_rad = drum_rad;
        }
        if (hx1_ok) {
            g_snap.raw_hx1 = hx1;
            g_snap.f1_n = ((float)hx1 - g_cal.hx1_offset) * g_cal.hx1_n_per_count;
            g_snap.f1_valid = true;
            g_snap.f1_us = now_us;
        }
        if (hx2_ok) {
            g_snap.raw_hx2 = hx2;
            g_snap.f2_n = ((float)hx2 - g_cal.hx2_offset) * g_cal.hx2_n_per_count;
            g_snap.f2_valid = true;
            g_snap.f2_us = now_us;
        }
        if (tc_new) {
            g_snap.temp_can_c = tc;
            g_snap.temp_can_valid = true;
            g_snap.temp_can_us = now_us;
        }
        if (tg_new) {
            g_snap.temp_gear_c = tg;
            g_snap.temp_gear_valid = true;
            g_snap.temp_gear_us = now_us;
        }
        portEXIT_CRITICAL(&g_snap_mux);
    }
}

static void apply_motor_output(bool enable, float duty) {
    if (!enable || g_hw_watchdog_tripped || !isfinite(duty) || fabsf(duty) < 1e-4f) {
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

/* ------------------------------------------------------------------ Independent hardware timer ISR */

static bool IRAM_ATTR hw_guard_isr(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx) {
    (void)timer;
    (void)edata;
    (void)user_ctx;
    if (!g_guard_armed) {
        return false;
    }
    uint32_t ticks = g_control_ticks;
    if (ticks == g_guard_last_ticks) {
        g_guard_missed_ms++;
        if (g_guard_missed_ms > 5U) {
            g_hw_watchdog_tripped = true;
            gpio_set_level(PIN_MOTOR_EN, 0);
        }
    } else {
        g_guard_last_ticks = ticks;
        g_guard_missed_ms = 0U;
    }
    return false;
}

static void log_task(void *arg) {
    (void)arg;
    printf("t_s,v_bus_v,duty,i_a,enc_motor_rad,enc_gear_rad,enc_drum_rad,enc_lever_rad,"
           "f1_n,f2_n,temp_can_c,temp_gear_c,raw_i_adc,raw_hx1,raw_hx2,raw_enc_gear,raw_enc_drum,raw_enc_lever,fault_code\n");
    bench_log_row_t row;
    char line[320];
    char reply[64];
    while (1) {
        while (xQueueReceive(g_reply_queue, reply, 0) == pdTRUE) {
            fputs(reply, stdout);
        }
        if (xQueueReceive(g_log_queue, &row, pdMS_TO_TICKS(10)) == pdTRUE) {
            int n = bench_format_csv_row(line, sizeof(line), &row);
            if (n > 0) fwrite(line, 1, (size_t)n, stdout);
        }
    }
}

static void control_task(void *arg) {
    (void)arg;
    esp_task_wdt_add(NULL);
    uint64_t t0_us = (uint64_t)esp_timer_get_time();

    bench_safety_config_t scfg = bench_safety_default_config();
    bench_safety_init(&g_safety, &scfg, t0_us);

    char cmd_buf[160];
    size_t cmd_len = 0;
    uint32_t tick_count = 0;
    uint64_t last_seen_temp_us = 0ULL;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1)); /* 1 kHz */
        esp_task_wdt_reset();
        uint64_t now_us = (uint64_t)esp_timer_get_time();
        tick_count++;
        g_control_ticks = tick_count;

        bool hb_seen = false;
        char c;
        while (read(STDIN_FILENO, &c, 1) == 1) {
            if (c == '\n' || c == '\r') {
                if (cmd_len > 0) {
                    cmd_buf[cmd_len] = '\0';
                    int hx_sps = 0;
                    char reply[64] = "";
                    bench_parse_and_apply_command(cmd_buf, &g_safety, &g_cal, now_us, &hb_seen, &hx_sps, reply, sizeof(reply));
                    if (reply[0] != '\0') xQueueSend(g_reply_queue, reply, 0);
                    if (hx_sps > 0) {
                        g_hx_rate_sps = (hx_sps >= 80) ? 80 : 10;
                        gpio_set_level(PIN_HX_RATE, g_hx_rate_sps >= 80 ? 1 : 0);
                    }
                    cmd_len = 0;
                }
            } else if (cmd_len + 1 < sizeof(cmd_buf)) {
                cmd_buf[cmd_len++] = c;
            }
        }

        int raw_i = 0, raw_vbus = 0, raw_enc3 = 0;
        bool i_ok = (adc_oneshot_read(g_adc1, PIN_ADC_CURRENT, &raw_i) == ESP_OK);
        bool v_ok = (adc_oneshot_read(g_adc1, PIN_ADC_VBUS, &raw_vbus) == ESP_OK);
        bool e3_ok = (adc_oneshot_read(g_adc1, PIN_ADC_ENC3_AN, &raw_enc3) == ESP_OK);
        float i_a = ((float)raw_i - g_cal.acs_zero_adc) * g_cal.acs_a_per_count;
        float v_bus = (float)raw_vbus * g_cal.vbus_v_per_count;

        bench_slow_snapshot_t snap;
        portENTER_CRITICAL(&g_snap_mux);
        snap = g_snap;
        portEXIT_CRITICAL(&g_snap_mux);
        bench_expire_slow_snapshot(&snap, now_us, g_hx_rate_sps);

        bool temp_updated = (snap.temp_can_valid && snap.temp_can_us != last_seen_temp_us);
        if (temp_updated) {
            last_seen_temp_us = snap.temp_can_us;
        }

        bench_sensor_input_t sin = {
            .now_us = now_us,
            .estop_asserted = bench_estop_is_tripped(gpio_get_level(PIN_ESTOP_IN)),
            .usb_heartbeat_seen = hb_seen,
            .i_a = i_a,
            .raw_i_adc = raw_i,
            .current_valid = i_ok,
            .temp_can_c = snap.temp_can_c,
            .temp_valid = snap.temp_can_valid,
            .temp_updated = temp_updated,
        };
        bench_safety_step(&g_safety, &sin);
        apply_motor_output(g_safety.motor_enable, g_safety.out_duty);

        if (!g_guard_armed) {
            g_guard_last_ticks = tick_count;
            g_guard_armed = true;
        }

        if ((tick_count & 1U) == 0U) {
            if (e3_ok) bench_unwrap_analog(&g_unwrap_lever, raw_enc3, g_cal.analog_adc_min, g_cal.analog_adc_max);
            bench_log_row_t row = {
                .t_s = (double)(now_us - t0_us) * 1e-6,
                .v_bus_v = v_bus,
                .vbus_valid = v_ok,
                .duty = g_safety.out_duty,
                .i_a = i_a,
                .i_valid = i_ok,
                .enc_gear_rad = snap.enc_gear_rad,
                .gear_valid = snap.gear_valid,
                .enc_drum_rad = snap.enc_drum_rad,
                .drum_valid = snap.drum_valid,
                .enc_lever_rad = g_unwrap_lever.rad,
                .lever_valid = e3_ok,
                .f1_n = snap.f1_n,
                .f1_valid = snap.f1_valid,
                .f2_n = snap.f2_n,
                .f2_valid = snap.f2_valid,
                .temp_can_c = snap.temp_can_c,
                .temp_can_valid = snap.temp_can_valid,
                .temp_gear_c = snap.temp_gear_c,
                .temp_gear_valid = snap.temp_gear_valid,
                .raw_i_adc = raw_i,
                .raw_hx1 = snap.raw_hx1,
                .raw_hx2 = snap.raw_hx2,
                .raw_enc_gear = snap.raw_enc_gear,
                .raw_enc_drum = snap.raw_enc_drum,
                .raw_enc_lever = raw_enc3,
                .fault = g_safety.fault,
            };
            xQueueSend(g_log_queue, &row, 0);
        }
    }
}

void app_main(void) {
    gpio_set_level(PIN_MOTOR_EN, 0);
    gpio_set_direction(PIN_MOTOR_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_ESTOP_IN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_ESTOP_IN, GPIO_PULLUP_ONLY);
    gpio_set_direction(PIN_HX_RATE, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_HX_RATE, 1);

    gpio_set_pull_mode(PIN_TEMP_CAN_DQ, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(PIN_TEMP_GEAR_DQ, GPIO_PULLUP_ONLY);

    fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL, 0) | O_NONBLOCK);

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

    g_log_queue = xQueueCreate(64, sizeof(bench_log_row_t));
    g_reply_queue = xQueueCreate(16, 64);

    gptimer_handle_t gpt = NULL;
    gptimer_config_t gt_cfg = {.clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 1000000};
    gptimer_new_timer(&gt_cfg, &gpt);
    gptimer_event_callbacks_t cbs = {.on_alarm = hw_guard_isr};
    gptimer_register_event_callbacks(gpt, &cbs, NULL);
    gptimer_alarm_config_t al = {.alarm_count = 1000, .reload_count = 0, .flags.auto_reload_on_alarm = true};
    gptimer_set_alarm_action(gpt, &al);
    gptimer_enable(gpt);
    gptimer_start(gpt);

    xTaskCreatePinnedToCore(sensor_task, "bench_sens", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(log_task, "bench_log", 4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(control_task, "bench_ctrl", 4096, NULL, 10, NULL, 1);
}
