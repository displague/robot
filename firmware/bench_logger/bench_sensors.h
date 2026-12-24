/*
 * bench_sensors.h - Pure C99 sensor parsing, scaling, unwrapping, command parsing,
 * and CSV formatting for the ESP32-S3 bench logger (host-testable).
 */
#ifndef BENCH_SENSORS_H
#define BENCH_SENSORS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bench_safety.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float acs_zero_adc;
    float acs_a_per_count;
    float vbus_v_per_count;
    float hx1_offset;
    float hx1_n_per_count;
    float hx2_offset;
    float hx2_n_per_count;
    float analog_adc_min;
    float analog_adc_max;
} bench_cal_t;

typedef struct {
    bool initialized;
    uint16_t last_raw;
    int32_t turns;
    double rad;
} bench_unwrap_t;

typedef struct {
    double t_s;
    float v_bus_v;
    bool vbus_valid;
    float duty;
    float i_a;
    bool i_valid;
    double enc_gear_rad;
    bool gear_valid;
    double enc_drum_rad;
    bool drum_valid;
    double enc_lever_rad;
    bool lever_valid;
    float f1_n;
    bool f1_valid;
    float f2_n;
    bool f2_valid;
    float temp_can_c;
    bool temp_can_valid;
    float temp_gear_c;
    bool temp_gear_valid;
    int32_t raw_i_adc;
    int32_t raw_hx1;
    int32_t raw_hx2;
    uint16_t raw_enc_gear;
    uint16_t raw_enc_drum;
    int32_t raw_enc_lever;
    bench_fault_t fault;
} bench_log_row_t;

/* E-stop input: NC contact to GND with pull-up -> LOW (0) = OK, HIGH (1) = STOP. */
bool bench_estop_is_tripped(int gpio_level);

/* DS18B20 9-byte scratchpad CRC-8 (poly 0x31 reflected = 0x8C) and temperature decode. */
uint8_t bench_ds18b20_crc8(const uint8_t *data, size_t len);
bool bench_ds18b20_parse(const uint8_t scratchpad[9], float *out_temp_c);

/* AS5600 12-bit I2C unwrap and calibrated analog ADC unwrap. */
double bench_unwrap_i2c12(bench_unwrap_t *u, uint16_t raw12);
double bench_unwrap_analog(bench_unwrap_t *u, int32_t raw_adc, float adc_min, float adc_max);

typedef struct {
    double enc_gear_rad;
    bool gear_valid;
    uint16_t raw_enc_gear;
    double enc_drum_rad;
    bool drum_valid;
    uint16_t raw_enc_drum;
    int32_t raw_hx1;
    float f1_n;
    bool f1_valid;
    uint64_t f1_us;
    int32_t raw_hx2;
    float f2_n;
    bool f2_valid;
    uint64_t f2_us;
    float temp_can_c;
    bool temp_can_valid;
    uint64_t temp_can_us;
    float temp_gear_c;
    bool temp_gear_valid;
    uint64_t temp_gear_us;
} bench_slow_snapshot_t;

/* Expire stale temperature (> 3 s) and load-cell (> 4 sample periods) readings. */
void bench_expire_slow_snapshot(bench_slow_snapshot_t *snap, uint64_t now_us, int hx_rate_sps);

/* Command parser: rejects non-finite numbers and malformed trailing text; optionally formats # OK / # ERR reply. */
bool bench_parse_and_apply_command(
    const char *line,
    bench_safety_state_t *s,
    bench_cal_t *cal,
    uint64_t now_us,
    bool *out_hb_seen,
    int *out_hx_rate_sps,
    char *reply,
    size_t reply_sz
);

/* Format a docs/53 CSV row; invalid channels produce empty cells. */
int bench_format_csv_row(char *buf, size_t buf_sz, const bench_log_row_t *r);

#ifdef __cplusplus
}
#endif

#endif /* BENCH_SENSORS_H */
