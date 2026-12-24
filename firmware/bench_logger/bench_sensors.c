/*
 * bench_sensors.c - Pure C99 sensor parsing, scaling, unwrapping, command parsing,
 * and CSV formatting for the ESP32-S3 bench logger (host-testable).
 */
#include "bench_sensors.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

bool bench_estop_is_tripped(int gpio_level) {
    /* NC contact wired to GND with pull-up: LOW = closed/OK, HIGH = open/broken/pressed -> STOP. */
    return gpio_level != 0;
}

uint8_t bench_ds18b20_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        uint8_t inbyte = data[i];
        for (int b = 0; b < 8; b++) {
            uint8_t mix = (crc ^ inbyte) & 0x01U;
            crc >>= 1;
            if (mix) crc ^= 0x8CU;
            inbyte >>= 1;
        }
    }
    return crc;
}

bool bench_ds18b20_parse(const uint8_t scratchpad[9], float *out_temp_c) {
    if (!scratchpad || !out_temp_c) return false;
    /* All 0xFF (floating bus) or all 0x00 (shorted bus) has CRC 0x00 != 0xFF, reject both explicitly. */
    bool all_ff = true, all_00 = true;
    for (int i = 0; i < 9; i++) {
        if (scratchpad[i] != 0xFFU) all_ff = false;
        if (scratchpad[i] != 0x00U) all_00 = false;
    }
    if (all_ff || all_00) return false;
    if (bench_ds18b20_crc8(scratchpad, 8) != scratchpad[8]) return false;
    int16_t raw = (int16_t)(((uint16_t)scratchpad[1] << 8) | scratchpad[0]);
    float t_c = (float)raw / 16.0f;
    if (!isfinite(t_c) || t_c < -20.0f || t_c > 150.0f) return false;
    *out_temp_c = t_c;
    return true;
}

double bench_unwrap_i2c12(bench_unwrap_t *u, uint16_t raw12) {
    raw12 &= 0x0FFFU;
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

double bench_unwrap_analog(bench_unwrap_t *u, int32_t raw_adc, float adc_min, float adc_max) {
    float span = adc_max - adc_min;
    if (span <= 10.0f) span = 4095.0f;
    float norm = ((float)raw_adc - adc_min) / span;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    uint16_t scaled12 = (uint16_t)(norm * 4095.0f + 0.5f);
    return bench_unwrap_i2c12(u, scaled12);
}

static bool parse_strict_float(const char *s, float *out, const char **next_out) {
    while (*s && isspace((unsigned char)*s)) s++;
    if (!*s) return false;
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || !isfinite(v)) return false;
    *out = v;
    if (next_out) {
        *next_out = end;
    } else {
        while (*end && isspace((unsigned char)*end)) end++;
        if (*end != '\0') return false;
    }
    return true;
}

static bool at_end(const char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    return *s == '\0';
}

void bench_expire_slow_snapshot(bench_slow_snapshot_t *snap, uint64_t now_us, int hx_rate_sps) {
    if (!snap) return;
    const uint64_t temp_timeout_us = 3000000ULL;
    const uint64_t hx_timeout_us = (hx_rate_sps >= 80) ? 50000ULL : 400000ULL;
    if (snap->temp_can_valid && now_us >= snap->temp_can_us && (now_us - snap->temp_can_us) > temp_timeout_us) {
        snap->temp_can_valid = false;
    }
    if (snap->temp_gear_valid && now_us >= snap->temp_gear_us && (now_us - snap->temp_gear_us) > temp_timeout_us) {
        snap->temp_gear_valid = false;
    }
    if (snap->f1_valid && now_us >= snap->f1_us && (now_us - snap->f1_us) > hx_timeout_us) {
        snap->f1_valid = false;
    }
    if (snap->f2_valid && now_us >= snap->f2_us && (now_us - snap->f2_us) > hx_timeout_us) {
        snap->f2_valid = false;
    }
}

static void set_reply(char *reply, size_t reply_sz, const char *msg) {
    if (reply && reply_sz > 0) {
        snprintf(reply, reply_sz, "%s\n", msg);
    }
}

bool bench_parse_and_apply_command(
    const char *line,
    bench_safety_state_t *s,
    bench_cal_t *cal,
    uint64_t now_us,
    bool *out_hb_seen,
    int *out_hx_rate_sps,
    char *reply,
    size_t reply_sz
) {
    if (reply && reply_sz > 0) reply[0] = '\0';
    if (!line || !s) return false;
    if (strcmp(line, "HB") == 0) {
        if (out_hb_seen) *out_hb_seen = true;
        return true;
    }
    if (strcmp(line, "STOP") == 0) {
        bench_safety_disarm(s);
        set_reply(reply, reply_sz, "# OK STOP");
        return true;
    }
    if (strncmp(line, "DUTY ", 5) == 0) {
        float d = 0.0f;
        if (!parse_strict_float(line + 5, &d, NULL) || fabsf(d) > 1.0f) {
            set_reply(reply, reply_sz, "# ERR DUTY invalid-arg");
            return false;
        }
        bool ok = bench_safety_set_command(s, BENCH_MODE_DUTY, d, s->cfg.max_current_a, now_us);
        set_reply(reply, reply_sz, ok ? "# OK DUTY" : (!s->calibrated ? "# ERR DUTY uncalibrated" : (s->rest_zero_ticks < 100U ? "# ERR DUTY not-at-rest" : "# ERR DUTY faulted")));
        return ok;
    }
    if (strncmp(line, "ILIM ", 5) == 0) {
        float d = 0.0f, ilim = 0.0f;
        const char *p = line + 5;
        if (!parse_strict_float(p, &d, &p) || !parse_strict_float(p, &ilim, &p) || !at_end(p) || fabsf(d) > 1.0f || ilim <= 0.0f) {
            set_reply(reply, reply_sz, "# ERR ILIM invalid-arg");
            return false;
        }
        bool ok = bench_safety_set_command(s, BENCH_MODE_CURRENT_LIMIT, d, ilim, now_us);
        set_reply(reply, reply_sz, ok ? "# OK ILIM" : (!s->calibrated ? "# ERR ILIM uncalibrated" : (s->rest_zero_ticks < 100U ? "# ERR ILIM not-at-rest" : "# ERR ILIM faulted")));
        return ok;
    }
    if (strncmp(line, "RAMP ", 5) == 0) {
        float target_i = 0.0f;
        if (!parse_strict_float(line + 5, &target_i, NULL) || target_i <= 0.0f) {
            set_reply(reply, reply_sz, "# ERR RAMP invalid-arg");
            return false;
        }
        bool ok = bench_safety_set_command(s, BENCH_MODE_RAMP, 1.0f, target_i, now_us);
        set_reply(reply, reply_sz, ok ? "# OK RAMP" : (!s->calibrated ? "# ERR RAMP uncalibrated" : (s->rest_zero_ticks < 100U ? "# ERR RAMP not-at-rest" : "# ERR RAMP faulted")));
        return ok;
    }
    if (strncmp(line, "RATE ", 5) == 0) {
        float sps = 0.0f;
        if (!parse_strict_float(line + 5, &sps, NULL)) {
            set_reply(reply, reply_sz, "# ERR RATE invalid-arg");
            return false;
        }
        if (out_hx_rate_sps) *out_hx_rate_sps = (sps >= 80.0f) ? 80 : 10;
        set_reply(reply, reply_sz, "# OK RATE");
        return true;
    }
    if (strncmp(line, "CAL ", 4) == 0 && cal) {
        if (s->armed) {
            set_reply(reply, reply_sz, "# ERR CAL armed");
            return false;
        }
        float vals[9];
        const char *p = line + 4;
        for (int i = 0; i < 9; i++) {
            if (!parse_strict_float(p, &vals[i], &p)) {
                set_reply(reply, reply_sz, "# ERR CAL invalid-arg");
                return false;
            }
        }
        if (!at_end(p)) {
            set_reply(reply, reply_sz, "# ERR CAL trailing-arg");
            return false;
        }
        /* ACS758-50B (5V, 40 mV/A, 2.5V zero) * 0.66 divider -> 3.3V/4095 ADC:
         * zero ~ 2048 +-25% [1536, 2560]; scale ~ 0.0305 A/count +-25% [0.023, 0.038]. */
        if (vals[0] < 1536.0f || vals[0] > 2560.0f ||
            vals[1] < 0.023f || vals[1] > 0.038f ||
            vals[2] < 0.001f || vals[2] > 0.050f ||
            vals[4] < 1e-5f || vals[4] > 1.0f ||
            vals[6] < 1e-5f || vals[6] > 1.0f ||
            vals[7] < 0.0f || vals[8] > 4095.0f || (vals[8] - vals[7]) < 500.0f) {
            set_reply(reply, reply_sz, "# ERR CAL out-of-range");
            return false;
        }
        cal->acs_zero_adc = vals[0];
        cal->acs_a_per_count = vals[1];
        cal->vbus_v_per_count = vals[2];
        cal->hx1_offset = vals[3];
        cal->hx1_n_per_count = vals[4];
        cal->hx2_offset = vals[5];
        cal->hx2_n_per_count = vals[6];
        cal->analog_adc_min = vals[7];
        cal->analog_adc_max = vals[8];
        bench_safety_set_calibrated(s, true);
        set_reply(reply, reply_sz, "# OK CAL");
        return true;
    }
    set_reply(reply, reply_sz, "# ERR unknown-cmd");
    return false;
}

int bench_format_csv_row(char *buf, size_t buf_sz, const bench_log_row_t *r) {
    char vbus[24] = "", cur[24] = "", gear[24] = "", drum[24] = "", lever[24] = "";
    char f1[24] = "", f2[24] = "", tcan[24] = "", tgear[24] = "";
    if (r->vbus_valid) snprintf(vbus, sizeof(vbus), "%.3f", r->v_bus_v);
    if (r->i_valid) snprintf(cur, sizeof(cur), "%.3f", r->i_a);
    if (r->gear_valid) snprintf(gear, sizeof(gear), "%.5f", r->enc_gear_rad);
    if (r->drum_valid) snprintf(drum, sizeof(drum), "%.5f", r->enc_drum_rad);
    if (r->lever_valid) snprintf(lever, sizeof(lever), "%.5f", r->enc_lever_rad);
    if (r->f1_valid) snprintf(f1, sizeof(f1), "%.3f", r->f1_n);
    if (r->f2_valid) snprintf(f2, sizeof(f2), "%.3f", r->f2_n);
    if (r->temp_can_valid) snprintf(tcan, sizeof(tcan), "%.2f", r->temp_can_c);
    if (r->temp_gear_valid) snprintf(tgear, sizeof(tgear), "%.2f", r->temp_gear_c);

    return snprintf(
        buf,
        buf_sz,
        "%.4f,%s,%.4f,%s,,%s,%s,%s,%s,%s,%s,%s,%ld,%ld,%ld,%u,%u,%ld,%d\n",
        r->t_s,
        vbus,
        r->duty,
        cur,
        gear,
        drum,
        lever,
        f1,
        f2,
        tcan,
        tgear,
        (long)r->raw_i_adc,
        (long)r->raw_hx1,
        (long)r->raw_hx2,
        (unsigned)r->raw_enc_gear,
        (unsigned)r->raw_enc_drum,
        (long)r->raw_enc_lever,
        (int)r->fault
    );
}
