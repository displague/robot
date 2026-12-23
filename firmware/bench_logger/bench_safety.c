/*
 * bench_safety.c - Pure C99 safety and drive-limit state machine (docs/53, D-021).
 */
#include "bench_safety.h"

#include <math.h>
#include <stddef.h>

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void trip_fault(bench_safety_state_t *s, bench_fault_t fault) {
    s->fault = fault;
    s->armed = false;
    s->mode = BENCH_MODE_OFF;
    s->out_duty = 0.0f;
    s->motor_enable = false;
    s->ramp_current_a = 0.0f;
}

bench_safety_config_t bench_safety_default_config(void) {
    bench_safety_config_t cfg;
    cfg.max_current_a = 30.0f;
    cfg.cont_current_limit_a = 15.0f;
    cfg.over_15a_limit_us = 2000000ULL;
    cfg.max_can_temp_c = 80.0f;
    cfg.watchdog_timeout_us = 20000ULL;   /* 20 ms (10x 500 Hz tick) */
    cfg.usb_timeout_us = 1500000ULL;     /* 1.5 s without host heartbeat */
    cfg.temp_timeout_us = 3000000ULL;    /* 3.0 s without fresh DS18B20 read */
    cfg.stuck_current_ticks = 250U;      /* 0.5 s at 500 Hz with active duty */
    cfg.ramp_rate_a_per_s = 2.0f;        /* docs/53 T5: 2 A/s */
    return cfg;
}

void bench_safety_init(bench_safety_state_t *s, const bench_safety_config_t *cfg, uint64_t now_us) {
    if (!s) return;
    s->cfg = cfg ? *cfg : bench_safety_default_config();
    s->mode = BENCH_MODE_OFF;
    s->armed = false;
    s->fault = BENCH_FAULT_NONE;
    s->target_duty = 0.0f;
    s->target_current_a = 0.0f;
    s->out_duty = 0.0f;
    s->motor_enable = false;
    s->last_tick_us = now_us;
    s->last_usb_us = now_us;
    s->last_temp_us = now_us;
    s->over_15a_us = 0ULL;
    s->last_raw_i_adc = 0;
    s->same_raw_i_count = 0U;
    s->ramp_current_a = 0.0f;
    s->has_tick = false;
}

void bench_safety_disarm(bench_safety_state_t *s) {
    if (!s) return;
    s->armed = false;
    s->mode = BENCH_MODE_OFF;
    s->target_duty = 0.0f;
    s->target_current_a = 0.0f;
    s->out_duty = 0.0f;
    s->motor_enable = false;
    s->ramp_current_a = 0.0f;
}

bool bench_safety_clear_fault(bench_safety_state_t *s, const bench_sensor_input_t *in) {
    if (!s || !in) return false;
    if (in->estop_asserted || !in->current_valid || !in->temp_valid) {
        return false;
    }
    if (!isfinite(in->i_a) || !isfinite(in->temp_can_c)) {
        return false;
    }
    if (in->temp_can_c >= s->cfg.max_can_temp_c) {
        return false;
    }
    s->fault = BENCH_FAULT_NONE;
    s->over_15a_us = 0ULL;
    s->same_raw_i_count = 0U;
    s->last_tick_us = in->now_us;
    s->last_usb_us = in->now_us;
    s->last_temp_us = in->now_us;
    return true;
}

void bench_safety_set_command(
    bench_safety_state_t *s,
    bench_mode_t mode,
    float target_duty,
    float target_current_a,
    uint64_t now_us
) {
    if (!s) return;
    if (mode == BENCH_MODE_OFF || s->fault != BENCH_FAULT_NONE) {
        bench_safety_disarm(s);
        return;
    }
    s->mode = mode;
    s->target_duty = clampf(target_duty, -1.0f, 1.0f);
    s->target_current_a = clampf(target_current_a, 0.0f, s->cfg.max_current_a);
    s->armed = true;
    s->last_usb_us = now_us;
    if (mode == BENCH_MODE_RAMP) {
        s->ramp_current_a = 0.0f;
    }
}

void bench_safety_step(bench_safety_state_t *s, const bench_sensor_input_t *in) {
    if (!s || !in) return;

    uint64_t dt_us = s->has_tick && in->now_us >= s->last_tick_us ? (in->now_us - s->last_tick_us) : 0ULL;
    s->has_tick = true;
    s->last_tick_us = in->now_us;

    if (in->usb_heartbeat_seen) {
        s->last_usb_us = in->now_us;
    }
    if (in->temp_updated && in->temp_valid && isfinite(in->temp_can_c)) {
        s->last_temp_us = in->now_us;
    }

    /* 1. Hardware E-stop input */
    if (in->estop_asserted) {
        trip_fault(s, BENCH_FAULT_ESTOP);
        return;
    }

    /* 2. Watchdog (missed/stalled control tick) */
    if (s->armed && s->cfg.watchdog_timeout_us > 0ULL && dt_us > s->cfg.watchdog_timeout_us) {
        trip_fault(s, BENCH_FAULT_WATCHDOG);
        return;
    }

    /* 3. Lost USB link while armed */
    if (s->armed && s->cfg.usb_timeout_us > 0ULL && (in->now_us - s->last_usb_us) > s->cfg.usb_timeout_us) {
        trip_fault(s, BENCH_FAULT_USB_LOST);
        return;
    }

    /* 4. Current sensor validity, range, and stuck check */
    if (!in->current_valid || !isfinite(in->i_a) || fabsf(in->i_a) > 60.0f ||
        in->raw_i_adc <= 5 || in->raw_i_adc >= 4090) {
        trip_fault(s, BENCH_FAULT_SENSOR_CURRENT);
        return;
    }
    if (s->armed && fabsf(s->out_duty) >= 0.05f) {
        if (in->raw_i_adc == s->last_raw_i_adc) {
            s->same_raw_i_count++;
            if (s->cfg.stuck_current_ticks > 0U && s->same_raw_i_count >= s->cfg.stuck_current_ticks) {
                trip_fault(s, BENCH_FAULT_SENSOR_CURRENT);
                return;
            }
        } else {
            s->same_raw_i_count = 0U;
        }
    } else {
        s->same_raw_i_count = 0U;
    }
    s->last_raw_i_adc = in->raw_i_adc;

    /* 5. Temperature sensor validity, range (reject DS18B20 -127 C / 85 C POR / out-of-range), and freshness */
    if (!in->temp_valid || !isfinite(in->temp_can_c) ||
        in->temp_can_c < -20.0f || in->temp_can_c > 150.0f) {
        trip_fault(s, BENCH_FAULT_SENSOR_TEMP);
        return;
    }
    if (s->cfg.temp_timeout_us > 0ULL && (in->now_us - s->last_temp_us) > s->cfg.temp_timeout_us) {
        trip_fault(s, BENCH_FAULT_SENSOR_TEMP);
        return;
    }

    /* 6. Thermal stop at 80 C on motor can probe */
    if (in->temp_can_c >= s->cfg.max_can_temp_c) {
        trip_fault(s, BENCH_FAULT_OVER_TEMP);
        return;
    }

    /* 7. Instantaneous current limit */
    float abs_i = fabsf(in->i_a);
    if (abs_i > s->cfg.max_current_a) {
        trip_fault(s, BENCH_FAULT_OVER_CURRENT);
        return;
    }

    /* 8. Hard limit: no more than 2 s above 15 A */
    if (abs_i > s->cfg.cont_current_limit_a) {
        s->over_15a_us += dt_us;
        if (s->over_15a_us > s->cfg.over_15a_limit_us) {
            trip_fault(s, BENCH_FAULT_OVER_15A_2S);
            return;
        }
    } else if (s->over_15a_us > dt_us) {
        s->over_15a_us -= dt_us;
    } else {
        s->over_15a_us = 0ULL;
    }

    /* 9. Safe output generation */
    if (!s->armed || s->fault != BENCH_FAULT_NONE || s->mode == BENCH_MODE_OFF) {
        s->out_duty = 0.0f;
        s->motor_enable = false;
        return;
    }

    s->motor_enable = true;
    if (s->mode == BENCH_MODE_DUTY) {
        s->out_duty = s->target_duty;
    } else if (s->mode == BENCH_MODE_CURRENT_LIMIT) {
        float dir = s->target_duty >= 0.0f ? 1.0f : -1.0f;
        float mag = fabsf(s->target_duty);
        float err = s->target_current_a - abs_i;
        float d_cmd = clampf(mag + 0.02f * err, 0.0f, 1.0f);
        s->target_duty = dir * d_cmd;
        s->out_duty = s->target_duty;
    } else if (s->mode == BENCH_MODE_RAMP) {
        float dt_s = (float)dt_us * 1e-6f;
        s->ramp_current_a = clampf(
            s->ramp_current_a + s->cfg.ramp_rate_a_per_s * dt_s,
            0.0f,
            s->target_current_a
        );
        float dir = s->target_duty >= 0.0f ? 1.0f : -1.0f;
        float err = s->ramp_current_a - abs_i;
        float d_cmd = clampf(fabsf(s->out_duty) + 0.02f * err, 0.0f, 1.0f);
        s->out_duty = dir * d_cmd;
    }
}
