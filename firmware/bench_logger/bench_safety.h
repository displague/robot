/*
 * bench_safety.h - Pure C99 safety and drive-limit state machine (docs/53, D-021).
 *
 * IMPORTANT: A software current/temperature limit does NOT replace the 40 A fuse
 * and hardware latching E-stop in series with the 12 V relay coil.
 * The 1 ms over-current cut-off is a design target until measured on hardware.
 */
#ifndef BENCH_SAFETY_H
#define BENCH_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BENCH_FAULT_NONE = 0,
    BENCH_FAULT_ESTOP = 1,
    BENCH_FAULT_OVER_CURRENT = 2,
    BENCH_FAULT_OVER_15A_2S = 3,
    BENCH_FAULT_OVER_TEMP = 4,
    BENCH_FAULT_WATCHDOG = 5,
    BENCH_FAULT_USB_LOST = 6,
    BENCH_FAULT_SENSOR_CURRENT = 7,
    BENCH_FAULT_SENSOR_TEMP = 8
} bench_fault_t;

typedef enum {
    BENCH_MODE_OFF = 0,
    BENCH_MODE_DUTY = 1,
    BENCH_MODE_CURRENT_LIMIT = 2,
    BENCH_MODE_RAMP = 3
} bench_mode_t;

typedef struct {
    float max_current_a;         /* instantaneous cut-off limit (e.g. 30.0 A) */
    float cont_current_limit_a;  /* D-021 / docs/53: 15.0 A */
    uint64_t over_15a_limit_us;  /* docs/53: 2,000,000 us (2 s) */
    float i2t_limit_a2s;         /* I^2*t budget above 15 A (e.g. 1350 A^2*s) */
    float max_can_temp_c;        /* docs/53: 80.0 C */
    uint64_t watchdog_timeout_us;/* max dt between control ticks */
    uint64_t usb_timeout_us;     /* max time without host heartbeat while armed */
    uint64_t temp_timeout_us;    /* max time without a valid temp update */
    uint32_t stuck_current_ticks;/* consecutive active ticks with frozen/zero current */
    float ramp_rate_a_per_s;     /* T5: 2.0 A/s */
} bench_safety_config_t;

typedef struct {
    uint64_t now_us;
    bool estop_asserted;         /* true when hardware E-stop input is tripped (HIGH/open) */
    bool usb_heartbeat_seen;     /* true on tick when host heartbeat arrived */
    float i_a;                   /* calibrated motor current (A) */
    int32_t raw_i_adc;           /* raw ADC counts for stuck/rail detection */
    bool current_valid;          /* false if ADC read failed / out of rail */
    float temp_can_c;            /* DS18B20 motor can probe (C) */
    bool temp_valid;             /* false if probe missing, CRC fail, or out of range */
    bool temp_updated;           /* true on ticks where a fresh DS18B20 sample arrived */
} bench_sensor_input_t;

typedef struct {
    bench_safety_config_t cfg;
    bench_mode_t mode;
    bool calibrated;             /* false at boot/reset; must be true before arming */
    bool armed;                  /* false at boot and on reset; motor off */
    bench_fault_t fault;
    float target_duty;           /* requested duty ceiling in [-1, 1] */
    float target_current_a;      /* requested current limit or ramp target (A) */
    float out_duty;              /* actual commanded duty in [-1, 1], 0 when unsafe */
    bool motor_enable;           /* hardware EN pin: false at boot/fault/off */
    uint64_t last_tick_us;
    uint64_t last_usb_us;
    uint64_t last_temp_us;
    uint64_t over_15a_us;
    float i2t_a2s;
    int32_t last_raw_i_adc;
    uint32_t same_raw_i_count;
    uint32_t zero_i_count;
    float ramp_current_a;
    bool has_tick;
    bool has_rest_i;
    float last_rest_i_a;
} bench_safety_state_t;

bench_safety_config_t bench_safety_default_config(void);
void bench_safety_init(bench_safety_state_t *s, const bench_safety_config_t *cfg, uint64_t now_us);
void bench_safety_set_calibrated(bench_safety_state_t *s, bool calibrated);
void bench_safety_disarm(bench_safety_state_t *s);
bool bench_safety_clear_fault(bench_safety_state_t *s, const bench_sensor_input_t *in);
bool bench_safety_set_command(
    bench_safety_state_t *s,
    bench_mode_t mode,
    float target_duty,
    float target_current_a,
    uint64_t now_us
);
void bench_safety_step(bench_safety_state_t *s, const bench_sensor_input_t *in);

#ifdef __cplusplus
}
#endif

#endif /* BENCH_SAFETY_H */
