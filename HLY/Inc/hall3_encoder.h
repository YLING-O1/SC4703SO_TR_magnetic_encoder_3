#ifndef HALL3_ENCODER_H
#define HALL3_ENCODER_H
#include <stdint.h>
#include <stdbool.h>

/* ADC order: U1/PA0, U2/PA1, U4/PA4. All angles below are radians unless named deg. */
typedef enum {
    HALL3_OK = 0, HALL3_BAD_CONFIG, HALL3_UNCALIBRATED,
    HALL3_ADC_RANGE, HALL3_BAD_FIELD, HALL3_BAD_MODEL,
    HALL3_BAD_TIME, HALL3_JUMP, HALL3_TRACK_LOST
} hall3_status_t;

typedef struct {
    /* raw[i] = offset[i] + cosine[i]*cos(theta) + sine[i]*sin(theta). */
    float offset[3], cosine[3], sine[3];
    float zero_rad;                 /* zero in the direction-adjusted magnetic frame */
    float max_mechanical_rpm;       /* physical upper bound, required for unwrap */
    float speed_tau_s;              /* first-order speed filter time constant */
    float angle_noise_rad;          /* allowable angle noise in jump/gap checks */
    float min_radius, max_radius;   /* expected normalized field magnitude */
    float max_residual;             /* normalized three-channel model residual */
    uint16_t magnet_pole_pairs;     /* magnet, NOT motor pole pairs */
    int8_t direction;               /* +1 or -1 */
    bool calibrated;
} hall3_config_t;

typedef struct {
    uint16_t raw[3];
    uint32_t timestamp_us;
    float magnetic_deg;             /* 0..360, repeats per magnetic period */
    float mechanical_deg;           /* NAN if magnet_pole_pairs != 1 */
    int64_t magnetic_turns;         /* signed whole periods, relative startup branch */
    float rpm, rpm_filtered;        /* mechanical shaft speed */
    float radius, residual;
    bool absolute_mechanical_valid;
} hall3_result_t;

typedef struct {
    hall3_config_t cfg;
    float projection[2][3], model_energy;
    float previous_angle, filtered_rpm;
    uint32_t last_us;
    int64_t turns;
    bool ready, have_sample, have_speed, lost;
} hall3_encoder_t;

typedef struct { uint16_t min[3], max[3]; uint32_t count; bool clipped; } hall3_cal_t;

/* Nominal 120-degree geometry only; defaults are explicitly uncalibrated. */
void hall3_default_config(hall3_config_t *cfg);
hall3_status_t hall3_init(hall3_encoder_t *enc, const hall3_config_t *cfg);
void hall3_reset_tracking(hall3_encoder_t *enc);
/* On any error, result and last accepted tracking state remain unchanged (except lost latch). */
hall3_status_t hall3_update(hall3_encoder_t *enc, const uint16_t raw[3],
                          uint32_t timestamp_us, hall3_result_t *result);
hall3_status_t hall3_zero_here(hall3_encoder_t *enc, const uint16_t raw[3]);
double hall3_position_mechanical_turns(const hall3_encoder_t *enc);

/* Rotate through >=1 full mechanical revolution before finish; coverage is user verified. */
void hall3_cal_begin(hall3_cal_t *cal);
void hall3_cal_add(hall3_cal_t *cal, const uint16_t raw[3]);
hall3_status_t hall3_cal_finish(const hall3_cal_t *cal, const float phases_deg[3],
                              hall3_config_t *cfg);
#endif
