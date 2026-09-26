#include "hall3_encoder.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <limits.h>
#define PI_F 3.14159265358979323846f
#define TWO_PI_F (2.0f * PI_F)

static float wrap(float a)
{
    a = fmodf(a, TWO_PI_F);
    return a < 0.0f ? a + TWO_PI_F : a;
}

void hall3_default_config(hall3_config_t *c)
{
    static const float co[3] = {1.0f, -0.5f, -0.5f};
    static const float si[3] = {0.0f, 0.8660254038f, -0.8660254038f};
    unsigned i;
    if (!c) return;
    memset(c, 0, sizeof(*c));
    for (i = 0; i < 3; ++i) {
        c->offset[i] = 2047.5f;
        c->cosine[i] = 1000.0f * co[i];
        c->sine[i] = 1000.0f * si[i];
    }
    c->direction = 1;
    c->magnet_pole_pairs = 1;
    c->max_mechanical_rpm = 6000.0f;
    c->speed_tau_s = 0.02f;
    c->angle_noise_rad = 0.03f;
    c->min_radius = 0.30f;
    c->max_radius = 1.70f;
    c->max_residual = 0.15f;
    c->calibrated = false;
}

hall3_status_t hall3_init(hall3_encoder_t *e, const hall3_config_t *c)
{
    hall3_encoder_t n;
    float cc = 0, ss = 0, cs = 0, det;
    unsigned i;
    if (!e || !c) return HALL3_BAD_CONFIG;
    if ((c->direction != 1 && c->direction != -1) || c->magnet_pole_pairs == 0 ||
        !isfinite(c->max_mechanical_rpm) || c->max_mechanical_rpm <= 0 ||
        !isfinite(c->speed_tau_s) || c->speed_tau_s < 0 ||
        !isfinite(c->zero_rad) || fabsf(c->zero_rad) > TWO_PI_F ||
        !isfinite(c->angle_noise_rad) || c->angle_noise_rad < 0 || c->angle_noise_rad >= 1 ||
        !isfinite(c->min_radius) || c->min_radius <= 0 ||
        !isfinite(c->max_radius) || c->max_radius <= c->min_radius || c->max_radius > 10 ||
        !isfinite(c->max_residual) || c->max_residual <= 0 || c->max_residual > 1)
        return HALL3_BAD_CONFIG;
    for (i = 0; i < 3; ++i) {
        float a = c->cosine[i], b = c->sine[i];
        if (!isfinite(c->offset[i]) || c->offset[i] < 0 || c->offset[i] > 4095 ||
            !isfinite(a) || !isfinite(b) || fabsf(a) > 4095 || fabsf(b) > 4095 ||
            a*a+b*b < 32.0f*32.0f) return HALL3_BAD_CONFIG;
        cc += a*a; ss += b*b; cs += a*b;
    }
    det = cc*ss - cs*cs;
    /* Reject collinear / severely ill-conditioned sensor signals. */
    if (det <= 0.001f*(cc+ss)*(cc+ss)) return HALL3_BAD_CONFIG;
    memset(&n, 0, sizeof(n));
    n.cfg = *c;
    n.model_energy = cc+ss;
    for (i = 0; i < 3; ++i) {
        n.projection[0][i] = (ss*c->cosine[i]-cs*c->sine[i])/det;
        n.projection[1][i] = (cc*c->sine[i]-cs*c->cosine[i])/det;
    }
    n.ready = true;
    *e = n;
    return HALL3_OK;
}

void hall3_reset_tracking(hall3_encoder_t *e)
{
    if (!e) return;
    e->have_sample = e->have_speed = e->lost = false;
    e->turns = 0;
    e->filtered_rpm = 0;
}

static hall3_status_t decode(const hall3_encoder_t *e, const uint16_t raw[3],
                            float *angle, float *radius, float *residual)
{
    float u[3], x = 0, y = 0, er = 0, r2;
    unsigned i;
    if (!e || !raw || !e->ready) return HALL3_BAD_CONFIG;
    if (!e->cfg.calibrated) return HALL3_UNCALIBRATED;
    for (i = 0; i < 3; ++i) {
        if (raw[i] <= 8 || raw[i] >= 4087) return HALL3_ADC_RANGE;
        u[i] = (float)raw[i] - e->cfg.offset[i];
        x += e->projection[0][i]*u[i];
        y += e->projection[1][i]*u[i];
    }
    r2 = x*x+y*y;
    if (r2 < e->cfg.min_radius*e->cfg.min_radius ||
        r2 > e->cfg.max_radius*e->cfg.max_radius) return HALL3_BAD_FIELD;
    for (i = 0; i < 3; ++i) {
        float r = u[i] - e->cfg.cosine[i]*x - e->cfg.sine[i]*y;
        er += r*r;
    }
    er /= e->model_energy;
    if (er > e->cfg.max_residual*e->cfg.max_residual) return HALL3_BAD_MODEL;
    *angle = wrap((float)e->cfg.direction*atan2f(y,x) - e->cfg.zero_rad);
    *radius = sqrtf(r2);
    *residual = sqrtf(er);
    return HALL3_OK;
}

hall3_status_t hall3_update(hall3_encoder_t *e, const uint16_t raw[3], uint32_t t,
                          hall3_result_t *out)
{
    hall3_result_t n;
    hall3_status_t s;
    float a, radius, residual, rpm = 0, filtered = 0;
    int64_t turns;
    if (!e || !out || !e->ready) return HALL3_BAD_CONFIG;
    if (e->lost) return HALL3_TRACK_LOST;
    s = decode(e, raw, &a, &radius, &residual);
    if (s != HALL3_OK) return s;
    turns = e->turns;
    if (e->have_sample) {
        uint32_t dt = t-e->last_us; /* unsigned subtraction handles timer wrap */
        float d = a-e->previous_angle;
        float bound = e->cfg.max_mechanical_rpm*(float)e->cfg.magnet_pole_pairs *
                      ((float)dt / 60000000.0f)*TWO_PI_F + e->cfg.angle_noise_rad;
        if (dt == 0) return HALL3_BAD_TIME;
        if (dt >= 0x80000000UL || bound >= PI_F) {
            e->lost = true;
            return HALL3_TRACK_LOST;
        }
        if (d > PI_F) {
            d -= TWO_PI_F;
            if (turns == INT64_MIN) { e->lost=true; return HALL3_TRACK_LOST; }
            --turns;
        } else if (d < -PI_F) {
            d += TWO_PI_F;
            if (turns == INT64_MAX) { e->lost=true; return HALL3_TRACK_LOST; }
            ++turns;
        }
        if (fabsf(d) > bound) return HALL3_JUMP;
        rpm = d * (60000000.0f/TWO_PI_F) / ((float)dt*e->cfg.magnet_pole_pairs);
        if (e->have_speed) {
            float dt_s = (float)dt*1e-6f;
            float alpha = dt_s/(e->cfg.speed_tau_s+dt_s);
            filtered = e->filtered_rpm + alpha*(rpm-e->filtered_rpm);
        } else filtered = rpm;
    }
    memset(&n, 0, sizeof(n));
    memcpy(n.raw,raw,sizeof(n.raw));
    n.timestamp_us = t;
    n.magnetic_deg = a*(180.0f/PI_F);
    n.absolute_mechanical_valid = e->cfg.magnet_pole_pairs == 1;
    n.mechanical_deg = n.absolute_mechanical_valid ? n.magnetic_deg : NAN;
    n.magnetic_turns = turns;
    n.rpm = rpm; n.rpm_filtered = filtered;
    n.radius = radius; n.residual = residual;
    e->have_speed = e->have_sample;
    e->have_sample = true;
    e->previous_angle = a; e->last_us = t;
    e->filtered_rpm = filtered; e->turns = turns;
    *out = n;
    return HALL3_OK;
}

hall3_status_t hall3_zero_here(hall3_encoder_t *e, const uint16_t raw[3])
{
    float a, r, residual;
    hall3_status_t s = decode(e,raw,&a,&r,&residual);
    if (s != HALL3_OK) return s;
    e->cfg.zero_rad = wrap(e->cfg.zero_rad+a);
    hall3_reset_tracking(e);
    return HALL3_OK;
}

double hall3_position_mechanical_turns(const hall3_encoder_t *e)
{
    if (!e || !e->ready || !e->have_sample || e->lost) return NAN;
    return ((double)e->turns + (double)e->previous_angle/6.2831853071795864769) /
           e->cfg.magnet_pole_pairs;
}

void hall3_cal_begin(hall3_cal_t *c)
{
    unsigned i;
    if (!c) return;
    memset(c,0,sizeof(*c));
    for(i=0;i<3;++i) c->min[i]=4095;
}
void hall3_cal_add(hall3_cal_t *c, const uint16_t raw[3])
{
    unsigned i;
    if (!c || !raw) return;
    for(i=0;i<3;++i) {
        if(raw[i]<=8 || raw[i]>=4087) c->clipped=true;
        if(raw[i]<c->min[i]) c->min[i]=raw[i];
        if(raw[i]>c->max[i]) c->max[i]=raw[i];
    }
    if(c->count<UINT32_MAX) ++c->count;
}
hall3_status_t hall3_cal_finish(const hall3_cal_t *cal, const float phases[3], hall3_config_t *c)
{
    hall3_config_t n;
    hall3_encoder_t probe;
    unsigned i;
    if(!cal || !phases || !c || cal->count<512 || cal->clipped) return HALL3_BAD_CONFIG;
    n=*c;
    for(i=0;i<3;++i) {
        float amplitude=((float)cal->max[i]-(float)cal->min[i])*0.5f;
        if(amplitude<64 || !isfinite(phases[i]) || fabsf(phases[i])>360) return HALL3_BAD_CONFIG;
        n.offset[i]=((float)cal->max[i]+(float)cal->min[i])*0.5f;
        n.cosine[i]=amplitude*cosf(phases[i]*(PI_F/180.0f));
        n.sine[i]=amplitude*sinf(phases[i]*(PI_F/180.0f));
    }
    n.calibrated=true;
    if(hall3_init(&probe,&n)!=HALL3_OK) return HALL3_BAD_CONFIG;
    *c=n;
    return HALL3_OK;
}
