#include "m3508.h"
#include "bsp_can.h"
#include <math.h>

#define DEFAULT_KP         0.6f
#define DEFAULT_KI         0.04f
#define DEFAULT_FF         0.08f
#define DEFAULT_STATIC_FF  450.0f
#define DEFAULT_ALPHA      0.25f    /* speed LPF, 1kHz fc≈46 Hz */
#define DEFAULT_SLEW       10.0f   /* output rpm/ms ramp limit */
#define STATIC_FF_TRANSITION_RPM  5.0f
#define DEFAULT_POS_KP      2.0f
#define DEFAULT_POS_DEADBAND 0.15f
#define DEFAULT_POS_MIN_RPM 3.0f
#define DEFAULT_POS_MAX_RPM 30.0f
#define POSITION_EXIT_HYSTERESIS 2.0f
#define ENCODER_COUNTS_PER_REV 8192.0f

void m3508_init(m3508_t *m)
{
    pid_init(&m->speed_pid, DEFAULT_KP, DEFAULT_KI, 0.0f,
             5000.0f, CTRL_OUTPUT_MAX);
    m->ff_gain    = DEFAULT_FF;
    m->static_ff  = DEFAULT_STATIC_FF;
    m->cmd_rpm    = 0.0f;
    m->target_rpm = 0.0f;
    m->actual_rpm = 0.0f;
    m->filt_spd   = 0.0f;
    m->filt_alpha = DEFAULT_ALPHA;
    m->slew_rate  = DEFAULT_SLEW;
    m->pos_target_deg = 0.0f;
    m->pos_actual_deg = 0.0f;
    m->pos_zero_count = 0.0f;
    m->pos_kp = DEFAULT_POS_KP;
    m->pos_deadband = DEFAULT_POS_DEADBAND;
    m->pos_min_rpm = DEFAULT_POS_MIN_RPM;
    m->pos_max_rpm = DEFAULT_POS_MAX_RPM;
    m->position_enable = 0;
    m->position_at_target = 1;
    m->position_zero_valid = 0;
}

void m3508_set_speed(m3508_t *m, float rpm)
{
    m->position_enable = 0;
    m->cmd_rpm = rpm;
}

void m3508_stop(m3508_t *m)
{
    m->position_enable = 0;
    m->cmd_rpm    = 0.0f;
    m->target_rpm = 0.0f;
    pid_clear(&m->speed_pid);
}

void m3508_zero_position(m3508_t *m, int32_t total_angle)
{
    m->pos_zero_count = (float)total_angle;
    m->pos_actual_deg = 0.0f;
    m->pos_target_deg = 0.0f;
    m->position_zero_valid = 1;
    m->position_at_target = 1;
    m->cmd_rpm = 0.0f;
    m->target_rpm = 0.0f;
    pid_clear(&m->speed_pid);
}

void m3508_set_position(m3508_t *m, float position_deg)
{
    if (!m->position_zero_valid) return;
    m->pos_target_deg = position_deg;
    m->position_enable = 1;
    m->position_at_target = 0;
    pid_clear(&m->speed_pid);
}

void m3508_position_update(m3508_t *m, int32_t total_angle)
{
    float error;
    float speed_ref;
    float abs_error;

    if (!m->position_zero_valid) return;

    m->pos_actual_deg = ((float)total_angle - m->pos_zero_count)
                      * 360.0f
                      / (ENCODER_COUNTS_PER_REV * M3508_GEAR_RATIO);
    if (!m->position_enable) return;

    error = m->pos_target_deg - m->pos_actual_deg;
    abs_error = fabsf(error);

    if (m->position_at_target) {
        if (abs_error <= m->pos_deadband * POSITION_EXIT_HYSTERESIS) {
            m->cmd_rpm = 0.0f;
            m->target_rpm = 0.0f;
            pid_clear(&m->speed_pid);
            return;
        }
        m->position_at_target = 0;
    }

    if (abs_error <= m->pos_deadband) {
        m->position_at_target = 1;
        m->cmd_rpm = 0.0f;
        m->target_rpm = 0.0f;
        pid_clear(&m->speed_pid);
        return;
    }

    speed_ref = m->pos_kp * error;
    if (speed_ref > m->pos_max_rpm) speed_ref = m->pos_max_rpm;
    if (speed_ref < -m->pos_max_rpm) speed_ref = -m->pos_max_rpm;
    if (speed_ref > 0.0f && speed_ref < m->pos_min_rpm)
        speed_ref = m->pos_min_rpm;
    else if (speed_ref < 0.0f && speed_ref > -m->pos_min_rpm)
        speed_ref = -m->pos_min_rpm;
    m->cmd_rpm = speed_ref;
}

float m3508_update(m3508_t *m, int16_t rotor_speed)
{
    /* 1. slew-rate ramp: target_rpm → cmd_rpm */
    if (m->slew_rate > 0.0f && m->slew_rate < 1e6f) {
        float step = m->slew_rate;         /* per-ms, this func called at 1kHz */
        float diff = m->cmd_rpm - m->target_rpm;
        if (diff >  step) m->target_rpm += step;
        else if (diff < -step) m->target_rpm -= step;
        else m->target_rpm = m->cmd_rpm;
    } else {
        m->target_rpm = m->cmd_rpm;
    }

    /* 2. speed LPF: filt_spd = alpha * raw + (1-alpha) * filt_spd */
    float alpha = m->filt_alpha;
    if (alpha > 1.0f) alpha = 1.0f;
    if (alpha < 0.0f) alpha = 0.0f;
    m->filt_spd = alpha * (float)rotor_speed + (1.0f - alpha) * m->filt_spd;

    m->actual_rpm = m->filt_spd / M3508_GEAR_RATIO;

    /* 3. PID + feedforward */
    float rotor_target = m->target_rpm * M3508_GEAR_RATIO;
    float output;

    output  = pid_calc(&m->speed_pid, rotor_target, m->filt_spd);
    output += m->ff_gain * rotor_target;
    output += m->static_ff * rotor_target
            / (fabsf(rotor_target) + STATIC_FF_TRANSITION_RPM);

    if (output >  CTRL_OUTPUT_MAX) output =  CTRL_OUTPUT_MAX;
    if (output < -CTRL_OUTPUT_MAX) output = -CTRL_OUTPUT_MAX;

    return output;
}

float m3508_actual_rpm(m3508_t *m)
{
    return m->actual_rpm;
}
