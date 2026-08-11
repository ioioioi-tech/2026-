#ifndef M3508_H
#define M3508_H

#include "pid.h"
#include <stdint.h>

#define M3508_GEAR_RATIO  19.0f

typedef struct {
    pid_struct_t speed_pid;
    float ff_gain;
    float static_ff;      /* low-speed Coulomb-friction compensation */
    float cmd_rpm;        /* user-set target (output shaft) */
    float target_rpm;     /* ramped target (output shaft)   */
    float actual_rpm;     /* output-shaft rpm after filter  */
    float filt_spd;       /* rotor-speed LPF state          */
    float filt_alpha;     /* LPF coefficient (0~1)          */
    float slew_rate;      /* rpm/ms ramp limit (0=instant)  */
    float pos_target_deg; /* output-shaft position target   */
    float pos_actual_deg; /* output-shaft position feedback */
    float pos_zero_count; /* rotor encoder count at zero    */
    float pos_kp;         /* output rpm / output degree     */
    float pos_deadband;   /* enter tolerance, output degree */
    float pos_min_rpm;    /* minimum reliable moving speed  */
    float pos_max_rpm;    /* outer-loop speed limit         */
    uint8_t position_enable;
    uint8_t position_at_target;
    uint8_t position_zero_valid;
} m3508_t;

void     m3508_init(m3508_t *m);
void     m3508_set_speed(m3508_t *m, float rpm);
void     m3508_stop(m3508_t *m);
void     m3508_zero_position(m3508_t *m, int32_t total_angle);
void     m3508_set_position(m3508_t *m, float position_deg);
void     m3508_position_update(m3508_t *m, int32_t total_angle);
float    m3508_update(m3508_t *m, int16_t rotor_speed);
float    m3508_actual_rpm(m3508_t *m);

#endif
