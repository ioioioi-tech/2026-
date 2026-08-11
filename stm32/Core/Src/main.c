#include "main.h"
#include "can.h"
#include "gpio.h"
#include "usart.h"
#include "tim.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "bsp_can.h"
#include "m2006.h"
#include "task_sched.h"

void SystemClock_Config(void);

int fputc(int ch, FILE *f)
{
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE) == RESET);
    huart1.Instance->DR = (uint8_t)ch;
    return ch;
}

#if 0 /* Raw CAN monitor retained for diagnostics. */
static void can_print_task(void)
{
    uint8_t i;

    if (can_rx_total == 0) {
        printf("CAN_NONE,state=%u,error=%08lX,filter=%lu,start=%lu,"
               "notify=%lu,ESR=%08lX,MSR=%08lX,RF0R=%08lX\r\n",
               HAL_CAN_GetState(&hcan1),
               HAL_CAN_GetError(&hcan1),
               can_filter_result,
               can_start_result,
               can_notify_result,
               hcan1.Instance->ESR,
               hcan1.Instance->MSR,
               hcan1.Instance->RF0R);
        return;
    }

    printf("RAW,%03lX,%u,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%lu\r\n",
           can_last_rx_header.StdId,
           can_last_rx_header.DLC,
           can_last_rx_data[0],
           can_last_rx_data[1],
           can_last_rx_data[2],
           can_last_rx_data[3],
           can_last_rx_data[4],
           can_last_rx_data[5],
           can_last_rx_data[6],
           can_last_rx_data[7],
           can_rx_total);

    for (i = 0; i < MOTOR_MAX_NUM; i++) {
        if (motor_info[i].can_id == 0) continue;

        printf("CAN,%03X,%u,%d,%d,%u,%ld,%u\r\n",
               motor_info[i].can_id,
               motor_info[i].rotor_angle,
               motor_info[i].rotor_speed,
               motor_info[i].torque_current,
               motor_info[i].temp,
               motor_info[i].total_angle,
               can_cnt);
    }
}
#endif

/* ---- M2006 speed-control mode ------------------------------------------ */
#define M2006_CMD_BUF_SIZE  32
#define M2006_CAN_TIMEOUT_MS 100
#define CAMERA_RX_BUF_SIZE  256
#define CAMERA_RECENT_SIZE   16

/* ---- Vision ball control / question 3 --------------------------------- */
#define VISION_LINE_BUF_SIZE       32
#define VISION_LEVEL_AFTER_MS      60U
#define VISION_TIMEOUT_MS         400U
#define Q3_VISION_RECOVERY_MS      900U

#define BALL_TARGET_POSITIVE_CM    5.0f
#define BALL_TARGET_NEGATIVE_CM   -5.0f
#define BALL_SPEED_FILTER_ALPHA     0.35f
#define Q3_VISION_AB_ALPHA          0.70f
#define Q3_VISION_AB_BETA           0.08f
#define Q3_VISION_SPEED_MAX_CM_S   30.0f
#define BALL_MOTOR_CENTER_DEG       0.0f
#define BALL_BEAM_ANGLE_MAX_DEG    12.0f
#define BALL_BEAM_SLEW_DEG_PER_STEP 0.60f /* 10 ms control step */
#define BALL_BEAM_DIRECTION        -1.0f

#define Q3_POSITIVE_ENTRY_CM        4.00f
#define Q3_NEGATIVE_TOLERANCE_CM    0.60f
#define Q3_SETTLE_SPEED_CM_S        0.5f
#define Q3_NEGATIVE_SETTLE_MS       150U
#define Q3_TOTAL_LIMIT_MS          5000U
#define Q3_HARD_LIMIT_MS           8000U
#define Q3_POSITION_SAFETY_CM       11.5f
#define Q3_MOTION_CONFIRM_FRAMES       3U
#define Q3_BEAM_ANGLE_MAX_DEG      40.0f
#define Q3_BEAM_SLEW_DEG_PER_STEP   1.80f
#define Q3_POSITION_MAX_RPM        30.0f
#define Q3_SPEED_KI                 0.10f
#define Q3_POSITION_MIN_RPM         0.0f
#define Q3_MOTOR_MIN_DEG          -42.849f
#define Q3_MOTOR_MAX_DEG           62.892f

/*
 * The camera/beam path has roughly 0.3 s of delay.  Switch from
 * acceleration to braking using predicted position instead of waiting
 * for the measured position to cross the target.
 */
#define Q3_PREDICT_TIME_S           0.30f
#define Q3_HOLD_PREDICT_TIME_S      0.32f
#define Q3_PREDICT_SPEED_LIMIT     12.0f
#define Q3_POS_BRAKE_PRED_CM        3.00f
#define Q3_POS_BRAKE_SPEED_CM_S      3.0f
#define Q3_POS_ACCEL_EFFORT_DEG    15.0f
#define Q3_POS_BREAKAWAY_MAX_DEG   25.0f
#define Q3_POS_BREAKAWAY_STEP_DEG   5.0f
#define Q3_POS_BREAKAWAY_STEP_MS   200U
#define Q3_POS_BREAKAWAY_MOVE_CM    0.10f
#define Q3_POS_BREAKAWAY_SPEED       0.50f
#define Q3_POS_LONG_BREAKAWAY_MS     600U
#define Q3_NEG_ACCEL_EFFORT_DEG   -10.0f
#define Q3_POS_BRAKE_EFFORT_DEG   -12.0f
#define Q3_NEG_BRAKE_EFFORT_DEG    18.0f
#define Q3_NEG_BRAKE_PRED_CM        8.00f
#define Q3_NEG_BRAKE_ENTRY_SPEED     0.00f
#define Q3_NEG_BRAKE_SPEED_CM_S     -5.0f
#define Q3_NEG_CAPTURE_POSITION_CM  -3.0f
#define Q3_NEG_CAPTURE_SPEED_CM_S   -4.0f
#define Q3_NEG_CAPTURE_ACTUATOR_DEG 12.0f
#define Q3_NEG_ACCEL_MAX_MS        1500U
#define Q3_NEG_BRAKE_MIN_MS         250U
#define Q3_NEG_BRAKE_MAX_MS        1200U
#define Q3_CAPTURE_TARGET_CM        -5.20f
#define Q3_CAPTURE_KP                1.4f
#define Q3_CAPTURE_KD                1.1f
#define Q3_CAPTURE_ACTUATOR_K        0.20f
#define Q3_CAPTURE_EFFORT_MAX_DEG    6.0f
#define Q3_CAPTURE_BRAKE_MAX_DEG    10.0f
#define Q3_CAPTURE_NUDGE_SPEED_CM_S  0.15f
#define Q3_CAPTURE_NUDGE_POS_CM     -4.60f
#define Q3_CAPTURE_NUDGE_MAX_POS_CM -0.50f
#define Q3_CAPTURE_NUDGE_NEG_DEG   -12.0f
#define Q3_CAPTURE_NUDGE_EFFORT_DEG  -8.0f
#define Q3_CAPTURE_NUDGE_DELAY_MS   1000U
#define Q3_CAPTURE_NUDGE_MS          400U
#define Q3_CAPTURE_NUDGE_STOP_SPEED -0.30f
#define Q3_CAPTURE_NUDGE_WAIT_MS     250U
#define Q3_HOLD_DEADBAND_CM          0.95f
#define Q3_HOLD_SPEED_DEADBAND       1.50f
#define Q3_HOLD_PULSE_MS            120U
#define Q3_HOLD_RECOVERY_PULSE_MS   450U
#define Q3_HOLD_COOLDOWN_MS         160U

/* ---- Question 4: stabilize the ball at beam center O ----------------------
 * Same hardware and vision path as question 3.  Instead of a point-to-point
 * trajectory the controller runs a continuous PD balance loop around 0 cm,
 * with short full-authority pulses to break the linkage dead zone when the
 * ball stalls outside the tolerance band.
 */
#define Q4_TARGET_CM                0.0f
#define Q4_KP                       4.0f
#define Q4_KD                       3.3f
#define Q4_EFFORT_MAX_DEG          15.0f
#define Q4_DEADBAND_CM              0.50f
#define Q4_SPEED_DEADBAND           0.50f
#define Q4_NEAR_CM                  1.50f
#define Q4_KP_NEAR                  2.5f
#define Q4_KD_NEAR                  2.0f
#define Q4_MAX_NEAR_DEG             5.0f
#define Q4_BEAM_SLEW_DEG_PER_STEP   1.20f /* 10 ms control step, 120 deg/s */
#define Q4_STALL_MS                 180U
#define Q4_PULSE_MIN_MS             120U
#define Q4_PULSE_MAX_MS             800U
#define Q4_PULSE_BREAK_SPEED        0.50f
#define Q4_PULSE_BREAK_CM           0.20f
#define Q4_COOLDOWN_MS              250U
#define Q4_BRAKE_KD                 2.0f
#define Q4_BRAKE_MAX_DEG            8.0f
#define Q4_PULSE_EFFORT_DEG        15.0f
#define Q4_ANGLE_CAP_DEG           15.0f
#define Q4_START_TOLERANCE_CM       4.0f

static m2006_t m2006_motor;
static int16_t m2006_last_output;
static uint16_t m2006_last_can_cnt;
static uint16_t m2006_can_stale_ms;
static uint8_t motor_output_enabled;

static uint8_t m2006_rx_byte;
static char m2006_rx_build[M2006_CMD_BUF_SIZE];
static char m2006_cmd_buf[M2006_CMD_BUF_SIZE];
static volatile uint8_t m2006_rx_index;
static volatile uint8_t m2006_cmd_ready;

static uint8_t camera_rx_byte;
static uint8_t camera_rx_buf[CAMERA_RX_BUF_SIZE];
static volatile uint16_t camera_rx_head;
static volatile uint16_t camera_rx_tail;
static volatile uint32_t camera_rx_overflow;
static volatile uint32_t camera_rx_total;
static volatile uint32_t camera_uart_error_total;
static volatile uint32_t camera_uart_last_error;
static volatile uint8_t camera_last_byte;
static uint8_t camera_recent[CAMERA_RECENT_SIZE];
static volatile uint8_t camera_recent_head;

typedef enum {
    Q3_IDLE = 0,
    Q3_TO_POSITIVE,
    Q3_TO_NEGATIVE,
    Q3_HOLD_NEGATIVE,
    Q3_TIMEOUT,
    Q3_VISION_LOST
} q3_state_t;

typedef enum {
    Q3_PHASE_NONE = 0,
    Q3_PHASE_POS_ACCEL,
    Q3_PHASE_POS_COAST,
    Q3_PHASE_POS_BRAKE,
    Q3_PHASE_NEG_ACCEL,
    Q3_PHASE_NEG_BRAKE,
    Q3_PHASE_NEG_CAPTURE,
    Q3_PHASE_HOLD_PULSE
} q3_phase_t;

static char vision_line[VISION_LINE_BUF_SIZE];
static uint8_t vision_line_index;
static volatile uint8_t vision_found;
static volatile uint8_t vision_updated;
static float vision_position_cm;
static float vision_speed_cm_s;
static float vision_last_position_cm;
/* Q3 owns an independent reference-project alpha-beta estimator. */
static float q3_vision_position_cm;
static float q3_vision_speed_cm_s;
static float q3_vision_raw_history[3];
static uint8_t q3_vision_raw_count;
static uint8_t q3_vision_raw_index;
static uint8_t q3_vision_filter_valid;
static uint32_t vision_last_rx_ms;
static uint32_t vision_last_sample_ms;
static uint32_t vision_valid_line_total;
static uint32_t vision_invalid_line_total;

typedef enum {
    Q4_IDLE = 0,
    Q4_RUN,
    Q4_VISION_LOST
} q4_state_t;

typedef enum {
    Q4_PHASE_NONE = 0,
    Q4_PHASE_PD,
    Q4_PHASE_PULSE,
    Q4_PHASE_COOLDOWN
} q4_phase_t;

/*
 * Exclusive ownership of the shared vision-to-motor control path.
 * Q5 is reserved here so its future state machine must acquire the same
 * ownership before it can command the motor.
 */
typedef enum {
    CONTROL_MODE_IDLE = 0,
    CONTROL_MODE_Q3,
    CONTROL_MODE_Q4,
    CONTROL_MODE_Q5
} control_mode_t;

static control_mode_t active_control_mode;

static uint8_t control_mode_can_enter(control_mode_t requested)
{
    return (active_control_mode == CONTROL_MODE_IDLE
            || active_control_mode == requested) ? 1U : 0U;
}

static void control_mode_acquire(control_mode_t requested)
{
    active_control_mode = requested;
}

static void control_mode_release(control_mode_t owner)
{
    if (active_control_mode == owner)
        active_control_mode = CONTROL_MODE_IDLE;
}

static q4_state_t q4_state;
static q4_phase_t q4_phase;
static float q4_kp = Q4_KP;
static float q4_kd = Q4_KD;
static float q4_effort_max_deg = Q4_EFFORT_MAX_DEG;
static float q4_target_cm = Q4_TARGET_CM; /* Q6: arbitrary hold position */
static float q4_last_effort_deg;
static float q4_pulse_effort_deg;
static uint32_t q4_start_ms;
static uint32_t q4_still_since_ms;
static uint32_t q4_pulse_start_ms;
static float q4_pulse_start_pos_cm;
static uint32_t q4_cooldown_until_ms;

static q3_state_t q3_state;
static float q3_target_cm;
static float beam_angle_cmd_deg;
static float ball_beam_direction = BALL_BEAM_DIRECTION;
static float ball_motor_center_deg = BALL_MOTOR_CENTER_DEG;
static float ball_beam_angle_max_deg = BALL_BEAM_ANGLE_MAX_DEG;
static uint32_t q3_start_ms;
static uint32_t q3_in_tolerance_since_ms;
static q3_phase_t q3_phase;
static float q3_predicted_position_cm;
static float q3_last_effort_deg;
static float q3_hold_pulse_effort_deg;
static uint32_t q3_hold_pulse_until_ms;
static uint32_t q3_hold_cooldown_until_ms;
static uint32_t q3_phase_start_ms;
static float q3_pos_breakaway_effort_deg;
static uint32_t q3_pos_breakaway_step_ms;
static uint8_t q3_pos_motion_frames;
static uint8_t q3_overtime_reported;
static uint32_t q3_trace_next_ms;
static uint8_t q3_motor_profile_active;
static float q3_saved_speed_ki;
static float q3_saved_pos_min_rpm;
static float q3_saved_pos_max_rpm;

typedef struct {
    float position_cm;
    float hold_effort_deg;
} q3_hold_lookup_point_t;

static const q3_hold_lookup_point_t q3_hold_lookup_table[] = {
    {-8.00f, -1.10f},
    {-5.00f, -1.05f},
    {-3.14f, -1.03f},
    { 0.00f, -1.00f},
    { 0.82f, -0.99f},
    { 2.27f,  0.88f},
    { 5.00f,  0.90f},
    { 5.25f,  0.90f},
    { 8.00f,  1.00f}
};
#define Q3_HOLD_LOOKUP_COUNT \
    (sizeof(q3_hold_lookup_table) / sizeof(q3_hold_lookup_table[0]))

static void vision_parse_task(void);
static void q3_control_task(void);
static uint8_t q3_start(void);
static void q3_stop(void);
static void q3_print_status(void);
static void q4_control_task(void);
static uint8_t q4_start(void);
static void q4_stop(void);
static void q4_print_status(void);
static void camera_print_status(void);
static void camera_dump_recent(void);

static void m2006_parse_cmd(void)
{
    float value;

    if (strcmp(m2006_cmd_buf, "cam_status") == 0) {
        camera_print_status();
        return;
    }
    if (strcmp(m2006_cmd_buf, "cam_dump") == 0) {
        camera_dump_recent();
        return;
    }
    if (strcmp(m2006_cmd_buf, "q4") == 0) {
        q4_target_cm = Q4_TARGET_CM; /* plain q4 always balances at O */
        if (q4_start())
            printf("q4_started\r\n");
        else
            printf("q4_start_rejected,vision=%u,age=%lu,motor=%u,pos=%.2f\r\n",
                   vision_found,
                   HAL_GetTick() - vision_last_rx_ms,
                   m2006_motor.position_zero_valid,
                   vision_position_cm);
        return;
    }
    if (strcmp(m2006_cmd_buf, "q4_stop") == 0) {
        q4_stop();
        printf("q4_stopped\r\n");
        return;
    }
    if (strcmp(m2006_cmd_buf, "q4_status") == 0) {
        q4_print_status();
        return;
    }
    if (sscanf(m2006_cmd_buf, "q4kp:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        q4_kp = value;
        printf("q4kp=%.3f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "q4kd:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        q4_kd = value;
        printf("q4kd=%.3f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "q4max:%f", &value) == 1) {
        if (value < 0.5f) value = 0.5f;
        if (value > ball_beam_angle_max_deg) value = ball_beam_angle_max_deg;
        q4_effort_max_deg = value;
        printf("q4max=%.2f\r\n", value);
        return;
    }
    /* Q6: hold the ball at an arbitrary commanded position.  "q6:<cm>"
     * sets the setpoint and starts the balance loop in one step. */
    if (sscanf(m2006_cmd_buf, "q6:%f", &value) == 1) {
        if (value > 6.0f) value = 6.0f;
        if (value < -6.0f) value = -6.0f;
        q4_target_cm = value;
        if (q4_start())
            printf("q6_started,target=%.2f\r\n", q4_target_cm);
        else
            printf("q6_start_rejected,vision=%u,age=%lu,motor=%u,pos=%.2f,target=%.2f\r\n",
                   vision_found,
                   HAL_GetTick() - vision_last_rx_ms,
                   m2006_motor.position_zero_valid,
                   vision_position_cm,
                   q4_target_cm);
        return;
    }
    if (sscanf(m2006_cmd_buf, "q4target:%f", &value) == 1) {
        if (value > 6.0f) value = 6.0f;
        if (value < -6.0f) value = -6.0f;
        q4_target_cm = value;
        printf("q4target=%.2f\r\n", value);
        return;
    }
    if (strcmp(m2006_cmd_buf, "q3") == 0) {
        if (q3_start())
            printf("q3_started,dir=%.0f,pos=%.1f,pbrake=%.1f,neg=%.1f,"
                   "nbrake=%.1f,predict=%.2f\r\n",
                   ball_beam_direction,
                   Q3_POS_ACCEL_EFFORT_DEG,
                   Q3_POS_BRAKE_EFFORT_DEG,
                   Q3_NEG_ACCEL_EFFORT_DEG,
                   Q3_NEG_BRAKE_EFFORT_DEG,
                   Q3_PREDICT_TIME_S);
        else
            printf("q3_start_rejected,vision=%u,age=%lu,motor=%u,pos=%.2f\r\n",
                   vision_found,
                   HAL_GetTick() - vision_last_rx_ms,
                   m2006_motor.position_zero_valid,
                   q3_vision_position_cm);
        return;
    }
    if (strcmp(m2006_cmd_buf, "q3_stop") == 0) {
        q3_stop();
        printf("q3_stopped\r\n");
        return;
    }
    if (strcmp(m2006_cmd_buf, "q3_status") == 0) {
        q3_print_status();
        return;
    }
    if (sscanf(m2006_cmd_buf, "target_pos:%f", &value) == 1) {
        q3_stop();
        q4_stop();
        if (m2006_motor.position_zero_valid) {
            motor_output_enabled = 1U;
            m2006_set_position(&m2006_motor, value);
            printf("target_pos=%.2f\r\n", value);
        } else {
            printf("position_feedback_not_ready\r\n");
        }
        return;
    }
    if (strcmp(m2006_cmd_buf, "zero") == 0) {
        if (motor_info[0].can_id != 0) {
            m2006_zero_position(
                &m2006_motor, motor_info[0].total_angle);
            printf("position_zeroed\r\n");
        } else {
            printf("position_feedback_not_ready\r\n");
        }
        return;
    }
    if (sscanf(m2006_cmd_buf, "poskp:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        m2006_motor.pos_kp = value;
        printf("poskp=%.3f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "posdead:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        m2006_motor.pos_deadband = value;
        printf("posdead=%.3f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "posmin:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        m2006_motor.pos_min_rpm = value;
        printf("posmin=%.2f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "posmax:%f", &value) == 1) {
        if (value < m2006_motor.pos_min_rpm)
            value = m2006_motor.pos_min_rpm;
        m2006_motor.pos_max_rpm = value;
        printf("posmax=%.2f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "target_speed:%f", &value) == 1) {
        q3_stop();
        q4_stop();
        motor_output_enabled = 1U;
        m2006_set_speed(&m2006_motor, value);
        printf("target_speed=%.2f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "balldir:%f", &value) == 1) {
        ball_beam_direction = (value < 0.0f) ? -1.0f : 1.0f;
        printf("balldir=%.0f\r\n", ball_beam_direction);
        return;
    }
    if (sscanf(m2006_cmd_buf, "ballcenter:%f", &value) == 1) {
        if (value < -20.0f) value = -20.0f;
        if (value > 20.0f) value = 20.0f;
        ball_motor_center_deg = value;
        printf("ballcenter=%.2f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "ballmax:%f", &value) == 1) {
        if (value < 0.5f) value = 0.5f;
        if (value > 15.0f) value = 15.0f;
        ball_beam_angle_max_deg = value;
        printf("ballmax=%.2f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "kp:%f", &value) == 1) {
        m2006_motor.speed_pid.kp = value;
        printf("kp=%.4f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "ki:%f", &value) == 1) {
        m2006_motor.speed_pid.ki = value;
        printf("ki=%.5f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "ff:%f", &value) == 1) {
        m2006_motor.ff_gain = value;
        printf("ff=%.4f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "ks:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        m2006_motor.static_ff = value;
        printf("ks=%.1f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "lpf:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        if (value > 1.0f) value = 1.0f;
        m2006_motor.filt_alpha = value;
        printf("lpf=%.3f\r\n", value);
        return;
    }
    if (sscanf(m2006_cmd_buf, "slew:%f", &value) == 1) {
        if (value < 0.0f) value = 0.0f;
        m2006_motor.slew_rate = value;
        printf("slew=%.2f\r\n", value);
        return;
    }
    if (strcmp(m2006_cmd_buf, "stop") == 0) {
        q3_stop();
        q4_stop();
        m2006_stop(&m2006_motor);
        set_motor_current(0, 0, 0, 0);
        printf("stop\r\n");
        return;
    }

    printf("unknown_cmd:%s\r\n", m2006_cmd_buf);
}

static void m2006_control_task(void)
{
    if (motor_info[0].can_id == 0) {
        m2006_last_output = 0;
        set_motor_current(0, 0, 0, 0);
        return;
    }

    if (!m2006_motor.position_zero_valid)
        m2006_zero_position(
            &m2006_motor, motor_info[0].total_angle);

    if (can_cnt != m2006_last_can_cnt) {
        m2006_last_can_cnt = can_cnt;
        m2006_can_stale_ms = 0;
    } else if (m2006_can_stale_ms < M2006_CAN_TIMEOUT_MS) {
        m2006_can_stale_ms++;
    }

    if (m2006_can_stale_ms >= M2006_CAN_TIMEOUT_MS) {
        m2006_stop(&m2006_motor);
        m2006_last_output = 0;
        set_motor_current(0, 0, 0, 0);
        return;
    }

    m2006_position_update(
        &m2006_motor, motor_info[0].total_angle);
    if (!motor_output_enabled) {
        m2006_last_output = 0;
        set_motor_current(0, 0, 0, 0);
        return;
    }
    m2006_last_output = (int16_t)m2006_update(
        &m2006_motor, motor_info[0].rotor_speed);
    set_motor_current(m2006_last_output, 0, 0, 0);
}

static void m2006_print_task(void)
{
    printf("%.2f,%.2f,%.2f,%d,%d,%d,%.3f,%.3f,%u\r\n",
           m2006_motor.cmd_rpm,
           m2006_motor.target_rpm,
           m2006_actual_rpm(&m2006_motor),
           motor_info[0].rotor_speed,
           motor_info[0].torque_current,
           m2006_last_output,
           m2006_motor.pos_target_deg,
           m2006_motor.pos_actual_deg,
           m2006_motor.position_enable);
}

static float q3_vision_median3(float a, float b, float c)
{
    float temp;

    if (a > b) {
        temp = a;
        a = b;
        b = temp;
    }
    if (b > c) {
        temp = b;
        b = c;
        c = temp;
    }
    if (a > b)
        b = a;
    return b;
}

static void q3_vision_update(float position, uint32_t now)
{
    float measurement;

    q3_vision_raw_history[q3_vision_raw_index] = position;
    q3_vision_raw_index = (uint8_t)((q3_vision_raw_index + 1U) % 3U);
    if (q3_vision_raw_count < 3U)
        q3_vision_raw_count++;

    measurement = (q3_vision_raw_count == 3U)
                ? q3_vision_median3(q3_vision_raw_history[0],
                                    q3_vision_raw_history[1],
                                    q3_vision_raw_history[2])
                : position;

    if (q3_vision_filter_valid && vision_last_sample_ms != 0U) {
        uint32_t dt_ms = now - vision_last_sample_ms;

        if (dt_ms >= 5U && dt_ms <= 500U) {
            float dt_s = (float)dt_ms * 0.001f;
            float predicted = q3_vision_position_cm
                            + q3_vision_speed_cm_s * dt_s;
            float residual = measurement - predicted;

            q3_vision_position_cm =
                predicted + Q3_VISION_AB_ALPHA * residual;
            q3_vision_speed_cm_s +=
                Q3_VISION_AB_BETA * residual / dt_s;
            if (q3_vision_speed_cm_s > Q3_VISION_SPEED_MAX_CM_S)
                q3_vision_speed_cm_s = Q3_VISION_SPEED_MAX_CM_S;
            if (q3_vision_speed_cm_s < -Q3_VISION_SPEED_MAX_CM_S)
                q3_vision_speed_cm_s = -Q3_VISION_SPEED_MAX_CM_S;
        } else {
            q3_vision_position_cm = measurement;
            q3_vision_speed_cm_s = 0.0f;
        }
    } else {
        q3_vision_position_cm = measurement;
        q3_vision_speed_cm_s = 0.0f;
        q3_vision_filter_valid = 1U;
    }
}

static void vision_accept_line(void)
{
    int found;
    float position;
    uint32_t now;

    vision_line[vision_line_index] = '\0';
    if (sscanf(vision_line, "%d,%f", &found, &position) != 2) {
        vision_invalid_line_total++;
        return;
    }
    if ((found != 0 && found != 1) || position < -30.0f || position > 30.0f) {
        vision_invalid_line_total++;
        return;
    }

    now = HAL_GetTick();
    if (found) {
        /* Feed Q3's estimator without changing the Q4/Q6 estimator below. */
        q3_vision_update(position, now);
        if (vision_last_sample_ms != 0U) {
            uint32_t dt_ms = now - vision_last_sample_ms;

            if (dt_ms >= 5U && dt_ms <= 500U) {
                float raw_speed =
                    (position - vision_last_position_cm) * 1000.0f
                    / (float)dt_ms;
                vision_speed_cm_s += BALL_SPEED_FILTER_ALPHA
                                   * (raw_speed - vision_speed_cm_s);
            } else {
                vision_speed_cm_s = 0.0f;
            }
        } else {
            vision_speed_cm_s = 0.0f;
        }
        vision_last_position_cm = position;
        vision_last_sample_ms = now;
        vision_position_cm = position;
    }

    vision_found = (uint8_t)found;
    vision_last_rx_ms = now;
    vision_updated = 1U;
    vision_valid_line_total++;
}

static void vision_parse_task(void)
{
    uint16_t tail = camera_rx_tail;

    while (tail != camera_rx_head) {
        uint8_t byte = camera_rx_buf[tail];
        tail = (uint16_t)((tail + 1U) % CAMERA_RX_BUF_SIZE);

        if (byte == '\r' || byte == '\n') {
            if (vision_line_index > 0U)
                vision_accept_line();
            vision_line_index = 0U;
        } else if (vision_line_index < VISION_LINE_BUF_SIZE - 1U) {
            vision_line[vision_line_index++] = (char)byte;
        } else {
            vision_line_index = 0U;
        }
    }
    camera_rx_tail = tail;
}

static float q3_hold_lookup_effort(float position_cm)
{
    uint32_t i;

    if (position_cm <= q3_hold_lookup_table[0].position_cm)
        return q3_hold_lookup_table[0].hold_effort_deg;
    if (position_cm
        >= q3_hold_lookup_table[Q3_HOLD_LOOKUP_COUNT - 1U].position_cm)
        return q3_hold_lookup_table[Q3_HOLD_LOOKUP_COUNT - 1U]
            .hold_effort_deg;

    for (i = 1U; i < Q3_HOLD_LOOKUP_COUNT; i++) {
        if (position_cm <= q3_hold_lookup_table[i].position_cm) {
            float span = q3_hold_lookup_table[i].position_cm
                       - q3_hold_lookup_table[i - 1U].position_cm;
            float ratio = (position_cm
                         - q3_hold_lookup_table[i - 1U].position_cm) / span;
            return q3_hold_lookup_table[i - 1U].hold_effort_deg
                 + ratio
                 * (q3_hold_lookup_table[i].hold_effort_deg
                    - q3_hold_lookup_table[i - 1U].hold_effort_deg);
        }
    }
    return 0.0f;
}

static void q3_apply_motor_profile(void)
{
    if (!q3_motor_profile_active) {
        q3_saved_speed_ki = m2006_motor.speed_pid.ki;
        q3_saved_pos_min_rpm = m2006_motor.pos_min_rpm;
        q3_saved_pos_max_rpm = m2006_motor.pos_max_rpm;
        q3_motor_profile_active = 1U;
    }

    m2006_motor.speed_pid.ki = Q3_SPEED_KI;
    m2006_motor.pos_min_rpm = Q3_POSITION_MIN_RPM;
    m2006_motor.pos_max_rpm = Q3_POSITION_MAX_RPM;
    pid_clear(&m2006_motor.speed_pid);
}

static void q3_restore_motor_profile(void)
{
    if (!q3_motor_profile_active)
        return;

    m2006_motor.speed_pid.ki = q3_saved_speed_ki;
    m2006_motor.pos_min_rpm = q3_saved_pos_min_rpm;
    m2006_motor.pos_max_rpm = q3_saved_pos_max_rpm;
    q3_motor_profile_active = 0U;
    pid_clear(&m2006_motor.speed_pid);
}

static void q3_beam_command_effort(float effort)
{
    float requested_angle;
    float angle_difference;

    if (effort > Q3_POS_BREAKAWAY_MAX_DEG)
        effort = Q3_POS_BREAKAWAY_MAX_DEG;
    if (effort < Q3_CAPTURE_NUDGE_NEG_DEG)
        effort = Q3_CAPTURE_NUDGE_NEG_DEG;

    q3_last_effort_deg = effort;
    requested_angle = ball_motor_center_deg
                    + ball_beam_direction * effort;
    if (requested_angle
        > ball_motor_center_deg + Q3_BEAM_ANGLE_MAX_DEG)
        requested_angle = ball_motor_center_deg + Q3_BEAM_ANGLE_MAX_DEG;
    if (requested_angle
        < ball_motor_center_deg - Q3_BEAM_ANGLE_MAX_DEG)
        requested_angle = ball_motor_center_deg - Q3_BEAM_ANGLE_MAX_DEG;
    if (requested_angle > Q3_MOTOR_MAX_DEG)
        requested_angle = Q3_MOTOR_MAX_DEG;
    if (requested_angle < Q3_MOTOR_MIN_DEG)
        requested_angle = Q3_MOTOR_MIN_DEG;

    angle_difference = requested_angle - beam_angle_cmd_deg;
    if (angle_difference > Q3_BEAM_SLEW_DEG_PER_STEP)
        beam_angle_cmd_deg += Q3_BEAM_SLEW_DEG_PER_STEP;
    else if (angle_difference < -Q3_BEAM_SLEW_DEG_PER_STEP)
        beam_angle_cmd_deg -= Q3_BEAM_SLEW_DEG_PER_STEP;
    else
        beam_angle_cmd_deg = requested_angle;

    m2006_motor.pos_target_deg = beam_angle_cmd_deg;
    m2006_motor.position_enable = 1U;
    m2006_motor.position_at_target = 0U;
}

static void q3_set_target(float target_cm)
{
    q3_target_cm = target_cm;
    q3_in_tolerance_since_ms = 0U;
}

static uint8_t q3_start(void)
{
    uint32_t now = HAL_GetTick();

    if (!control_mode_can_enter(CONTROL_MODE_Q3))
        return 0U;
    if (q4_state != Q4_IDLE)
        return 0U;
    if (!vision_found || now - vision_last_rx_ms >= VISION_TIMEOUT_MS)
        return 0U;
    if (!m2006_motor.position_zero_valid)
        return 0U;
    if (fabsf(q3_vision_position_cm) > 1.5f)
        return 0U;

    /*
     * The linkage is back-drivable while idle, so its absolute encoder
     * position changes when the beam is handled. At question start the
     * operator has placed the ball near O and the beam is level: capture
     * that live motor angle as the linkage neutral for this run.
     */
    ball_motor_center_deg = m2006_motor.pos_actual_deg;
    control_mode_acquire(CONTROL_MODE_Q3);
    q3_apply_motor_profile();
    motor_output_enabled = 1U;
    q3_state = Q3_TO_POSITIVE;
    q3_phase = Q3_PHASE_POS_ACCEL;
    q3_start_ms = now;
    beam_angle_cmd_deg = ball_motor_center_deg;
    q3_vision_speed_cm_s = 0.0f;
    q3_predicted_position_cm = q3_vision_position_cm;
    q3_last_effort_deg = 0.0f;
    q3_hold_pulse_effort_deg = 0.0f;
    q3_hold_pulse_until_ms = 0U;
    q3_hold_cooldown_until_ms = 0U;
    q3_phase_start_ms = now;
    q3_pos_breakaway_effort_deg = Q3_POS_ACCEL_EFFORT_DEG;
    q3_pos_breakaway_step_ms = now + Q3_POS_BREAKAWAY_STEP_MS;
    q3_pos_motion_frames = 0U;
    q3_overtime_reported = 0U;
    q3_trace_next_ms = now + 250U;
    q3_set_target(BALL_TARGET_POSITIVE_CM);
    task_pause(1); /* polling printf introduces multi-ms control jitter */
    return 1U;
}

static void q3_stop(void)
{
    q3_state = Q3_IDLE;
    q3_phase = Q3_PHASE_NONE;
    q3_target_cm = 0.0f;

    /* A non-owner stop command must not disturb another active mode. */
    if (active_control_mode != CONTROL_MODE_Q3)
        return;

    beam_angle_cmd_deg = m2006_motor.pos_actual_deg;
    motor_output_enabled = 0U;
    m2006_stop(&m2006_motor);
    set_motor_current(0, 0, 0, 0);
    task_resume(1);
    q3_restore_motor_profile();
    control_mode_release(CONTROL_MODE_Q3);
}

static float q3_predict_position(void)
{
    float speed = q3_vision_speed_cm_s;

    if (speed > Q3_PREDICT_SPEED_LIMIT)
        speed = Q3_PREDICT_SPEED_LIMIT;
    if (speed < -Q3_PREDICT_SPEED_LIMIT)
        speed = -Q3_PREDICT_SPEED_LIMIT;
    return q3_vision_position_cm + Q3_PREDICT_TIME_S * speed;
}

static void q3_enter_safe_level(q3_state_t state)
{
    q3_state = state;
    q3_phase = Q3_PHASE_NONE;
    q3_last_effort_deg = 0.0f;
    motor_output_enabled = 1U;
    m2006_motor.pos_max_rpm = Q3_POSITION_MAX_RPM;
    q3_beam_command_effort(0.0f);
    task_resume(1);
}

static void q3_control_task(void)
{
    float error;
    float effective_effort;
    float hold_signal;
    float actual_effort;
    uint32_t now;

    if (q3_state == Q3_IDLE)
        return;

    now = HAL_GetTick();
    if (now - vision_last_rx_ms >= VISION_TIMEOUT_MS) {
        q3_enter_safe_level(Q3_VISION_LOST);
        return;
    }
    if (!vision_found) {
        if (q3_state == Q3_HOLD_NEGATIVE) {
            q3_beam_command_effort(
                q3_hold_lookup_effort(q3_vision_position_cm));
            return;
        }
        if (q3_state == Q3_TO_POSITIVE
            && q3_vision_position_cm >= Q3_POSITIVE_ENTRY_CM
            && now - vision_last_sample_ms < Q3_VISION_RECOVERY_MS) {
            q3_state = Q3_TO_NEGATIVE;
            q3_phase = Q3_PHASE_NEG_ACCEL;
            q3_phase_start_ms = now;
            q3_set_target(BALL_TARGET_NEGATIVE_CM);
            printf("Q3EV,pos_lost_reversal,t=%lu,x=%.2f\r\n",
                   (unsigned long)(now - q3_start_ms),
                   q3_vision_position_cm);
            q3_beam_command_effort(Q3_NEG_ACCEL_EFFORT_DEG);
            return;
        }
        if (q3_state == Q3_TO_POSITIVE
            && now - vision_last_sample_ms < Q3_VISION_RECOVERY_MS) {
            q3_phase = Q3_PHASE_POS_BRAKE;
            q3_beam_command_effort(Q3_POS_BRAKE_EFFORT_DEG);
            return;
        }
        if (q3_state == Q3_TO_NEGATIVE
            && q3_vision_position_cm >= Q3_POSITIVE_ENTRY_CM
            && now - vision_last_sample_ms < Q3_VISION_RECOVERY_MS) {
            q3_beam_command_effort(Q3_NEG_ACCEL_EFFORT_DEG);
            return;
        }
        if ((q3_state == Q3_TO_NEGATIVE
             || q3_state == Q3_HOLD_NEGATIVE)
            && q3_vision_position_cm <= -4.0f
            && now - vision_last_sample_ms < Q3_VISION_RECOVERY_MS) {
            q3_phase = Q3_PHASE_NEG_BRAKE;
            q3_beam_command_effort(Q3_NEG_BRAKE_EFFORT_DEG);
            return;
        }
        q3_enter_safe_level(Q3_VISION_LOST);
        return;
    }
    if (q3_state == Q3_VISION_LOST) {
        /* Require an explicit restart, but keep the beam safely level. */
        q3_beam_command_effort(0.0f);
        return;
    }

    if (q3_state != Q3_TIMEOUT
        && fabsf(q3_vision_position_cm) >= Q3_POSITION_SAFETY_CM) {
        printf("Q3EV,boundary,t=%lu,x=%.2f,v=%.2f\r\n",
               (unsigned long)(now - q3_start_ms),
               q3_vision_position_cm, q3_vision_speed_cm_s);
        q3_enter_safe_level(Q3_TIMEOUT);
        return;
    }

    if (q3_state != Q3_TIMEOUT
        && q3_state != Q3_HOLD_NEGATIVE
        && now - q3_start_ms >= Q3_HARD_LIMIT_MS) {
        printf("Q3EV,hard_timeout,t=%lu,x=%.2f,v=%.2f\r\n",
               (unsigned long)(now - q3_start_ms),
               q3_vision_position_cm, q3_vision_speed_cm_s);
        q3_enter_safe_level(Q3_TIMEOUT);
        return;
    }

    if (now - q3_start_ms > Q3_TOTAL_LIMIT_MS
        && q3_state != Q3_HOLD_NEGATIVE
        && !q3_overtime_reported) {
        q3_overtime_reported = 1U;
        printf("Q3EV,overtime,t=%lu,x=%.2f,v=%.2f\r\n",
               (unsigned long)(now - q3_start_ms),
               q3_vision_position_cm, q3_vision_speed_cm_s);
    }
    if (q3_state == Q3_TIMEOUT) {
        q3_beam_command_effort(0.0f);
        return;
    }

    error = q3_target_cm - q3_vision_position_cm;
    q3_predicted_position_cm = q3_predict_position();
    effective_effort = 0.0f;

    if (q3_state == Q3_TO_POSITIVE) {
        if (q3_phase == Q3_PHASE_POS_ACCEL && vision_updated) {
            /* Confirm real forward motion, not a noisy position step. */
            if (q3_vision_speed_cm_s >= Q3_POS_BREAKAWAY_SPEED) {
                if (q3_pos_motion_frames < Q3_MOTION_CONFIRM_FRAMES)
                    q3_pos_motion_frames++;
            } else {
                q3_pos_motion_frames = 0U;
            }
        }

        if (q3_vision_position_cm >= Q3_POSITIVE_ENTRY_CM) {
            printf("Q3EV,pos_reached,t=%lu,x=%.2f,v=%.2f\r\n",
                   (unsigned long)(now - q3_start_ms),
                   q3_vision_position_cm, q3_vision_speed_cm_s);
            q3_state = Q3_TO_NEGATIVE;
            q3_phase = Q3_PHASE_NEG_ACCEL;
            q3_phase_start_ms = now;
            q3_set_target(BALL_TARGET_NEGATIVE_CM);
            effective_effort = Q3_NEG_ACCEL_EFFORT_DEG;
        } else {
            if (q3_phase == Q3_PHASE_POS_ACCEL
                && q3_pos_motion_frames >= Q3_MOTION_CONFIRM_FRAMES) {
                /* Remove the breakaway tilt first; brake on prediction. */
                q3_phase = Q3_PHASE_POS_COAST;
                q3_phase_start_ms = now;
                printf("Q3EV,pos_moving,t=%lu,x=%.2f,v=%.2f,u=%.1f\r\n",
                       (unsigned long)(now - q3_start_ms),
                       q3_vision_position_cm, q3_vision_speed_cm_s,
                       q3_pos_breakaway_effort_deg);
            } else if (q3_phase == Q3_PHASE_POS_COAST
                       && q3_predicted_position_cm >= Q3_POS_BRAKE_PRED_CM
                       && q3_vision_speed_cm_s >= Q3_POS_BREAKAWAY_SPEED) {
                q3_phase = Q3_PHASE_POS_BRAKE;
                q3_phase_start_ms = now;
                printf("Q3EV,pos_brake,t=%lu,x=%.2f,v=%.2f,p=%.2f\r\n",
                       (unsigned long)(now - q3_start_ms),
                       q3_vision_position_cm, q3_vision_speed_cm_s,
                       q3_predicted_position_cm);
            } else if (q3_phase == Q3_PHASE_POS_ACCEL
                       && (int32_t)(now - q3_pos_breakaway_step_ms) >= 0) {
                q3_pos_breakaway_effort_deg += Q3_POS_BREAKAWAY_STEP_DEG;
                if (q3_pos_breakaway_effort_deg
                    > Q3_POS_BREAKAWAY_MAX_DEG)
                    q3_pos_breakaway_effort_deg =
                        Q3_POS_BREAKAWAY_MAX_DEG;
                q3_pos_breakaway_step_ms =
                    now + Q3_POS_BREAKAWAY_STEP_MS;
                printf("Q3EV,pos_unstick,t=%lu,x=%.2f,u=%.1f\r\n",
                       (unsigned long)(now - q3_start_ms),
                       q3_vision_position_cm,
                       q3_pos_breakaway_effort_deg);
            } else if ((q3_phase == Q3_PHASE_POS_COAST
                        || q3_phase == Q3_PHASE_POS_BRAKE)
                       && q3_vision_position_cm < Q3_POSITIVE_ENTRY_CM
                       && q3_vision_speed_cm_s <= 0.2f
                       && now - q3_phase_start_ms >= 200U) {
                q3_phase = Q3_PHASE_POS_ACCEL;
                q3_phase_start_ms = now;
                q3_pos_breakaway_effort_deg = Q3_POS_ACCEL_EFFORT_DEG;
                q3_pos_breakaway_step_ms =
                    now + Q3_POS_BREAKAWAY_STEP_MS;
                q3_pos_motion_frames = 0U;
            }

            effective_effort =
                (q3_phase == Q3_PHASE_POS_BRAKE)
                ? Q3_POS_BRAKE_EFFORT_DEG
                : ((q3_phase == Q3_PHASE_POS_COAST)
                   ? 0.0f : q3_pos_breakaway_effort_deg);
        }
    } else if (q3_state == Q3_TO_NEGATIVE) {
        actual_effort = (m2006_motor.pos_actual_deg
                         - ball_motor_center_deg)
                      / ball_beam_direction;
        if (q3_phase == Q3_PHASE_NEG_ACCEL
            && ((q3_predicted_position_cm <= Q3_NEG_BRAKE_PRED_CM
                 && q3_vision_speed_cm_s <= Q3_NEG_BRAKE_ENTRY_SPEED)
                || (q3_vision_position_cm <= -3.0f
                    && q3_vision_speed_cm_s <= Q3_NEG_BRAKE_SPEED_CM_S)
                || now - q3_phase_start_ms
                   >= Q3_NEG_ACCEL_MAX_MS)) {
            q3_phase = Q3_PHASE_NEG_BRAKE;
            q3_phase_start_ms = now;
            printf("Q3EV,neg_brake,t=%lu,x=%.2f,v=%.2f,p=%.2f,a=%.1f\r\n",
                   (unsigned long)(now - q3_start_ms),
                   q3_vision_position_cm, q3_vision_speed_cm_s,
                   q3_predicted_position_cm,
                   m2006_motor.pos_actual_deg - ball_motor_center_deg);
        } else if (q3_phase == Q3_PHASE_NEG_BRAKE
                   && now - q3_phase_start_ms
                      >= Q3_NEG_BRAKE_MIN_MS
                   && ((q3_vision_position_cm
                        <= Q3_NEG_CAPTURE_POSITION_CM
                        && (actual_effort
                            >= Q3_NEG_CAPTURE_ACTUATOR_DEG
                            || q3_vision_speed_cm_s
                               >= Q3_NEG_CAPTURE_SPEED_CM_S))
                       || now - q3_phase_start_ms
                          >= Q3_NEG_BRAKE_MAX_MS)) {
            q3_phase = Q3_PHASE_NEG_CAPTURE;
            q3_phase_start_ms = now;
            printf("Q3EV,capture,t=%lu,x=%.2f,v=%.2f,a=%.1f\r\n",
                   (unsigned long)(now - q3_start_ms),
                   q3_vision_position_cm, q3_vision_speed_cm_s,
                   m2006_motor.pos_actual_deg - ball_motor_center_deg);
        }

        if (fabsf(error) <= Q3_NEGATIVE_TOLERANCE_CM
            && fabsf(q3_vision_speed_cm_s) <= Q3_SETTLE_SPEED_CM_S) {
            effective_effort = 0.0f;
            if (q3_in_tolerance_since_ms == 0U)
                q3_in_tolerance_since_ms = now;
            else if (now - q3_in_tolerance_since_ms
                     >= Q3_NEGATIVE_SETTLE_MS) {
                q3_state = Q3_HOLD_NEGATIVE;
                q3_phase = Q3_PHASE_NONE;
                q3_in_tolerance_since_ms = 0U;
                printf("q3_complete,time=%lu,pos=%.2f,speed=%.2f\r\n",
                       (unsigned long)(now - q3_start_ms),
                       q3_vision_position_cm, q3_vision_speed_cm_s);
            }
        } else {
            q3_in_tolerance_since_ms = 0U;
            if (q3_phase == Q3_PHASE_NEG_ACCEL) {
                effective_effort = Q3_NEG_ACCEL_EFFORT_DEG;
            } else if (q3_phase == Q3_PHASE_NEG_BRAKE) {
                effective_effort = Q3_NEG_BRAKE_EFFORT_DEG;
            } else {
                if (now < q3_hold_pulse_until_ms) {
                    if (q3_vision_speed_cm_s
                        <= Q3_CAPTURE_NUDGE_STOP_SPEED) {
                        q3_hold_pulse_until_ms = now;
                        q3_hold_cooldown_until_ms =
                            now + Q3_CAPTURE_NUDGE_WAIT_MS;
                        effective_effort = 0.0f;
                        printf("Q3EV,neg_nudge_release,t=%lu,x=%.2f,v=%.2f\r\n",
                               (unsigned long)(now - q3_start_ms),
                               q3_vision_position_cm,
                               q3_vision_speed_cm_s);
                    } else {
                        effective_effort = q3_hold_pulse_effort_deg;
                    }
                } else if (now < q3_hold_cooldown_until_ms) {
                    effective_effort = 0.0f;
                } else if (fabsf(q3_vision_speed_cm_s)
                           < Q3_CAPTURE_NUDGE_SPEED_CM_S
                           && now - q3_phase_start_ms
                              >= Q3_CAPTURE_NUDGE_DELAY_MS
                           && q3_vision_position_cm
                              > Q3_CAPTURE_NUDGE_POS_CM
                           && q3_vision_position_cm
                              <= Q3_CAPTURE_NUDGE_MAX_POS_CM) {
                    q3_hold_pulse_effort_deg =
                        Q3_CAPTURE_NUDGE_EFFORT_DEG;
                    q3_hold_pulse_until_ms = now + Q3_CAPTURE_NUDGE_MS;
                    q3_hold_cooldown_until_ms =
                        q3_hold_pulse_until_ms + Q3_CAPTURE_NUDGE_WAIT_MS;
                    effective_effort = q3_hold_pulse_effort_deg;
                    printf("Q3EV,neg_nudge,t=%lu,x=%.2f,v=%.2f\r\n",
                           (unsigned long)(now - q3_start_ms),
                           q3_vision_position_cm, q3_vision_speed_cm_s);
                } else {
                    hold_signal = Q3_CAPTURE_KP
                                  * (Q3_CAPTURE_TARGET_CM
                                     - q3_vision_position_cm)
                                - Q3_CAPTURE_KD
                                  * q3_vision_speed_cm_s
                                - Q3_CAPTURE_ACTUATOR_K
                                  * actual_effort;
                    effective_effort = hold_signal;
                    if (effective_effort > Q3_CAPTURE_BRAKE_MAX_DEG)
                        effective_effort = Q3_CAPTURE_BRAKE_MAX_DEG;
                    if (effective_effort < -Q3_CAPTURE_EFFORT_MAX_DEG)
                        effective_effort = -Q3_CAPTURE_EFFORT_MAX_DEG;
                }
            }
        }
    } else if (q3_state == Q3_HOLD_NEGATIVE) {
        /*
         * Near -5 cm the linkage dead zone makes a small continuous PID
         * ineffective.  Use a short full-authority pulse, then return to
         * level and observe during a cooldown interval.
         */
        if (now < q3_hold_pulse_until_ms) {
            effective_effort = q3_hold_pulse_effort_deg;
            q3_phase = Q3_PHASE_HOLD_PULSE;
        } else if (now < q3_hold_cooldown_until_ms) {
            effective_effort = 0.0f;
            q3_phase = Q3_PHASE_NONE;
        } else {
            hold_signal = error
                        - Q3_HOLD_PREDICT_TIME_S
                          * q3_vision_speed_cm_s;
            if (fabsf(error) <= Q3_HOLD_DEADBAND_CM) {
                effective_effort =
                    q3_hold_lookup_effort(q3_vision_position_cm);
                q3_phase = Q3_PHASE_NONE;
            } else if (fabsf(hold_signal) >= 0.35f) {
                q3_hold_pulse_effort_deg =
                    (hold_signal > 0.0f)
                    ? Q3_POS_ACCEL_EFFORT_DEG
                    : Q3_CAPTURE_NUDGE_NEG_DEG;
                q3_hold_pulse_until_ms = now
                    + (((hold_signal < 0.0f
                          && q3_vision_position_cm
                             > Q3_CAPTURE_NUDGE_POS_CM)
                         || (hold_signal > 0.0f
                             && q3_vision_position_cm
                                < BALL_TARGET_NEGATIVE_CM
                                  - Q3_NEGATIVE_TOLERANCE_CM))
                       ? Q3_HOLD_RECOVERY_PULSE_MS
                       : Q3_HOLD_PULSE_MS);
                q3_hold_cooldown_until_ms =
                    q3_hold_pulse_until_ms + Q3_HOLD_COOLDOWN_MS;
                effective_effort = q3_hold_pulse_effort_deg;
                q3_phase = Q3_PHASE_HOLD_PULSE;
            } else {
                effective_effort = 0.0f;
                q3_phase = Q3_PHASE_NONE;
            }
        }
    } else {
        effective_effort = 0.0f;
    }

    if (q3_phase == Q3_PHASE_NEG_CAPTURE
        && (int32_t)(now - q3_trace_next_ms) >= 0) {
        printf("Q3TR,t=%lu,x=%.2f,v=%.2f,u=%.1f,a=%.1f\r\n",
               (unsigned long)(now - q3_start_ms),
               q3_vision_position_cm, q3_vision_speed_cm_s,
               effective_effort,
               m2006_motor.pos_actual_deg - ball_motor_center_deg);
        q3_trace_next_ms = now + 250U;
    }

    q3_beam_command_effort(effective_effort);
    vision_updated = 0U;
}

static void q3_print_status(void)
{
    uint32_t now = HAL_GetTick();

    printf("Q3,%lu,%u,%.2f,%.2f,%.2f,%.2f,%u,%lu,%.3f,%u,%.2f,%.2f\r\n",
           (unsigned long)((q3_state == Q3_IDLE) ? 0U : now - q3_start_ms),
           (unsigned int)q3_state,
           q3_target_cm,
           q3_vision_position_cm,
           q3_vision_speed_cm_s,
           beam_angle_cmd_deg,
           vision_found,
           (unsigned long)(now - vision_last_rx_ms),
           m2006_motor.pos_actual_deg,
           (unsigned int)q3_phase,
           q3_predicted_position_cm,
           q3_last_effort_deg);
}

static uint8_t q4_start(void)
{
    uint32_t now = HAL_GetTick();

    if (!control_mode_can_enter(CONTROL_MODE_Q4))
        return 0U;
    if (q4_state != Q4_IDLE)
        return 1U; /* already running: keep the latched neutral, ignore restart */
    if (q3_state != Q3_IDLE)
        return 0U;
    if (vision_last_sample_ms == 0U
        || now - vision_last_sample_ms >= VISION_LEVEL_AFTER_MS)
        return 0U;
    if (!m2006_motor.position_zero_valid)
        return 0U;
    if (fabsf(vision_position_cm - q4_target_cm) > Q4_START_TOLERANCE_CM)
        return 0U;

    /* Same neutral capture as q3: operator has leveled the beam and
     * placed the ball at O, so latch the live motor angle as center. */
    ball_motor_center_deg = m2006_motor.pos_actual_deg;
    /* Car launch needs sustained tilt to cancel acceleration. */
    if (ball_beam_angle_max_deg < Q4_ANGLE_CAP_DEG)
        ball_beam_angle_max_deg = Q4_ANGLE_CAP_DEG;
    control_mode_acquire(CONTROL_MODE_Q4);
    motor_output_enabled = 1U;
    q4_state = Q4_RUN;
    q4_phase = Q4_PHASE_PD;
    q4_start_ms = now;
    beam_angle_cmd_deg = ball_motor_center_deg;
    vision_speed_cm_s = 0.0f;
    q4_last_effort_deg = 0.0f;
    q4_pulse_effort_deg = 0.0f;
    q4_still_since_ms = 0U;
    q4_pulse_start_ms = 0U;
    q4_pulse_start_pos_cm = 0.0f;
    q4_cooldown_until_ms = 0U;
    task_pause(1); /* polling printf introduces multi-ms control jitter */
    return 1U;
}

static void q4_stop(void)
{
    q4_state = Q4_IDLE;
    q4_phase = Q4_PHASE_NONE;

    /* A non-owner stop command must not disturb another active mode. */
    if (active_control_mode != CONTROL_MODE_Q4)
        return;

    beam_angle_cmd_deg = m2006_motor.pos_actual_deg;
    motor_output_enabled = 0U;
    m2006_stop(&m2006_motor);
    set_motor_current(0, 0, 0, 0);
    task_resume(1);
    control_mode_release(CONTROL_MODE_Q4);
}

static void q4_control_task(void)
{
    float error;
    float signal;
    float effort;
    float requested_angle;
    float angle_difference;
    uint32_t now;

    if (q4_state == Q4_IDLE)
        return;

    now = HAL_GetTick();
    if (vision_last_sample_ms == 0U
        || now - vision_last_sample_ms >= VISION_TIMEOUT_MS) {
        /*
         * Camera outage during question 4: do NOT kill the motor.
         * Hold the beam level (position loop stays engaged) so the ball
         * rolls as little as possible, and auto-resume the balance loop
         * as soon as fresh vision data returns.  Vibration on a moving
         * car makes short dropouts normal; latching a fault here would
         * leave the ball rolling uncontrolled for the rest of the run.
         */
        q4_state = Q4_VISION_LOST;
        q4_phase = Q4_PHASE_NONE;
        q4_pulse_start_ms = 0U;
        q4_cooldown_until_ms = 0U;
        q4_still_since_ms = 0U;
        beam_angle_cmd_deg = ball_motor_center_deg;
        motor_output_enabled = 1U;
        m2006_motor.pos_target_deg = beam_angle_cmd_deg;
        m2006_motor.position_enable = 1U;
        m2006_motor.position_at_target = 0U;
        return;
    }
    if (q4_state == Q4_VISION_LOST) {
        /* Vision recovered: resume balancing from the current state. */
        q4_state = Q4_RUN;
        q4_phase = Q4_PHASE_PD;
        q4_still_since_ms = 0U;
        vision_speed_cm_s = 0.0f;
    }

    /* Short detection dropouts: slew the beam toward level and wait,
     * identical to the q3 safety behavior. */
    if (now - vision_last_sample_ms >= VISION_LEVEL_AFTER_MS) {
        angle_difference = ball_motor_center_deg - beam_angle_cmd_deg;
        if (angle_difference > Q4_BEAM_SLEW_DEG_PER_STEP)
            beam_angle_cmd_deg += Q4_BEAM_SLEW_DEG_PER_STEP;
        else if (angle_difference < -Q4_BEAM_SLEW_DEG_PER_STEP)
            beam_angle_cmd_deg -= Q4_BEAM_SLEW_DEG_PER_STEP;
        else
            beam_angle_cmd_deg = ball_motor_center_deg;

        q4_last_effort_deg = 0.0f;
        m2006_motor.pos_target_deg = beam_angle_cmd_deg;
        m2006_motor.position_enable = 1U;
        m2006_motor.position_at_target = 0U;
        vision_updated = 0U;
        return;
    }

    error = q4_target_cm - vision_position_cm;
    effort = 0.0f;

    if (q4_pulse_start_ms != 0U) {
        /*
         * Movement-terminated stiction pulse: hold full effort until the
         * ball actually breaks free (speed or displacement detected),
         * with a hard cap.  Fixed-width pulses proved unable to escape
         * local sticky spots on the groove.
         */
        uint32_t pulse_elapsed = now - q4_pulse_start_ms;

        if (pulse_elapsed >= Q4_PULSE_MIN_MS
            && (fabsf(vision_speed_cm_s) > Q4_PULSE_BREAK_SPEED
                || fabsf(vision_position_cm - q4_pulse_start_pos_cm)
                   > Q4_PULSE_BREAK_CM)) {
            q4_pulse_start_ms = 0U;
            q4_cooldown_until_ms = now + Q4_COOLDOWN_MS;
            q4_phase = Q4_PHASE_COOLDOWN;
        } else if (pulse_elapsed >= Q4_PULSE_MAX_MS) {
            q4_pulse_start_ms = 0U;
            q4_cooldown_until_ms = now + Q4_COOLDOWN_MS;
            q4_phase = Q4_PHASE_COOLDOWN;
        } else {
            effort = q4_pulse_effort_deg;
            q4_phase = Q4_PHASE_PULSE;
        }
    } else if (now < q4_cooldown_until_ms) {
        /*
         * Active damping right after a stiction pulse: bleed off the
         * kick momentum so the ball does not fly past the target and
         * trigger another pulse on the far side (limit-cycle pumping).
         */
        effort = -Q4_BRAKE_KD * vision_speed_cm_s;
        if (effort > Q4_BRAKE_MAX_DEG)
            effort = Q4_BRAKE_MAX_DEG;
        if (effort < -Q4_BRAKE_MAX_DEG)
            effort = -Q4_BRAKE_MAX_DEG;
        q4_phase = Q4_PHASE_COOLDOWN;
        q4_still_since_ms = 0U;
    } else {
        q4_phase = Q4_PHASE_PD;

        /* Ball at rest inside the tolerance band: keep the beam level. */
        if (fabsf(error) <= Q4_DEADBAND_CM
            && fabsf(vision_speed_cm_s) <= Q4_SPEED_DEADBAND) {
            q4_still_since_ms = 0U;
        } else {
            /*
             * Two-zone gain scheduling.  Far from O the loop needs full
             * authority to catch the ball quickly (car launch).  Near O
             * the 0.3 s camera delay turns high gains into a sustained
             * limit cycle, so blend to gentle gains inside Q4_NEAR_CM.
             */
            float blend = fabsf(error) / Q4_NEAR_CM;
            float kp_eff;
            float kd_eff;
            float max_eff;

            if (blend > 1.0f) blend = 1.0f;
            kp_eff = Q4_KP_NEAR + (q4_kp - Q4_KP_NEAR) * blend;
            kd_eff = Q4_KD_NEAR + (q4_kd - Q4_KD_NEAR) * blend;
            max_eff = Q4_MAX_NEAR_DEG
                      + (q4_effort_max_deg - Q4_MAX_NEAR_DEG) * blend;

            signal = kp_eff * error - kd_eff * vision_speed_cm_s;
            effort = signal;
            if (effort > max_eff)
                effort = max_eff;
            if (effort < -max_eff)
                effort = -max_eff;

            /*
             * Linkage dead zone: a stalled ball outside the deadband never
             * responds to small continuous effort.  After Q4_STALL_MS of
             * no motion, fire one full-authority pulse, then cool down.
             */
            if (fabsf(vision_speed_cm_s) < 0.25f
                && fabsf(error) > 0.80f) {
                if (q4_still_since_ms == 0U)
                    q4_still_since_ms = now;
                else if (now - q4_still_since_ms >= Q4_STALL_MS) {
                    q4_pulse_effort_deg =
                        (error > 0.0f)
                        ? Q4_PULSE_EFFORT_DEG
                        : -Q4_PULSE_EFFORT_DEG;
                    q4_pulse_start_ms = now;
                    q4_pulse_start_pos_cm = vision_position_cm;
                    q4_still_since_ms = 0U;
                    effort = q4_pulse_effort_deg;
                    q4_phase = Q4_PHASE_PULSE;
                }
            } else {
                q4_still_since_ms = 0U;
            }
        }
    }

    q4_last_effort_deg = effort;
    requested_angle = ball_motor_center_deg
                    + ball_beam_direction * effort;
    if (requested_angle
        > ball_motor_center_deg + ball_beam_angle_max_deg)
        requested_angle = ball_motor_center_deg + ball_beam_angle_max_deg;
    if (requested_angle
        < ball_motor_center_deg - ball_beam_angle_max_deg)
        requested_angle = ball_motor_center_deg - ball_beam_angle_max_deg;

    angle_difference = requested_angle - beam_angle_cmd_deg;
    if (angle_difference > Q4_BEAM_SLEW_DEG_PER_STEP)
        beam_angle_cmd_deg += Q4_BEAM_SLEW_DEG_PER_STEP;
    else if (angle_difference < -Q4_BEAM_SLEW_DEG_PER_STEP)
        beam_angle_cmd_deg -= Q4_BEAM_SLEW_DEG_PER_STEP;
    else
        beam_angle_cmd_deg = requested_angle;

    m2006_motor.pos_target_deg = beam_angle_cmd_deg;
    m2006_motor.position_enable = 1U;
    m2006_motor.position_at_target = 0U;
    vision_updated = 0U;
}

static void q4_print_status(void)
{
    uint32_t now = HAL_GetTick();

    printf("Q4,%lu,%u,%.2f,%.2f,%.2f,%u,%lu,%.3f,%u,%.2f\r\n",
           (unsigned long)((q4_state == Q4_IDLE) ? 0U : now - q4_start_ms),
           (unsigned int)q4_state,
           vision_position_cm,
           vision_speed_cm_s,
           beam_angle_cmd_deg,
           vision_found,
           (unsigned long)(now - vision_last_sample_ms),
           m2006_motor.pos_actual_deg,
           (unsigned int)q4_phase,
           q4_last_effort_deg);
}

static void camera_print_status(void)
{
    printf("CAM,%lu,%u,%u,%lu,%lu,%lu,%lu,%u,%02X,%08lX,%02lX\r\n",
           (unsigned long)camera_rx_total,
           (unsigned int)camera_rx_head,
           (unsigned int)camera_rx_tail,
           (unsigned long)camera_rx_overflow,
           (unsigned long)vision_valid_line_total,
           (unsigned long)vision_invalid_line_total,
           (unsigned long)camera_uart_error_total,
           (unsigned int)vision_line_index,
           (unsigned int)camera_last_byte,
           (unsigned long)camera_uart_last_error,
           (unsigned long)huart6.RxState);
}

static void camera_dump_recent(void)
{
    uint8_t i;
    uint8_t head = camera_recent_head;

    printf("CAMHEX");
    for (i = 0U; i < CAMERA_RECENT_SIZE; i++) {
        uint8_t index = (uint8_t)((head + i) % CAMERA_RECENT_SIZE);
        printf(",%02X", camera_recent[index]);
    }
    printf("\r\n");
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t i;

    if (huart->Instance == USART1) {
        if (m2006_rx_byte == '\r' || m2006_rx_byte == '\n') {
            if (m2006_rx_index > 0 && !m2006_cmd_ready) {
                for (i = 0; i < m2006_rx_index; i++)
                    m2006_cmd_buf[i] = m2006_rx_build[i];
                m2006_cmd_buf[m2006_rx_index] = '\0';
                m2006_cmd_ready = 1;
            }
            m2006_rx_index = 0;
        } else if (m2006_rx_index < M2006_CMD_BUF_SIZE - 1) {
            m2006_rx_build[m2006_rx_index++] = (char)m2006_rx_byte;
        }

        HAL_UART_Receive_IT(&huart1, &m2006_rx_byte, 1);
    } else if (huart->Instance == USART6) {
        uint16_t next =
            (uint16_t)((camera_rx_head + 1U) % CAMERA_RX_BUF_SIZE);

        camera_rx_total++;
        camera_last_byte = camera_rx_byte;
        camera_recent[camera_recent_head] = camera_rx_byte;
        camera_recent_head =
            (uint8_t)((camera_recent_head + 1U) % CAMERA_RECENT_SIZE);
        if (next != camera_rx_tail) {
            camera_rx_buf[camera_rx_head] = camera_rx_byte;
            camera_rx_head = next;
        } else {
            camera_rx_overflow++;
        }

        HAL_UART_Receive_IT(&huart6, &camera_rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
        HAL_UART_Receive_IT(&huart1, &m2006_rx_byte, 1);
    else if (huart->Instance == USART6) {
        camera_uart_error_total++;
        camera_uart_last_error = huart->ErrorCode;
        HAL_UART_Receive_IT(&huart6, &camera_rx_byte, 1);
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_CAN1_Init();
    MX_USART1_UART_Init();
    MX_USART6_UART_Init();
    MX_TIM4_Init();

    can_user_init(&hcan1);
    m2006_init(&m2006_motor);

    task_sched_init();
    task_add(0, m2006_control_task, 1);
    task_add(1, m2006_print_task, 100);
    task_add(2, vision_parse_task, 1);
    task_add(3, q3_control_task, 10);
    task_add(4, q4_control_task, 10);

    HAL_TIM_Base_Start_IT(&htim4);
    HAL_UART_Receive_IT(&huart1, &m2006_rx_byte, 1);
    HAL_UART_Receive_IT(&huart6, &camera_rx_byte, 1);

    printf("M2006 position control ready. Send q3/q4 to start question 3/4.\r\n");

    while (1)
    {
        task_sched_run();
        if (m2006_cmd_ready) {
            m2006_parse_cmd();
            m2006_cmd_ready = 0;
        }
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 6;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
        Error_Handler();

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
        Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
