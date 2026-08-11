#include "attitude.h"
#include "AHRS.h"
#include "AHRS_MiddleWare.h"
#include "arm_math.h"
#include "user_lib.h"
#include "BMI088driver.h"
#include "ist8310driver.h"
#include "main.h"

#define RAD_TO_DEG   57.29578f

/* 安装旋转矩阵 */
static fp32 gyro_scale_factor[3][3]  = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
static fp32 gyro_offset[3];
static fp32 gyro_cali_offset[3];

static fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
static fp32 accel_offset[3];

static fp32 mag_scale_factor[3][3]   = {IST8310_BOARD_INSTALL_SPIN_MATRIX};
static fp32 mag_offset[3];

/* INS 核心数据 */
fp32 INS_gyro[3]  = {0.0f, 0.0f, 0.0f};
fp32 INS_accel[3] = {0.0f, 0.0f, 0.0f};
fp32 INS_mag[3]   = {0.0f, 0.0f, 0.0f};
fp32 INS_quat[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f};  /* yaw, pitch, roll 单位 rad */

/* 兼容旧接口：单位度 */
fp32 attitude_pitch = 0;
fp32 attitude_roll  = 0;
fp32 attitude_yaw   = 0;

/* 加速度计三阶低通滤波 */
static fp32        accel_fliter_1[3] = {0.0f, 0.0f, 0.0f};
static fp32        accel_fliter_2[3] = {0.0f, 0.0f, 0.0f};
static fp32        accel_fliter_3[3] = {0.0f, 0.0f, 0.0f};
static const fp32  fliter_num[3] = {1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};

static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3],
                           const fp32 bmi088_gyro[3], const fp32 bmi088_accel[3],
                           const fp32 ist8310_mag[3]);

static uint32_t last_tick;

void Attitude_Init(void)
{
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];

    fp32 gyro[3], accel[3], mag[3], temp;
    BMI088_read(gyro, accel, &temp);
    ist8310_read_mag(mag);

    imu_cali_slove(INS_gyro, INS_accel, INS_mag, gyro, accel, mag);

    AHRS_init(INS_quat, INS_accel, INS_mag);

    accel_fliter_1[0] = accel_fliter_2[0] = accel_fliter_3[0] = INS_accel[0];
    accel_fliter_1[1] = accel_fliter_2[1] = accel_fliter_3[1] = INS_accel[1];
    accel_fliter_1[2] = accel_fliter_2[2] = accel_fliter_3[2] = INS_accel[2];

    attitude_pitch = 0;
    attitude_roll  = 0;
    attitude_yaw   = 0;

    last_tick = HAL_GetTick();
}

void Attitude_Update(fp32 gyro[3], fp32 accel[3], fp32 mag[3])
{
    uint32_t now = HAL_GetTick();
    fp32 dt = (fp32)(now - last_tick) * 0.001f;
    if (dt < 0.0001f) dt = 0.001f;
    if (dt > 0.05f)   dt = 0.001f;   /* 限幅防止溢出 */
    last_tick = now;

    /* 1. 旋转矩阵校准 + 零漂补偿 */
    imu_cali_slove(INS_gyro, INS_accel, INS_mag, gyro, accel, mag);

    /* 2. 加速度计三阶低通滤波 */
    accel_fliter_1[0] = accel_fliter_2[0];
    accel_fliter_2[0] = accel_fliter_3[0];
    accel_fliter_3[0] = accel_fliter_2[0] * fliter_num[0] + accel_fliter_1[0] * fliter_num[1] + INS_accel[0] * fliter_num[2];

    accel_fliter_1[1] = accel_fliter_2[1];
    accel_fliter_2[1] = accel_fliter_3[1];
    accel_fliter_3[1] = accel_fliter_2[1] * fliter_num[0] + accel_fliter_1[1] * fliter_num[1] + INS_accel[1] * fliter_num[2];

    accel_fliter_1[2] = accel_fliter_2[2];
    accel_fliter_2[2] = accel_fliter_3[2];
    accel_fliter_3[2] = accel_fliter_2[2] * fliter_num[0] + accel_fliter_1[2] * fliter_num[1] + INS_accel[2] * fliter_num[2];

    /* 3. Mahony AHRS 更新 */
    AHRS_update(INS_quat, dt, INS_gyro, accel_fliter_3, INS_mag);

    /* 4. 提取欧拉角 (rad) */
    get_angle(INS_quat,
              INS_angle + INS_YAW_ADDRESS_OFFSET,
              INS_angle + INS_PITCH_ADDRESS_OFFSET,
              INS_angle + INS_ROLL_ADDRESS_OFFSET);

    /* 5. 转为度，兼容旧接口 */
    attitude_yaw   = INS_angle[INS_YAW_ADDRESS_OFFSET]   * RAD_TO_DEG;
    attitude_pitch = INS_angle[INS_PITCH_ADDRESS_OFFSET] * RAD_TO_DEG;
    attitude_roll  = INS_angle[INS_ROLL_ADDRESS_OFFSET]  * RAD_TO_DEG;
}

/**
 * @brief  传感器旋转矩阵变换 + 偏置补偿
 */
static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3],
                           const fp32 bmi088_gyro[3], const fp32 bmi088_accel[3],
                           const fp32 ist8310_mag[3])
{
    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i] = bmi088_gyro[0] * gyro_scale_factor[i][0]
                + bmi088_gyro[1] * gyro_scale_factor[i][1]
                + bmi088_gyro[2] * gyro_scale_factor[i][2]
                + gyro_offset[i];

        accel[i] = bmi088_accel[0] * accel_scale_factor[i][0]
                 + bmi088_accel[1] * accel_scale_factor[i][1]
                 + bmi088_accel[2] * accel_scale_factor[i][2]
                 + accel_offset[i];

        mag[i] = ist8310_mag[0] * mag_scale_factor[i][0]
               + ist8310_mag[1] * mag_scale_factor[i][1]
               + ist8310_mag[2] * mag_scale_factor[i][2]
               + mag_offset[i];
    }
}

/**
 * @brief  陀螺零漂指数收敛
 */
void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count)
{
    if (gyro_offset == NULL || gyro == NULL || offset_time_count == NULL)
        return;

    gyro_offset[0] = gyro_offset[0] - 0.0003f * gyro[0];
    gyro_offset[1] = gyro_offset[1] - 0.0003f * gyro[1];
    gyro_offset[2] = gyro_offset[2] - 0.0003f * gyro[2];
    (*offset_time_count)++;
}

void INS_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count)
{
    if (*time_count == 0)
    {
        gyro_offset[0] = gyro_cali_offset[0];
        gyro_offset[1] = gyro_cali_offset[1];
        gyro_offset[2] = gyro_cali_offset[2];
    }
    gyro_offset_calc(gyro_offset, INS_gyro, time_count);

    cali_offset[0] = gyro_offset[0];
    cali_offset[1] = gyro_offset[1];
    cali_offset[2] = gyro_offset[2];
    cali_scale[0] = 1.0f;
    cali_scale[1] = 1.0f;
    cali_scale[2] = 1.0f;
}

void INS_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3])
{
    gyro_cali_offset[0] = cali_offset[0];
    gyro_cali_offset[1] = cali_offset[1];
    gyro_cali_offset[2] = cali_offset[2];
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];
}

const fp32 *get_INS_quat_point(void)  { return INS_quat; }
const fp32 *get_INS_angle_point(void) { return INS_angle; }
const fp32 *get_gyro_data_point(void) { return INS_gyro; }
const fp32 *get_accel_data_point(void) { return INS_accel; }
const fp32 *get_mag_data_point(void)  { return INS_mag; }
