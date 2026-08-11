#ifndef ATTITUDE_H
#define ATTITUDE_H

#include "struct_typedef.h"

/* 传感器安装旋转矩阵（默认单位阵，按实际安装方向修改） */
#define BMI088_BOARD_INSTALL_SPIN_MATRIX \
    {1.0f, 0.0f, 0.0f},                 \
    {0.0f, 1.0f, 0.0f},                 \
    {0.0f, 0.0f, 1.0f}

#define IST8310_BOARD_INSTALL_SPIN_MATRIX \
    {1.0f, 0.0f, 0.0f},                  \
    {0.0f, 1.0f, 0.0f},                  \
    {0.0f, 0.0f, 1.0f}

/* 欧拉角索引 */
#define INS_YAW_ADDRESS_OFFSET   0
#define INS_PITCH_ADDRESS_OFFSET 1
#define INS_ROLL_ADDRESS_OFFSET  2

#define INS_GYRO_X_ADDRESS_OFFSET 0
#define INS_GYRO_Y_ADDRESS_OFFSET 1
#define INS_GYRO_Z_ADDRESS_OFFSET 2

#define INS_ACCEL_X_ADDRESS_OFFSET 0
#define INS_ACCEL_Y_ADDRESS_OFFSET 1
#define INS_ACCEL_Z_ADDRESS_OFFSET 2

#define INS_MAG_X_ADDRESS_OFFSET 0
#define INS_MAG_Y_ADDRESS_OFFSET 1
#define INS_MAG_Z_ADDRESS_OFFSET 2

/* 传感器原始数据（经旋转矩阵+偏置校准后） */
extern fp32 INS_gyro[3];
extern fp32 INS_accel[3];
extern fp32 INS_mag[3];
extern fp32 INS_quat[4];
extern fp32 INS_angle[3];      /* yaw, pitch, roll 单位 rad */

/* 兼容旧接口：单位度 */
extern fp32 attitude_pitch;
extern fp32 attitude_roll;
extern fp32 attitude_yaw;

void Attitude_Init(void);
void Attitude_Update(fp32 gyro[3], fp32 accel[3], fp32 mag[3]);

/* 陀螺零漂校准 */
void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count);
void INS_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count);
void INS_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3]);

/* 数据获取函数 */
const fp32 *get_INS_quat_point(void);
const fp32 *get_INS_angle_point(void);
const fp32 *get_gyro_data_point(void);
const fp32 *get_accel_data_point(void);
const fp32 *get_mag_data_point(void);

#endif
