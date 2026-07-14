/**
 * @file    mpu6050.h
 * @brief   MPU6050 六轴 IMU 驱动（加速度计 + 陀螺仪）
 * @note    适配 MSPM0G3507，I2C1 (PA16 SDA, PA17 SCL)
 *          接口保持 handle 风格，main.c / car_control.c 无需改动
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

/* ========== I2C 地址（7-bit，MSPM0 DriverLib 规范） ========== */
#define MPU6050_ADDR        0x68

/* ========== 寄存器地址 ========== */
#define SMPLRT_DIV_REG      0x19
#define CONFIG              0x1A
#define GYRO_CONFIG_REG     0x1B
#define ACCEL_CONFIG_REG    0x1C
#define ACCEL_XOUT_H_REG    0x3B
#define TEMP_OUT_H_REG      0x41
#define GYRO_XOUT_H_REG     0x43
#define PWR_MGMT_1_REG      0x6B
#define PWR_MGMT_2_REG      0x6C
#define WHO_AM_I_REG        0x75

/* MPU 安装偏移补偿量（Y 轴方向，单位米） */
#define RY_OFFSET           0.06f

/* ========== 数据类型 ========== */
typedef struct {
    float roll;
    float pitch;
    float yaw;
} MPU6050_Attitude_t;

typedef struct {
    uint32_t diag_read_total;
    uint32_t diag_read_fail;

    /* 陀螺仪零偏校准结果 */
    float    gx_offset;
    float    gy_offset;
    float    gz_offset;
    uint8_t  calibrated;

    /* 互补滤波器状态（跨次调用保持） */
    float    roll;
    float    pitch;
    float    yaw;
} MPU6050_Handle_t;

/* ========== API ========== */
bool MPU6050_Init(MPU6050_Handle_t *handle);
void MPU6050_UpdateAttitude(MPU6050_Handle_t *handle,
                            volatile MPU6050_Attitude_t *attitude,
                            float dt);

#endif /* MPU6050_H */
							