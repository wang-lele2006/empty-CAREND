/**
 * @file    mpu6050.c
 * @brief   MPU6050 I.MU driver for MSPM0G3507 (debug version)
 * @note    Algorithm from user's new code:
 *          - Auto gyro calibration in Init
 *          - Centrifugal compensation (RY_OFFSET model)
 *          - Complementary filter for roll/pitch/yaw
 *          I2C: MSPM0 DriverLib (DL_I2C_*)
 *          API compatible with old handle-style code
 */

#include "mpu6050.h"
#include "ti_msp_dl_config.h"
#include "uart_debug.h"
#include <math.h>

#define MPU6050_I2C_INST    I2C1
#define I2C_TIMEOUT         500000
#define GYRO_CALIB_SAMPLES  200

/* ========== Low-level I2C ========== */

static bool write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx_buf[2] = { reg, val };
    uint32_t timeout;

    DL_I2C_flushControllerTXFIFO(MPU6050_I2C_INST);
    DL_I2C_fillControllerTXFIFO(MPU6050_I2C_INST, tx_buf, 2);

    timeout = I2C_TIMEOUT;
    while (!(DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
             DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (--timeout == 0) return false;
    }

    DL_I2C_startControllerTransfer(MPU6050_I2C_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_TX, 2);

    timeout = I2C_TIMEOUT;
    while (DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
           DL_I2C_CONTROLLER_STATUS_BUSY_BUS) {
        if (--timeout == 0) return false;
    }

    timeout = I2C_TIMEOUT;
    while (!(DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
             DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (--timeout == 0) return false;
    }

    DL_I2C_flushControllerTXFIFO(MPU6050_I2C_INST);
    return true;
}

static bool read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint32_t timeout;

    DL_I2C_flushControllerTXFIFO(MPU6050_I2C_INST);
    DL_I2C_fillControllerTXFIFO(MPU6050_I2C_INST, &reg, 1);

    timeout = I2C_TIMEOUT;
    while (!(DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
             DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (--timeout == 0) return false;
    }

    DL_I2C_startControllerTransfer(MPU6050_I2C_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_TX, 1);

    timeout = I2C_TIMEOUT;
    while (DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
           DL_I2C_CONTROLLER_STATUS_BUSY_BUS) {
        if (--timeout == 0) return false;
    }

    timeout = I2C_TIMEOUT;
    while (!(DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
             DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (--timeout == 0) return false;
    }

    DL_I2C_flushControllerTXFIFO(MPU6050_I2C_INST);

    DL_I2C_flushControllerRXFIFO(MPU6050_I2C_INST);
    DL_I2C_startControllerTransfer(MPU6050_I2C_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_RX, len);

    for (uint8_t i = 0; i < len; i++) {
        timeout = I2C_TIMEOUT;
        while (DL_I2C_isControllerRXFIFOEmpty(MPU6050_I2C_INST)) {
            if (--timeout == 0) return false;
        }
        buf[i] = DL_I2C_receiveControllerData(MPU6050_I2C_INST);
    }

    timeout = I2C_TIMEOUT;
    while (DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
           DL_I2C_CONTROLLER_STATUS_BUSY_BUS) {
        if (--timeout == 0) return false;
    }

    timeout = I2C_TIMEOUT;
    while (!(DL_I2C_getControllerStatus(MPU6050_I2C_INST) &
             DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (--timeout == 0) return false;
    }

    return true;
}

/* ========== Gyro auto-calibration ========== */

static void calibrate_gyro(MPU6050_Handle_t *handle)
{
    float gx_sum = 0.0f, gy_sum = 0.0f, gz_sum = 0.0f;
    uint8_t raw[6];
    uint16_t valid = 0;

    for (uint16_t i = 0; i < GYRO_CALIB_SAMPLES; i++) {
        if (read_regs(GYRO_XOUT_H_REG, raw, 6)) {
            int16_t raw_x = (int16_t)((uint16_t)raw[0] << 8 | raw[1]);
            int16_t raw_y = (int16_t)((uint16_t)raw[2] << 8 | raw[3]);
            int16_t raw_z = (int16_t)((uint16_t)raw[4] << 8 | raw[5]);
            gx_sum += raw_x / 16.384f;
            gy_sum += raw_y / 16.384f;
            gz_sum += raw_z / 16.384f;
            valid++;
        }
        delay_cycles(32000 * 5);
    }

    if (valid > 0) {
        handle->gx_offset   = gx_sum / (float)valid;
        handle->gy_offset   = gy_sum / (float)valid;
        handle->gz_offset   = gz_sum / (float)valid;
        handle->calibrated  = 1;
    }
}

/* ========== API ========== */

bool MPU6050_Init(MPU6050_Handle_t *handle)
{
    handle->diag_read_total = 0;
    handle->diag_read_fail  = 0;
    handle->gx_offset       = 0.0f;
    handle->gy_offset       = 0.0f;
    handle->gz_offset       = 0.0f;
    handle->calibrated      = 0;
    handle->roll            = 0.0f;
    handle->pitch           = 0.0f;
    handle->yaw             = 0.0f;

    UART_SendString("MPU: start init\r\n");

    delay_cycles(32000 * 20);

    uint8_t id = 0;
    read_regs(WHO_AM_I_REG, &id, 1);
    UART_SendString("MPU: WHO_AM_I=0x");
    UART_SendHex(id);
    UART_SendString("\r\n");

    if (!write_reg(PWR_MGMT_1_REG, 0x01)) {
        UART_SendString("MPU: PWR_MGMT_1 FAIL\r\n");
        return false;
    }
    UART_SendString("MPU: PWR_MGMT_1 OK\r\n");

    if (!write_reg(CONFIG, 0x06)) {
        UART_SendString("MPU: CONFIG FAIL\r\n");
        return false;
    }
    UART_SendString("MPU: CONFIG OK\r\n");

    if (!write_reg(SMPLRT_DIV_REG, 0x09)) {
        UART_SendString("MPU: SMPLRT_DIV FAIL\r\n");
        return false;
    }
    UART_SendString("MPU: SMPLRT_DIV OK\r\n");

    if (!write_reg(ACCEL_CONFIG_REG, 0x18)) {
        UART_SendString("MPU: ACCEL_CONFIG FAIL\r\n");
        return false;
    }
    UART_SendString("MPU: ACCEL_CONFIG OK\r\n");

    if (!write_reg(GYRO_CONFIG_REG, 0x18)) {
        UART_SendString("MPU: GYRO_CONFIG FAIL\r\n");
        return false;
    }
    UART_SendString("MPU: GYRO_CONFIG OK\r\n");

    write_reg(PWR_MGMT_2_REG, 0x00);

    delay_cycles(32000 * 20);

    UART_SendString("MPU: start gyro calib\r\n");
    calibrate_gyro(handle);
    UART_SendString("MPU: calib done\r\n");

    return true;
}

void MPU6050_UpdateAttitude(MPU6050_Handle_t *handle,
                            volatile MPU6050_Attitude_t *attitude,
                            float dt)
{
    uint8_t raw[6];

    handle->diag_read_total++;

    if (!read_regs(ACCEL_XOUT_H_REG, raw, 6)) {
        handle->diag_read_fail++;
        return;
    }

    int16_t ax_raw = (int16_t)((uint16_t)raw[0] << 8 | raw[1]);
    int16_t ay_raw = (int16_t)((uint16_t)raw[2] << 8 | raw[3]);
    int16_t az_raw = (int16_t)((uint16_t)raw[4] << 8 | raw[5]);

    if (!read_regs(GYRO_XOUT_H_REG, raw, 6)) {
        handle->diag_read_fail++;
        return;
    }

    int16_t gx_raw = (int16_t)((uint16_t)raw[0] << 8 | raw[1]);
    int16_t gy_raw = (int16_t)((uint16_t)raw[2] << 8 | raw[3]);
    int16_t gz_raw = (int16_t)((uint16_t)raw[4] << 8 | raw[5]);

    float Ax = ax_raw / 2048.0f;
    float Ay = ay_raw / 2048.0f;
    float Az = az_raw / 2048.0f;

    float Gx = gx_raw / 16.384f;
    float Gy = gy_raw / 16.384f;
    float Gz = gz_raw / 16.384f;

    if (handle->calibrated) {
        Gx -= handle->gx_offset;
        Gy -= handle->gy_offset;
        Gz -= handle->gz_offset;
    }

    /* ---- deadband ---- */
    float gyro_deadband = 0.15f;
    if (fabsf(Gx) < gyro_deadband) Gx = 0.0f;
    if (fabsf(Gy) < gyro_deadband) Gy = 0.0f;
    float gz_deadband = 0.20f;
    if (fabsf(Gz) < gz_deadband) Gz = 0.0f;

    float gx_r = Gx * 0.0174533f;
    float gy_r = Gy * 0.0174533f;
    float gz_r = Gz * 0.0174533f;

    float acx = -RY_OFFSET * (gy_r * gy_r + gz_r * gz_r);
    float acy =  0.0f;
    float acz =  RY_OFFSET * gx_r * gy_r;

    float Ax_corr = Ax - acx;
    float Ay_corr = Ay - acy;
    float Az_corr = Az - acz;

    float roll_a  = atan2f(Ay_corr, Az_corr) / 3.14159265f * 180.0f;
    float pitch_a = -atan2f(Ax_corr, Az_corr) / 3.14159265f * 180.0f;

    const float alpha = 0.98f;
    handle->roll  = alpha * (handle->roll  + Gx * dt)
                  + (1.0f - alpha) * roll_a;
    handle->pitch = alpha * (handle->pitch + Gy * dt)
                  + (1.0f - alpha) * pitch_a;
    handle->yaw  += Gz * dt;

    attitude->roll  = handle->roll;
    attitude->pitch = handle->pitch;
    attitude->yaw   = handle->yaw;
}
