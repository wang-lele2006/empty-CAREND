/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include "mpu6050.h"
#include "uart_debug.h"
#include "car_control.h"

/* ========== 姿态角度全局变量 ========== */
volatile MPU6050_Attitude_t g_imu_attitude = {0.0f, 0.0f, 0.0f};
MPU6050_Handle_t mpu6050_dev;
volatile bool g_imu_status = false;
extern YawController_t g_yaw_ctrl;

/* ========== 工作模式与状态变量 ========== */
typedef enum {
    Task_0 = 0,
    Task_1,       /* 模式 1：任务1 */
    Task_2,       /* 模式 2：任务2 */
    Task_3,       /* 模式 3：任务3 */
    Task_4,       /* 模式 4：任务4 */
    Task_MAX
} TaskMode_t;

volatile TaskMode_t g_selected_mode = Task_0;
volatile TaskMode_t g_running_mode  = Task_0;
volatile uint8_t    g_task_confirmed = 0;
static uint8_t      g_yaw_init = 0;
static volatile uint8_t g_task_success = 0;
static volatile uint16_t g_idle_led_counter = 0;
static volatile uint8_t g_yaw_reset_req = 0;
static volatile uint8_t g_mode_switch_req = 0;
static volatile uint8_t g_confirm_req = 0;
extern volatile int16_t  g_line_start_speed;

void RED_LED_Flash(uint8_t count)
{
    for (uint8_t i = 0; i < count; i++) {
        DL_GPIO_setPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
        delay_ms(200);
        DL_GPIO_clearPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
        delay_ms(200);
    }
}

void GROUP1_IRQHandler(void)
{
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1)) {

        case DL_INTERRUPT_GROUP1_IIDX_GPIOA:
        {
            uint32_t pins = DL_GPIO_getEnabledInterruptStatus(GPIOA, MODE_GPIO_PIN_1_PIN);
            if (pins & MODE_GPIO_PIN_1_PIN) {
                g_mode_switch_req = 1;
                DL_GPIO_clearInterruptStatus(GPIOA, MODE_GPIO_PIN_1_PIN);
            }
            break;
        }

        case DL_INTERRUPT_GROUP1_IIDX_GPIOB:
        {
            uint32_t pins = DL_GPIO_getEnabledInterruptStatus(GPIOB, CONF_GPIO_PIN_2_PIN);
            if (pins & CONF_GPIO_PIN_2_PIN) {
                g_confirm_req = 1;
                DL_GPIO_clearInterruptStatus(GPIOB, CONF_GPIO_PIN_2_PIN);
            }
            break;
        }
        default: break;
    }
}

void Task1_Process(void)
{
    static uint8_t step = 0;
    if (!g_yaw_init) { step = 0; g_yaw_init = 1; }
    Car_TrackLine(g_line_start_speed);
    if (step == 0) {
        if (g_line_state == LINE_NONE) step = 1;
    } else if (step == 1) {
        if (g_line_state == LINE_TRACK) {
            Car_Stop();
            g_task_success = 1;
            g_task_confirmed = 0;
            step = 0;
        }
    }
}

void Task2_Process(void)
{
    static uint8_t step = 0;
    static LineState_t last_state = LINE_NONE;
    Car_TrackLine(g_line_start_speed);
    if (!g_yaw_init) { step = 0; last_state = g_line_state; g_yaw_init = 1; }
    if (g_line_state != last_state) { last_state = g_line_state; step++; }
    if (step == 2) { g_yaw_ctrl.target_yaw = 180.0; g_yaw_ctrl.locked = 2; }
    if (step >= 4) { Car_Stop(); g_task_success = 1; g_task_confirmed = 0; }
}

void Task3_Process(void)
{
    static uint8_t step = 0;
    static LineState_t last_state = LINE_NONE;
    Car_TrackLine(g_line_start_speed);
    if (!g_yaw_init) { step = 0; last_state = g_line_state; g_yaw_init = 1; }
    if (g_line_state != last_state) { last_state = g_line_state; step++; }
    if (step == 2) { g_yaw_ctrl.target_yaw = -100.0; g_yaw_ctrl.locked = 2; }
    if (step >= 4) { Car_Stop(); g_task_success = 1; g_task_confirmed = 0; }
}

void Task4_Process(void)
{
    static uint8_t step = 0;
    static uint8_t circle = 0;
    static LineState_t last_state = LINE_NONE;
    Car_TrackLine(g_line_start_speed);
    if (!g_yaw_init) { step = 0; last_state = g_line_state; g_yaw_init = 1; }
    if (g_line_state != last_state) { last_state = g_line_state; step++; }
    switch (step) {
        case 2: g_yaw_ctrl.target_yaw = -100.0; g_yaw_ctrl.locked = 2; break;
        case 0: g_yaw_ctrl.target_yaw =   0.0;  g_yaw_ctrl.locked = 2; break;
        default: break;
    }
    if (step >= 4) { step = 0; circle++; }
    if (circle >= 4) { Car_Stop(); g_task_success = 1; g_task_confirmed = 0; }
}

int main(void)
{
    SYSCFG_DL_init();
    Motor_DirectionPins_Init();   /* 新增：重配方向引脚为 GPIO */
    Motor_Init();

    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    NVIC_EnableIRQ(GPIOB_INT_IRQn);
    DL_SYSTICK_enableInterrupt();

    delay_cycles(32000 * 20);

    g_imu_status = MPU6050_Init(&mpu6050_dev);

    RED_LED_Flash(2);

    /* 开环直行测试：上电自动跑 3 秒，调 g_trim_speed 直到基本走直，测完可删 */
    Car_DriveStraight(700);
    delay_ms(3000);
    Car_Stop();

    g_task_confirmed = 0;
    g_running = 0;

    while (1)
    {
        delay_ms(10);

        if (g_mode_switch_req) {
            g_mode_switch_req = 0;
            delay_ms(20);
            if (DL_GPIO_readPins(GPIOA, MODE_GPIO_PIN_1_PIN) == 0) {
                if (!g_task_confirmed) {
                    if (g_selected_mode >= Task_4) g_selected_mode = Task_1;
                    else g_selected_mode = (TaskMode_t)((int)g_selected_mode + 1);
                    RED_LED_Flash((uint8_t)g_selected_mode);
                    g_idle_led_counter = 0;
                }
            }
        }

        if (g_confirm_req) {
            g_confirm_req = 0;
            delay_ms(20);
            if (DL_GPIO_readPins(GPIOB, CONF_GPIO_PIN_2_PIN) == 0) {
                if (!g_task_confirmed && g_selected_mode != Task_0) {
                    g_running_mode = g_selected_mode;
                    g_task_confirmed = 1;
                    g_yaw_reset_req = 1;
                    g_beep_ticks = 50;
                } else {
                    g_task_confirmed = 0;
                    g_running = 0;
                    g_targetA = 0;
                    g_targetB = 0;
                    Motor_Brake(&MotorA);
                    Motor_Brake(&MotorB);
                    RED_LED_Flash(3);
                }
            }
        }

        if (g_yaw_reset_req) {
            g_yaw_reset_req = 0;
            g_imu_attitude.yaw = 0.0f;
            g_yaw_ctrl.target_yaw = 0.0f;
            g_yaw_ctrl.locked = 0;
        }

        if (!g_task_confirmed && g_selected_mode != Task_0) {
            g_idle_led_counter++;
            if (g_idle_led_counter >= 100) {
                g_idle_led_counter = 0;
                RED_LED_Flash((uint8_t)g_selected_mode);
            }
        } else {
            g_idle_led_counter = 0;
        }

        if (g_task_confirmed) {
            switch (g_running_mode) {
                case Task_1: Task1_Process(); break;
                case Task_2: Task2_Process(); break;
                case Task_3: Task3_Process(); break;
                case Task_4: Task4_Process(); break;
                default: break;
            }
        } else {
            g_running = 0;
            g_targetA = 0;
            g_targetB = 0;
            Motor_Set(&MotorA, 0);
            Motor_Set(&MotorB, 0);
            g_yaw_init = 0;
            g_yaw_ctrl.locked = 0;
            g_line_state = LINE_NONE;
            g_line_pos = 0.0f;

            if (g_task_success) {
                g_task_success = 0;
                for (uint8_t i = 0; i < 3; i++) {
                    DL_GPIO_setPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
                    Buzzer_On();
                    delay_ms(500);
                    DL_GPIO_clearPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
                    Buzzer_Off();
                    delay_ms(500);
                }
            }
        }
    }
}