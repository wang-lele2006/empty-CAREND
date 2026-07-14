#include "car_control.h"
#include "mpu6050.h"
#include "uart_debug.h"
#include <stdlib.h>

/* TB6612: 每电机 1路PWM + 2路方向GPIO */
Motor_t MotorA = {TIMG0, DL_TIMER_CC_0_INDEX, GPIOA,
                  DL_GPIO_PIN_13, DL_GPIO_PIN_24};
Motor_t MotorB = {TIMG6, DL_TIMER_CC_0_INDEX, GPIOA,
                  DL_GPIO_PIN_22, DL_GPIO_PIN_29};

/* 灰度传感器当前数值 */
uint8_t gray_value[GRAY_NUM];

/* 循迹转向PID */
PID_t pid_line = {2.2f, 0.0f, 1.0f, 0, 0, 0, 0};
/* 陀螺仪 Yaw 偏航角控制 PID 及状态 */
YawController_t g_yaw_ctrl = {
    .pid = {2.0f, 0.03f, 1.2f, 0, 0, 0, 0},
    .target_yaw = 0.0f,
    .locked = 0
};

/* 循迹/控制全局变量 */
volatile int16_t  g_targetA = 0;
volatile int16_t  g_targetB = 0;
volatile float    g_line_pos = 0.0f;
volatile uint8_t  g_line_state = LINE_NONE;
volatile uint8_t  g_running = 0;
volatile int16_t  g_line_base_speed = 1050;
volatile int16_t  g_line_start_speed = 1500;
volatile int16_t  g_max_steer = 400;
volatile float    g_speed_drop_factor = 1.2f;
volatile float    g_gray_weights[GRAY_NUM] = {1.7f, 0.4f, -0.4f, -1.7f};

volatile uint16_t g_entry_slow_ticks = 0;
volatile int16_t  g_entry_slow_speed = 350;
volatile int16_t  g_entry_max_steer = 850;
volatile uint16_t g_entry_hold_ticks = 25;
volatile uint16_t g_entry_max_ticks = 60;

extern volatile MPU6050_Attitude_t g_imu_attitude;
extern MPU6050_Handle_t mpu6050_dev;
extern volatile bool g_imu_status;
volatile uint16_t g_beep_ticks = 0;

volatile int16_t g_trim_speed = 0;   /* 正=左轮加速, 负=右轮加速 */

void delay_ms(uint32_t ms)
{
    DL_Common_delayCycles(ms * (32000000 / 1000));
}

/* ===== TB6612 方向引脚：须用 initDigitalOutput，不能用 initPeripheralFunction(0) ===== */
void Motor_DirectionPins_Init(void)
{
	
	 /* ★ 关键：先清零定时器 CH1 输出值，防止 TIMG6 抢 PA22 */
    DL_TimerG_setCaptureCompareValue(TIMG0, 0, DL_TIMER_CC_1_INDEX);
    DL_TimerG_setCaptureCompareValue(TIMG6, 0, DL_TIMER_CC_1_INDEX);

	
    const uint32_t dir_pins = DL_GPIO_PIN_13 | DL_GPIO_PIN_22 |
                              DL_GPIO_PIN_24 | DL_GPIO_PIN_29;

    DL_GPIO_initDigitalOutput(IOMUX_PINCM35); /* PA13 AIN1 */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM47); /* PA22 BIN1 */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM54); /* PA24 AIN2 */
    DL_GPIO_initDigitalOutput(IOMUX_PINCM4);  /* PA29 BIN2 */

    DL_GPIO_clearPins(GPIOA, dir_pins);
    DL_GPIO_enableOutput(GPIOA, dir_pins);
}

void Motor_Init(void)
{
    DL_TimerG_startCounter(TIMG0);
    DL_TimerG_startCounter(TIMG6);
}

/* ===== TB6612 版 Motor_Set ===== */
void Motor_Set(Motor_t *motor, int16_t speed)
{
    if (speed > PWM_MAX) speed = PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    if (speed > 0) {
        /* 正转（你的电机实际方向）：IN1=1, IN2=0 */
        DL_GPIO_setPins(motor->gpio_port, motor->in1_pin);
        DL_GPIO_clearPins(motor->gpio_port, motor->in2_pin);
        DL_TimerG_setCaptureCompareValue(motor->timer, (uint32_t)speed, motor->ch_pwm);
    }
    else if (speed < 0) {
        /* 反转：IN1=0, IN2=1 */
        DL_GPIO_clearPins(motor->gpio_port, motor->in1_pin);
        DL_GPIO_setPins(motor->gpio_port, motor->in2_pin);
        DL_TimerG_setCaptureCompareValue(motor->timer, (uint32_t)(-speed), motor->ch_pwm);
    }
    else {
        /* 刹车：IN1=1, IN2=1, PWM=0 */
        DL_GPIO_setPins(motor->gpio_port, motor->in1_pin);
        DL_GPIO_setPins(motor->gpio_port, motor->in2_pin);
        DL_TimerG_setCaptureCompareValue(motor->timer, 0, motor->ch_pwm);
    }
}

void Motor_Brake(Motor_t *motor)
{
    DL_GPIO_setPins(motor->gpio_port, motor->in1_pin);
    DL_GPIO_setPins(motor->gpio_port, motor->in2_pin);
    DL_TimerG_setCaptureCompareValue(motor->timer, PWM_MAX, motor->ch_pwm);
}

/* ===== 4路灰度 ===== */
void Grayscale_ReadAll(void)
{
    uint32_t pins = DL_GPIO_readPins(GPIOA, GRAY_ALL_PINS);
    gray_value[0] = (pins & GRAY_X4_PIN) ? 1 : 0;   /* X4 最左 */
    gray_value[1] = (pins & GRAY_X3_PIN) ? 1 : 0;   /* X3 左中 */
    gray_value[2] = (pins & GRAY_X2_PIN) ? 1 : 0;   /* X2 右中 */
    gray_value[3] = (pins & GRAY_X1_PIN) ? 1 : 0;   /* X1 最右 */
}

LineState_t Grayscale_GetState(void)
{
    uint8_t x4 = gray_value[0];
    uint8_t x3 = gray_value[1];
    uint8_t x2 = gray_value[2];
    uint8_t x1 = gray_value[3];

    uint8_t total = x4 + x3 + x2 + x1;
    if (total == 0) return LINE_NONE;
    return LINE_TRACK;
	
	
}

float Grayscale_GetLinePosition(void)
{
    float sum = 0.0f;
    int32_t cnt = 0;
    for (uint8_t i = 0; i < GRAY_NUM; i++) {
        if (gray_value[i]) {
            sum += g_gray_weights[i];
            cnt++;
        }
    }
    if (cnt == 0) return 0.0f;
    return sum / cnt;
}

/* ===== PID（不变） ===== */
void PID_Update(PID_t *pid, int32_t target, int32_t actual)
{
    pid->err = target - actual;
    pid->integral += pid->err;
    if (pid->integral > 1000) pid->integral = 1000;
    if (pid->integral < -1000) pid->integral = -1000;
    float out = pid->kp * pid->err
              + pid->ki * pid->integral
              + pid->kd * (pid->err - pid->last_err);
    pid->last_err = pid->err;
    if (out > PWM_MAX) out = PWM_MAX;
    if (out < -PWM_MAX) out = -PWM_MAX;
    pid->output = (int16_t)out;
}

int16_t SteerControl(float line_pos)
{
    PID_Update(&pid_line, 0, (int32_t)(line_pos * 100));
    return pid_line.output;
}

/* ===== SysTick_Handler（仅改 IMU 调用） ===== */
void SysTick_Handler(void)
{
    static uint8_t last_g_line_state = LINE_NONE;
    static float g_entry_dir = 0.0f;

    /* IMU 更新：mpu6050_dev */
    /*if (g_imu_status) {
         MPU6050_UpdateAttitude(&mpu6050_dev, &g_imu_attitude, 0.01f);
    }*/

    Grayscale_ReadAll();
    g_line_pos   = Grayscale_GetLinePosition();
    g_line_state = Grayscale_GetState();
    static float tele_filtered_line_pos = 0.0f;
    float tele_alpha = 0.22f;
    tele_filtered_line_pos = tele_alpha * g_line_pos + (1.0f - tele_alpha) * tele_filtered_line_pos;

    static float ctrl_filtered_line_pos = 0.0f;
    float ctrl_alpha = 0.8f;
    ctrl_filtered_line_pos = ctrl_alpha * g_line_pos + (1.0f - ctrl_alpha) * ctrl_filtered_line_pos;

    if (!g_running) {
        Motor_Set(&MotorA, g_targetA);
        Motor_Set(&MotorB, g_targetB);
        last_g_line_state = LINE_NONE;
        g_entry_slow_ticks = 0;
        g_entry_dir = 0.0f;
        if (g_beep_ticks > 0) {
            g_beep_ticks--;
            DL_GPIO_setPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
            Buzzer_On();
        } else {
            DL_GPIO_clearPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
            Buzzer_Off();
        }
        return;
    }

    if (g_line_state != last_g_line_state) {
        if (last_g_line_state == LINE_NONE && g_line_state == LINE_TRACK) {
            g_entry_slow_ticks = g_entry_max_ticks;
            if (gray_value[0] == 1) g_entry_dir = 1.7f;
            else if (gray_value[3] == 1) g_entry_dir = -1.7f;
            else g_entry_dir = (g_line_pos > 0.0f) ? 1.7f : -1.7f;
            pid_line.integral = 0.0f;
            pid_line.last_err = 0.0f;
            pid_line.err = 0.0f;
        }
        last_g_line_state = g_line_state;
        g_beep_ticks = 50;
    }

    if (g_entry_slow_ticks > 0) {
        g_line_state = LINE_TRACK;
        uint8_t total_sensors = gray_value[0] + gray_value[1] + gray_value[2] + gray_value[3];
        if (total_sensors == 0) {
            g_line_pos = g_entry_dir;
            ctrl_filtered_line_pos = g_entry_dir;
        }
    }

    if (g_beep_ticks > 0) {
        g_beep_ticks--;
        DL_GPIO_setPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
        Buzzer_On();
    } else {
        DL_GPIO_clearPins(RED_GPIO_PORT, RED_GPIO_PIN_0_PIN);
        Buzzer_Off();
    }

    int16_t left_speed, right_speed;

    switch (g_line_state) {
        case LINE_TRACK:
        {
            if (g_yaw_ctrl.locked != 2) g_yaw_ctrl.locked = 0;
            g_yaw_ctrl.pid.integral = 0.0f;
            g_yaw_ctrl.pid.last_err = 0.0f;
            g_yaw_ctrl.pid.err = 0.0f;

            PID_Update(&pid_line, 0, (int32_t)(ctrl_filtered_line_pos * 100));
            int16_t steer_pwm = pid_line.output;

            if (g_entry_slow_ticks > 0) steer_pwm = (int16_t)(steer_pwm * 1.8f);

            if (g_entry_slow_ticks > 0 && g_entry_slow_ticks < (g_entry_max_ticks - g_entry_hold_ticks)) {
                if (gray_value[1] == 1 || gray_value[2] == 1) g_entry_slow_ticks = 0;
            }

            int16_t current_max_steer = (g_entry_slow_ticks > 0) ? g_entry_max_steer : g_max_steer;
            if (steer_pwm > current_max_steer) steer_pwm = current_max_steer;
            if (steer_pwm < -current_max_steer) steer_pwm = -current_max_steer;

            int16_t current_base_speed;
            if (g_entry_slow_ticks > 0) {
                g_entry_slow_ticks--;
                current_base_speed = g_entry_slow_speed;
            } else {
                current_base_speed = g_line_base_speed - (int16_t)(abs(steer_pwm) * g_speed_drop_factor);
                int16_t min_speed = g_line_base_speed / 2;
                if (current_base_speed < min_speed) current_base_speed = min_speed;
            }

            left_speed  = current_base_speed - steer_pwm;
            right_speed = current_base_speed + steer_pwm;
            break;
        }
        case LINE_NONE:
        default:
        {
            if (g_yaw_ctrl.locked == 0) {
                g_yaw_ctrl.target_yaw = g_imu_attitude.yaw;
                g_yaw_ctrl.locked = 1;
                g_yaw_ctrl.pid.integral = 0.0f;
                g_yaw_ctrl.pid.last_err = 0.0f;
                g_yaw_ctrl.pid.err = 0.0f;
            } else if (g_yaw_ctrl.locked == 2) {
                g_yaw_ctrl.locked = 1;
                g_yaw_ctrl.pid.integral = 0.0f;
                g_yaw_ctrl.pid.last_err = 0.0f;
                g_yaw_ctrl.pid.err = 0.0f;
            }

            int16_t steer = YawControl(g_yaw_ctrl.target_yaw, g_imu_attitude.yaw);
			
			//int16_t steer = 0;
			
            int16_t max_steer = g_line_base_speed / 3;
            if (steer > max_steer) steer = max_steer;
            if (steer < -max_steer) steer = -max_steer;

            int16_t current_base_speed = g_line_base_speed - (int16_t)(abs(steer / 2) * g_speed_drop_factor);
            int16_t min_speed = g_line_base_speed / 3;
            if (current_base_speed < min_speed) current_base_speed = min_speed;

            left_speed  = current_base_speed + steer / 2;
            right_speed = current_base_speed - steer / 2;
            break;
        }
    }

    Motor_Set(&MotorA, left_speed  + g_trim_speed);
    Motor_Set(&MotorB, right_speed - g_trim_speed);
}

/* ========== 运动原语（完全不变） ========== */
void Car_TrackLine(int16_t base_speed) { g_line_base_speed = base_speed; g_running = 1; }
void Car_DriveStraight(int16_t speed)  { g_running = 0; g_targetA = speed; g_targetB = speed; }
void Car_Spin(int16_t sl, int16_t sr)  { g_running = 0; g_targetA = sl; g_targetB = sr; }
void Car_Stop(void) { g_running = 0; g_targetA = 0; g_targetB = 0; Motor_Brake(&MotorA); Motor_Brake(&MotorB); }

#define YAW_PID_POLARITY (1.0f)

int16_t YawControl(float target_yaw, float current_yaw)
{
    float err = target_yaw - current_yaw;
    while (err >  180.0f) err -= 360.0f;
    while (err < -180.0f) err += 360.0f;
    err *= YAW_PID_POLARITY;

    g_yaw_ctrl.pid.err = err;
    g_yaw_ctrl.pid.integral += g_yaw_ctrl.pid.err;
    if (g_yaw_ctrl.pid.integral >  20.0f) g_yaw_ctrl.pid.integral =  20.0f;
    if (g_yaw_ctrl.pid.integral < -20.0f) g_yaw_ctrl.pid.integral = -20.0f;

    float out = (g_yaw_ctrl.pid.kp * g_yaw_ctrl.pid.err
               + g_yaw_ctrl.pid.ki * g_yaw_ctrl.pid.integral
               + g_yaw_ctrl.pid.kd * (g_yaw_ctrl.pid.err - g_yaw_ctrl.pid.last_err)) * 100.0f;

    g_yaw_ctrl.pid.last_err = g_yaw_ctrl.pid.err;
    if (out > PWM_MAX) out = PWM_MAX;
    if (out < -PWM_MAX) out = -PWM_MAX;
    g_yaw_ctrl.pid.output = (int16_t)out;
    return g_yaw_ctrl.pid.output;
}

bool Grayscale_StateChanged(LineState_t current_state)
{
    static LineState_t last_state = LINE_NONE;
    if (current_state != last_state) { last_state = current_state; return true; }
    return false;
}

void Buzzer_On(void)  { DL_GPIO_clearPins(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN_3_PIN); }
void Buzzer_Off(void) { DL_GPIO_setPins(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN_3_PIN); }
void Buzzer_Beep(uint32_t ms) { Buzzer_On(); delay_ms(ms); Buzzer_Off(); }
