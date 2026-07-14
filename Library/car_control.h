#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include "ti_msp_dl_config.h"

/* ========== 物理/控制常数 ========== */
#define PWM_MAX             1500

/* ========== 电机控制结构体 ========== */
/* TB6612FNG: 每电机 1路PWM + 2路方向GPIO */
typedef struct {
    GPTIMER_Regs *timer;
    DL_TIMER_CC_INDEX ch_pwm;     /* 单路 PWM 通道 */
    GPIO_Regs *gpio_port;
    uint32_t in1_pin;             /* AIN1 / BIN1 */
    uint32_t in2_pin;             /* AIN2 / BIN2 */
} Motor_t;

extern Motor_t MotorA;
extern Motor_t MotorB;
extern volatile int16_t g_trim_speed;
/* ========== 4路灰度传感器 (YB-MVX01) ========== */
#define GRAY_NUM            4

#define GRAY_X4_PIN         DL_GPIO_PIN_25   /* 最左 P4 */
#define GRAY_X3_PIN         DL_GPIO_PIN_26   /* 左中 P3 */
#define GRAY_X2_PIN         DL_GPIO_PIN_27   /* 右中 P2 */
#define GRAY_X1_PIN         DL_GPIO_PIN_28   /* 最右 P1 */

#define GRAY_ALL_PINS       (GRAY_X4_PIN | GRAY_X3_PIN | \
                             GRAY_X2_PIN | GRAY_X1_PIN)

extern uint8_t gray_value[GRAY_NUM];

typedef enum {
    LINE_NONE   = 0,      /* 全白，丢线 */
    LINE_TRACK            /* 中间有黑线，循迹中 */
} LineState_t;

/* ========== PID 控制结构体 ========== */
typedef struct {
    float kp, ki, kd;
    float err, last_err, integral;
    int16_t output;
} PID_t;

extern PID_t pid_line;

/* ========== Yaw 控制结构体 ========== */
typedef struct {
    PID_t pid;
    volatile float target_yaw;
    volatile uint8_t locked;
} YawController_t;

extern YawController_t g_yaw_ctrl;

/* ========== 循迹/控制全局变量 ========== */
extern volatile int16_t  g_targetA;
extern volatile int16_t  g_targetB;
extern volatile float    g_line_pos;
extern volatile uint8_t  g_line_state;
extern volatile uint8_t  g_running;
extern volatile int16_t  g_line_base_speed;
extern volatile int16_t  g_line_start_speed;
extern volatile int16_t  g_max_steer;
extern volatile float    g_speed_drop_factor;
extern volatile float    g_gray_weights[GRAY_NUM];
extern volatile uint16_t g_beep_ticks;
extern volatile uint16_t g_entry_slow_ticks;
extern volatile int16_t  g_entry_slow_speed;
extern volatile int16_t  g_entry_max_steer;
extern volatile uint16_t g_entry_hold_ticks;
extern volatile uint16_t g_entry_max_ticks;

/* ========== 系统与控制核心接口 ========== */
void delay_ms(uint32_t ms);
void Motor_DirectionPins_Init(void);

void Buzzer_On(void);
void Buzzer_Off(void);
void Buzzer_Beep(uint32_t ms);

void Motor_Init(void);
void Motor_Set(Motor_t *motor, int16_t speed);
void Motor_Brake(Motor_t *motor);

void Grayscale_ReadAll(void);
LineState_t Grayscale_GetState(void);
float Grayscale_GetLinePosition(void);
bool Grayscale_StateChanged(LineState_t current_state);

void PID_Update(PID_t *pid, int32_t target, int32_t actual);
int16_t SteerControl(float line_pos);
int16_t YawControl(float target_yaw, float current_yaw);

/* ========== 运动原语 ========== */
void Car_TrackLine(int16_t base_speed);
void Car_DriveStraight(int16_t speed);
void Car_Spin(int16_t speed_left, int16_t speed_right);
void Car_Stop(void);

/* ========== 直线模式（新增） ========== */
extern volatile uint8_t g_straight_mode;
void Car_DriveStraightYaw(int16_t speed);

#endif /* CAR_CONTROL_H */
