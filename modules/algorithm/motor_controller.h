#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/*=============================================================================
 * 轻量级声明式电机串级控制引擎（借鉴 LIF 声明式环路思想，不含后台自动发 CAN）
 * - 支持单环 / 双环 / 三环（ANGLE -> SPEED -> CURRENT）一键组合
 * - 支持反馈源声明式/运行时切换（MOTOR_FEED_INTERNAL <-> MOTOR_FEED_EXTERNAL）
 * - 支持速度/电流前馈指针自动叠加
 * - 零 malloc、零 HAL 依赖，可直接跑 PC 宿主机单测
 *============================================================================*/

/* 闭环类型位掩码 */
#define MOTOR_LOOP_OPEN         0x00U
#define MOTOR_LOOP_CURRENT      0x01U
#define MOTOR_LOOP_SPEED        0x02U
#define MOTOR_LOOP_ANGLE        0x04U

/* 反馈源选择 */
#define MOTOR_FEED_INTERNAL     0U /* 电机自身编码器/转速 */
#define MOTOR_FEED_EXTERNAL     1U /* 外部传感器指针（如云台 IMU / 陀螺仪） */

/* 前馈使能位掩码 */
#define MOTOR_FF_NONE           0x00U
#define MOTOR_FF_SPEED          0x01U
#define MOTOR_FF_CURRENT        0x02U

typedef struct {
    float kp;
    float ki;
    float kd;
    float max_out;
    float max_iout;
    float deadband;
    bool derivative_on_measurement; /* true: 微分先行，抑制目标阶跃冲击 */
} MotorPidParam_t;

typedef struct {
    MotorPidParam_t param;
    float iout;
    float prev_err;
    float prev_fdb;
    float out;
    bool initialized;
} MotorPidState_t;

typedef struct {
    MotorPidParam_t angle_pid;
    MotorPidParam_t speed_pid;
    MotorPidParam_t current_pid;

    uint8_t outer_loop;             /* 最外环：MOTOR_LOOP_ANGLE / SPEED / CURRENT */
    uint8_t close_loop;             /* 启用的环路掩码组合 */
    uint8_t angle_feedback_source;  /* MOTOR_FEED_INTERNAL / EXTERNAL */
    uint8_t speed_feedback_source;  /* MOTOR_FEED_INTERNAL / EXTERNAL */
    uint8_t feedforward_flags;      /* MOTOR_FF_NONE / SPEED / CURRENT */

    const float *other_angle_feedback_ptr;
    const float *other_speed_feedback_ptr;
    const float *speed_feedforward_ptr;
    const float *current_feedforward_ptr;

    float output_max;               /* 最终输出硬限幅（<=0 表示不额外限幅） */
} MotorCtrlConfig_t;

typedef struct {
    float angle;
    float speed;
    float current;
} MotorCtrlMeasure_t;

typedef struct {
    MotorCtrlConfig_t cfg;
    MotorPidState_t angle_pid;
    MotorPidState_t speed_pid;
    MotorPidState_t current_pid;
    float last_output;
} MotorCtrl_t;

void MotorCtrlInit(MotorCtrl_t *ctrl, const MotorCtrlConfig_t *cfg);
void MotorCtrlReset(MotorCtrl_t *ctrl);
void MotorCtrlSetLoop(MotorCtrl_t *ctrl, uint8_t outer_loop, uint8_t close_loop);
void MotorCtrlSetFeedbackSource(MotorCtrl_t *ctrl, uint8_t loop, uint8_t source);

/* 执行声明式串级计算，返回最终下发给电机的控制量（电压/电流/速度），不直接触碰 CAN */
float MotorCtrlCalc(MotorCtrl_t *ctrl,
                    float ref,
                    const MotorCtrlMeasure_t *fdb,
                    float dt_s);

#endif /* MOTOR_CONTROLLER_H */
