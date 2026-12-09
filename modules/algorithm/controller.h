#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef STM32F407xx
#include "struct_typedef.h"
#else
#ifndef FP32_DEFINED
typedef float fp32;
#endif
#endif

/*=============================================================================
 * 统一控制器模块（modules/algorithm/controller.[ch]）
 * 合并基础 Improve PID（支持离散 PID_calc 与真实 dt PID_calc_dt）与
 * LIF 风格声明式串级控制引擎（MotorCtrl_t，不含后台自动发 CAN）。
 *============================================================================*/

/*-------------------- 1. 基础 PID 与 LIF Improve 改进环节 --------------------*/

enum PID_MODE { PID_POSITION = 0, PID_DELTA };

typedef enum
{
    PID_IMPROVE_NONE                = 0u,
    PID_INTEGRAL_LIMIT              = 1u << 0,
    PID_DERIVATIVE_ON_MEASUREMENT   = 1u << 1,
    PID_TRAPEZOID_INTEGRAL          = 1u << 2,
    PID_PROPORTIONAL_ON_MEASUREMENT = 1u << 3,
    PID_OUTPUT_FILTER               = 1u << 4,
    PID_CHANGING_INTEGRATION_RATE   = 1u << 5,
    PID_DERIVATIVE_FILTER           = 1u << 6,
    PID_INTEGRAL_FILTER             = 1u << 7,
    PID_CLAMP_ANTI_WINDUP           = 1u << 8,
} PID_Improvement_e;

typedef struct
{
    uint8_t mode;
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;
    fp32 N;

    fp32 max_out;
    fp32 max_iout;

    fp32 set;
    fp32 fdb;

    fp32 out;
    fp32 Pout;
    fp32 Iout;
    fp32 Dout;
    fp32 Dbuf[3];
    fp32 error[3];

    uint32_t improve;
    fp32 Kff;
    fp32 integral_limit;
    fp32 coef_a;
    fp32 coef_b;
    fp32 deadband;
    fp32 out_lpf_rc;
    fp32 d_lpf_rc;
    fp32 i_lpf_rc;

    fp32 meas_last;
    fp32 dout_last;
    fp32 out_last;
    fp32 i_term_last;
    fp32 dt;
    uint32_t dwt_cnt;
    uint8_t saturated;
    uint8_t in_deadband;
} pid_type_def;

typedef struct
{
    uint8_t mode;
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;
    fp32 Kff;

    fp32 max_out;
    fp32 max_iout;
    fp32 integral_limit;

    uint32_t improve;
    fp32 coef_a;
    fp32 coef_b;
    fp32 deadband;
    fp32 out_lpf_rc;
    fp32 d_lpf_rc;
    fp32 i_lpf_rc;
} PID_Config_t;

extern void PID_init(
    pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout);
extern void PID_config(pid_type_def *pid, const PID_Config_t *cfg);
extern fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set);
extern fp32 PID_calc_dt(pid_type_def *pid, fp32 ref, fp32 set, fp32 dt);
extern void PID_clear(pid_type_def *pid);

/*-------------------- 2. 声明式电机串级控制引擎（LIF 风格） -------------------*/

#define MOTOR_LOOP_OPEN         0x00U
#define MOTOR_LOOP_CURRENT      0x01U
#define MOTOR_LOOP_SPEED        0x02U
#define MOTOR_LOOP_ANGLE        0x04U

#define MOTOR_FEED_INTERNAL     0U
#define MOTOR_FEED_EXTERNAL     1U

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
    bool derivative_on_measurement;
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

    uint8_t outer_loop;
    uint8_t close_loop;
    uint8_t angle_feedback_source;
    uint8_t speed_feedback_source;
    uint8_t feedforward_flags;

    const float *other_angle_feedback_ptr;
    const float *other_speed_feedback_ptr;
    const float *speed_feedforward_ptr;
    const float *current_feedforward_ptr;

    float output_max;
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
float MotorCtrlCalc(MotorCtrl_t *ctrl,
                    float ref,
                    const MotorCtrlMeasure_t *fdb,
                    float dt_s);

#endif /* CONTROLLER_H */
