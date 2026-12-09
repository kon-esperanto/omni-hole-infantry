#include "controller.h"

#ifdef STM32F407xx
#include "bsp_dwt.h"
#include "main.h"
#else
static inline uint32_t DWT_GetCycleCount(void) { return 0U; }
static inline float DWT_GetDeltaT(uint32_t *cnt)
{
    (void)cnt;
    return 0.001f;
}
#endif

#include <math.h>
#include <stddef.h>
#include <string.h>

#define LimitMax(input, max)       \
    {                              \
        if (input > max) {         \
            input = max;           \
        } else if (input < -max) { \
            input = -max;          \
        }                          \
    }

/*=============================================================================
 * 1. 基础 PID 与 LIF Improve 改进环节（PID_calc / PID_calc_dt）
 *============================================================================*/

static fp32 PidLowPass(fp32 now, fp32 last, fp32 rc, fp32 dt)
{
    if (rc <= 0.0f || dt <= 0.0f) return now;
    const fp32 alpha = dt / (rc + dt);
    return last + alpha * (now - last);
}

void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    if (pid == NULL || PID == NULL) return;
    memset(pid, 0, sizeof(*pid));
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->improve = PID_IMPROVE_NONE;
    pid->dwt_cnt = DWT_GetCycleCount();
}

void PID_config(pid_type_def *pid, const PID_Config_t *cfg)
{
    if (pid == NULL || cfg == NULL) return;
    const fp32 gains[3] = {cfg->Kp, cfg->Ki, cfg->Kd};
    PID_init(pid, cfg->mode, gains, cfg->max_out, cfg->max_iout);

    pid->Kff = cfg->Kff;
    pid->improve = cfg->improve;
    pid->integral_limit = cfg->integral_limit;
    pid->coef_a = cfg->coef_a;
    pid->coef_b = cfg->coef_b;
    pid->deadband = cfg->deadband;
    pid->out_lpf_rc = cfg->out_lpf_rc;
    pid->d_lpf_rc = cfg->d_lpf_rc;
    pid->i_lpf_rc = cfg->i_lpf_rc;
}

fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    if (pid == NULL) return 0.0f;

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;
    if (pid->mode == PID_POSITION) {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = pid->N * pid->Dbuf[1] + (1.0f - pid->N) * (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    } else if (pid->mode == PID_DELTA) {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

fp32 PID_calc_dt(pid_type_def *pid, fp32 ref, fp32 set, fp32 dt)
{
    if (pid == NULL) return 0.0f;

    if (!(dt > 0.0f) || !isfinite(dt))
        dt = DWT_GetDeltaT(&pid->dwt_cnt);
    if (!(dt > 0.0f) || !isfinite(dt) || dt > 1.0f)
        dt = (pid->dt > 0.0f && pid->dt <= 1.0f) ? pid->dt : 0.001f;
    pid->dt = dt;

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;

    const fp32 raw_error = set - ref;
    pid->in_deadband = (pid->deadband > 0.0f) && (fabsf(raw_error) < pid->deadband);
    pid->error[0] = pid->in_deadband ? 0.0f : raw_error;
    const fp32 error = pid->error[0];

    pid->Pout = (pid->improve & PID_PROPORTIONAL_ON_MEASUREMENT) ? (-pid->Kp * ref)
                                                                : (pid->Kp * error);

    if (pid->in_deadband) {
        pid->Dout = 0.0f;
    } else if (pid->improve & PID_DERIVATIVE_ON_MEASUREMENT) {
        pid->Dout = -pid->Kd * (ref - pid->meas_last) / dt;
    } else {
        pid->Dout = pid->Kd * (error - pid->error[1]) / dt;
    }
    if (pid->improve & PID_DERIVATIVE_FILTER)
        pid->Dout = PidLowPass(pid->Dout, pid->dout_last, pid->d_lpf_rc, dt);

    fp32 i_term = pid->Ki * error * dt;
    if (pid->improve & PID_TRAPEZOID_INTEGRAL)
        i_term = pid->Ki * 0.5f * (error + pid->error[1]) * dt;

    if ((pid->improve & PID_CHANGING_INTEGRATION_RATE) && (error * pid->Iout > 0.0f)) {
        const fp32 err_abs = fabsf(error);
        const fp32 a = pid->coef_a;
        const fp32 b = pid->coef_b;
        if (err_abs <= b)
            i_term = pid->Ki * error * dt;
        else if ((a > 0.0f) && (err_abs <= a + b))
            i_term *= (a - err_abs + b) / a;
        else
            i_term = 0.0f;
    }

    if (pid->improve & PID_INTEGRAL_FILTER)
        i_term = PidLowPass(i_term, pid->i_term_last, pid->i_lpf_rc, dt);

    if (pid->improve & PID_CLAMP_ANTI_WINDUP) {
        const fp32 feedforward = pid->Kff * set;
        const fp32 without_i = pid->Pout + pid->Iout + pid->Dout + feedforward;
        if (fabsf(without_i) <= pid->max_out) {
            const fp32 potential = without_i + i_term;
            if ((fabsf(potential) > pid->max_out) && (potential * error > 0.0f))
                i_term = 0.0f;
        } else if (without_i * error > 0.0f) {
            i_term = 0.0f;
        }
    }

    pid->Iout += i_term;
    {
        const fp32 integral_max =
            (pid->integral_limit > 0.0f) ? pid->integral_limit : (pid->max_out * 0.5f);
        LimitMax(pid->Iout, integral_max);
    }

    pid->out = pid->Pout + pid->Iout + pid->Dout + pid->Kff * set;

    if (pid->improve & PID_OUTPUT_FILTER)
        pid->out = PidLowPass(pid->out, pid->out_last, pid->out_lpf_rc, dt);

    pid->saturated = (fabsf(pid->out) > pid->max_out) ? 1u : 0u;
    LimitMax(pid->out, pid->max_out);

    pid->meas_last = ref;
    pid->dout_last = pid->Dout;
    pid->out_last = pid->out;
    pid->i_term_last = i_term;
    return pid->out;
}

void PID_clear(pid_type_def *pid)
{
    if (pid == NULL) return;

    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->fdb = pid->set = 0.0f;
    pid->meas_last = 0.0f;
    pid->dout_last = 0.0f;
    pid->out_last = 0.0f;
    pid->i_term_last = 0.0f;
    pid->saturated = 0;
    pid->in_deadband = 0;
    pid->dwt_cnt = DWT_GetCycleCount();
}

/*=============================================================================
 * 2. 声明式电机串级控制引擎（MotorCtrl_t）
 *============================================================================*/

static float ClampFloat(float v, float limit)
{
    if (!isfinite(v)) return 0.0f;
    if (limit <= 0.0f) return v;
    if (v > limit) return limit;
    if (v < -limit) return -limit;
    return v;
}

static void MotorPidReset(MotorPidState_t *pid)
{
    pid->iout = 0.0f;
    pid->prev_err = 0.0f;
    pid->prev_fdb = 0.0f;
    pid->out = 0.0f;
    pid->initialized = false;
}

static float MotorPidStep(MotorPidState_t *pid, float ref, float fdb, float dt_s)
{
    if (!isfinite(ref) || !isfinite(fdb)) {
        MotorPidReset(pid);
        return 0.0f;
    }

    const MotorPidParam_t *p = &pid->param;
    float err = ref - fdb;
    if (p->deadband > 0.0f && fabsf(err) <= p->deadband) {
        err = 0.0f;
    }

    const float pout = p->kp * err;

    if (p->ki != 0.0f) {
        const float step = (dt_s > 0.0f) ? dt_s : 1.0f;
        const float avg_err = pid->initialized ? (0.5f * (err + pid->prev_err)) : err;
        pid->iout = ClampFloat(pid->iout + p->ki * avg_err * step, p->max_iout);
    } else {
        pid->iout = 0.0f;
    }

    float dout = 0.0f;
    if (pid->initialized && p->kd != 0.0f) {
        const float inv_dt = (dt_s > 0.0f) ? (1.0f / dt_s) : 1.0f;
        if (p->derivative_on_measurement) {
            dout = -p->kd * (fdb - pid->prev_fdb) * inv_dt;
        } else {
            dout = p->kd * (err - pid->prev_err) * inv_dt;
        }
    }

    pid->prev_err = err;
    pid->prev_fdb = fdb;
    pid->initialized = true;
    pid->out = ClampFloat(pout + pid->iout + dout, p->max_out);
    return pid->out;
}

void MotorCtrlInit(MotorCtrl_t *ctrl, const MotorCtrlConfig_t *cfg)
{
    if (ctrl == NULL || cfg == NULL) return;
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->cfg = *cfg;
    ctrl->angle_pid.param   = cfg->angle_pid;
    ctrl->speed_pid.param   = cfg->speed_pid;
    ctrl->current_pid.param = cfg->current_pid;
}

void MotorCtrlReset(MotorCtrl_t *ctrl)
{
    if (ctrl == NULL) return;
    MotorPidReset(&ctrl->angle_pid);
    MotorPidReset(&ctrl->speed_pid);
    MotorPidReset(&ctrl->current_pid);
    ctrl->last_output = 0.0f;
}

void MotorCtrlSetLoop(MotorCtrl_t *ctrl, uint8_t outer_loop, uint8_t close_loop)
{
    if (ctrl == NULL) return;
    if (ctrl->cfg.outer_loop != outer_loop || ctrl->cfg.close_loop != close_loop) {
        ctrl->cfg.outer_loop = outer_loop;
        ctrl->cfg.close_loop = close_loop;
        MotorCtrlReset(ctrl);
    }
}

void MotorCtrlSetFeedbackSource(MotorCtrl_t *ctrl, uint8_t loop, uint8_t source)
{
    if (ctrl == NULL) return;
    if (loop == MOTOR_LOOP_ANGLE) {
        if (ctrl->cfg.angle_feedback_source != source) {
            ctrl->cfg.angle_feedback_source = source;
            MotorPidReset(&ctrl->angle_pid);
        }
    } else if (loop == MOTOR_LOOP_SPEED) {
        if (ctrl->cfg.speed_feedback_source != source) {
            ctrl->cfg.speed_feedback_source = source;
            MotorPidReset(&ctrl->speed_pid);
        }
    }
}

float MotorCtrlCalc(MotorCtrl_t *ctrl,
                    float ref,
                    const MotorCtrlMeasure_t *fdb,
                    float dt_s)
{
    if (ctrl == NULL || fdb == NULL || !isfinite(ref)) return 0.0f;

    float pid_ref = ref;
    const MotorCtrlConfig_t *c = &ctrl->cfg;

    if ((c->close_loop & MOTOR_LOOP_ANGLE) && c->outer_loop == MOTOR_LOOP_ANGLE) {
        float angle_fdb = fdb->angle;
        if (c->angle_feedback_source == MOTOR_FEED_EXTERNAL &&
            c->other_angle_feedback_ptr != NULL) {
            angle_fdb = *c->other_angle_feedback_ptr;
        }
        pid_ref = MotorPidStep(&ctrl->angle_pid, pid_ref, angle_fdb, dt_s);
    }

    if ((c->close_loop & MOTOR_LOOP_SPEED) &&
        (c->outer_loop == MOTOR_LOOP_ANGLE || c->outer_loop == MOTOR_LOOP_SPEED)) {
        if ((c->feedforward_flags & MOTOR_FF_SPEED) && c->speed_feedforward_ptr != NULL) {
            pid_ref += *c->speed_feedforward_ptr;
        }
        float speed_fdb = fdb->speed;
        if (c->speed_feedback_source == MOTOR_FEED_EXTERNAL &&
            c->other_speed_feedback_ptr != NULL) {
            speed_fdb = *c->other_speed_feedback_ptr;
        }
        pid_ref = MotorPidStep(&ctrl->speed_pid, pid_ref, speed_fdb, dt_s);
    }

    if ((c->feedforward_flags & MOTOR_FF_CURRENT) && c->current_feedforward_ptr != NULL) {
        pid_ref += *c->current_feedforward_ptr;
    }

    if (c->close_loop & MOTOR_LOOP_CURRENT) {
        pid_ref = MotorPidStep(&ctrl->current_pid, pid_ref, fdb->current, dt_s);
    }

    if (c->output_max > 0.0f) {
        pid_ref = ClampFloat(pid_ref, c->output_max);
    }
    ctrl->last_output = pid_ref;
    return pid_ref;
}
