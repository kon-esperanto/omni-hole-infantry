#include "motor_controller.h"

#include <math.h>
#include <string.h>

static float ClampFloat(float v, float limit)
{
    if (!isfinite(v)) return 0.0f;
    if (limit <= 0.0f) return v;
    if (v > limit) return limit;
    if (v < -limit) return -limit;
    return v;
}

static void PidReset(MotorPidState_t *pid)
{
    pid->iout = 0.0f;
    pid->prev_err = 0.0f;
    pid->prev_fdb = 0.0f;
    pid->out = 0.0f;
    pid->initialized = false;
}

static float PidCalcStep(MotorPidState_t *pid, float ref, float fdb, float dt_s)
{
    if (!isfinite(ref) || !isfinite(fdb)) {
        PidReset(pid);
        return 0.0f;
    }

    const MotorPidParam_t *p = &pid->param;
    float err = ref - fdb;
    if (p->deadband > 0.0f && fabsf(err) <= p->deadband) {
        err = 0.0f;
    }

    const float pout = p->kp * err;

    /* 梯形积分 + 积分限幅（dt_s > 0 时按时间积分，否则按离散步） */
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
    PidReset(&ctrl->angle_pid);
    PidReset(&ctrl->speed_pid);
    PidReset(&ctrl->current_pid);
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
            PidReset(&ctrl->angle_pid);
        }
    } else if (loop == MOTOR_LOOP_SPEED) {
        if (ctrl->cfg.speed_feedback_source != source) {
            ctrl->cfg.speed_feedback_source = source;
            PidReset(&ctrl->speed_pid);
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

    /* 1. 角度外环 */
    if ((c->close_loop & MOTOR_LOOP_ANGLE) && c->outer_loop == MOTOR_LOOP_ANGLE) {
        float angle_fdb = fdb->angle;
        if (c->angle_feedback_source == MOTOR_FEED_EXTERNAL &&
            c->other_angle_feedback_ptr != NULL) {
            angle_fdb = *c->other_angle_feedback_ptr;
        }
        pid_ref = PidCalcStep(&ctrl->angle_pid, pid_ref, angle_fdb, dt_s);
    }

    /* 2. 速度环（可选叠加外部速度前馈） */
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
        pid_ref = PidCalcStep(&ctrl->speed_pid, pid_ref, speed_fdb, dt_s);
    }

    /* 3. 电流前馈叠加 */
    if ((c->feedforward_flags & MOTOR_FF_CURRENT) && c->current_feedforward_ptr != NULL) {
        pid_ref += *c->current_feedforward_ptr;
    }

    /* 4. 电流内环（可选） */
    if (c->close_loop & MOTOR_LOOP_CURRENT) {
        pid_ref = PidCalcStep(&ctrl->current_pid, pid_ref, fdb->current, dt_s);
    }

    if (c->output_max > 0.0f) {
        pid_ref = ClampFloat(pid_ref, c->output_max);
    }
    ctrl->last_output = pid_ref;
    return pid_ref;
}
