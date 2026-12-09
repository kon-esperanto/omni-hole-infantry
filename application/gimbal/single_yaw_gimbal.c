#include "single_yaw_gimbal.h"

#include "robot_param.h"

#if (GIMBAL_TYPE == GIMBAL_SINGLE_BIG_YAW)

#include "CAN_cmd_damiao.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "cmsis_os.h"
#include "dual_yaw_can.h"
#include "gimbal.h"
#include "message_center.h"
#include "motor.h"
#include "motor_controller.h"
#include "pid.h"
#include "pitch_actuator.h"
#include "robot_topics.h"
#include "world_pitch.h"
#include "world_yaw.h"
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
#endif

#include <math.h>
#include <string.h>

#define SINGLE_YAW_PI 3.14159265358979f

static float WrapPi(float angle)
{
    while (angle > SINGLE_YAW_PI) angle -= 2.0f * SINGLE_YAW_PI;
    while (angle < -SINGLE_YAW_PI) angle += 2.0f * SINGLE_YAW_PI;
    return angle;
}

static float ClampFloat(float v, float lo, float hi)
{
    if (!isfinite(v)) return 0.0f;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

#if (GIMBAL_YAW_DOUBLE_ENABLE == 1)
/*=============================================================================
 * 下板（底盘板）：DM-J4310 大 Yaw 2ms 速度执行器 + 反馈发布器
 *============================================================================*/

static Motor_s s_big_yaw_motor;
static float s_big_yaw_relative_rad;
static bool s_big_yaw_feedback_valid;
static bool s_dm_enabled;
static uint32_t s_last_dm_state_cmd_ms;
static BigYawCommand_t s_yaw_cmd;
static bool s_yaw_cmd_valid;
static IMUHeading_t s_chassis_imu;
static bool s_chassis_imu_valid;
static float s_dm_vel_cmd;

void GimbalPublish(void) {}

void GimbalInit(void)
{
    MotorInit(&s_big_yaw_motor,
              GIMBAL_DIRECT_YAW_ID,
              GIMBAL_DIRECT_YAW_CAN,
              GIMBAL_DIRECT_YAW_MOTOR_TYPE,
              GIMBAL_DIRECT_YAW_DIRECTION,
              GIMBAL_DIRECT_YAW_REDUCTION_RATIO,
              GIMBAL_DIRECT_YAW_MODE);
    s_big_yaw_relative_rad = 0.0f;
    s_big_yaw_feedback_valid = false;
    s_dm_enabled = false;
    s_last_dm_state_cmd_ms = 0U;
    s_dm_vel_cmd = 0.0f;
}

void GimbalObserver(void)
{
    GetMotorMeasure(&s_big_yaw_motor);
    s_chassis_imu_valid = IMU_ReadHeading(&s_chassis_imu);
    s_yaw_cmd_valid = BoardLinkGetBigYawCommand(&s_yaw_cmd);

    const bool motor_online = !s_big_yaw_motor.offline;
    if (motor_online && isfinite(s_big_yaw_motor.fdb.pos)) {
        const float rel = WrapPi(
            (s_big_yaw_motor.fdb.pos - GIMBAL_DIRECT_YAW_MID) *
            (float)GIMBAL_DIRECT_YAW_PLATFORM_SIGN);
        s_big_yaw_relative_rad = rel;
        s_big_yaw_feedback_valid = true;
    } else {
        s_big_yaw_feedback_valid = false;
    }

    BigYawFeedback_t fdb = {0};
    fdb.relative_angle_rad = s_big_yaw_relative_rad;
    fdb.chassis_rate_rad_s = s_chassis_imu_valid ?
        (s_chassis_imu.yaw_rate_rad_s * (float)CHASSIS_IMU_YAW_SIGN) : 0.0f;
    const float joint_vel = motor_online ?
        (s_big_yaw_motor.fdb.vel * (float)GIMBAL_DIRECT_YAW_PLATFORM_SIGN) : 0.0f;
    fdb.platform_rate_rad_s = fdb.chassis_rate_rad_s + joint_vel;
    if (s_big_yaw_feedback_valid) fdb.flags |= BIG_YAW_FEEDBACK_VALID;
    if (motor_online)             fdb.flags |= BIG_YAW_MOTOR_ONLINE | BIG_YAW_READY;
    if (s_chassis_imu_valid)      fdb.flags |= BIG_YAW_RATE_VALID;
    fdb.sample_ms = HAL_GetTick();
    BoardLinkPublishBigYawFeedback(&fdb);
}

void GimbalHandleException(void)
{
    if (s_big_yaw_motor.offline) {
        s_dm_enabled = false;
    }
}

void GimbalSetMode(void) {}

void GimbalReference(void)
{
    s_dm_vel_cmd = 0.0f;
    if (!s_yaw_cmd_valid || !s_yaw_cmd.valid || s_big_yaw_motor.offline) {
        return;
    }

    if (s_yaw_cmd.request == BIG_YAW_REQUEST_VELOCITY) {
        s_dm_vel_cmd = ClampFloat(
            s_yaw_cmd.velocity_cmd_rad_s,
            -GIMBAL_BIG_YAW_MAX_VEL_RAD_S,
            GIMBAL_BIG_YAW_MAX_VEL_RAD_S);
    } else if (s_yaw_cmd.request == BIG_YAW_REQUEST_HOME && s_big_yaw_feedback_valid) {
        const float err = WrapPi(s_yaw_cmd.relative_target_rad - s_big_yaw_relative_rad);
        if (fabsf(err) > GIMBAL_DIRECT_YAW_INIT_TOLERANCE_RAD) {
            s_dm_vel_cmd = ClampFloat(
                err * 4.0f,
                -GIMBAL_DIRECT_YAW_INIT_MAX_SPEED,
                GIMBAL_DIRECT_YAW_INIT_MAX_SPEED);
        }
    }
}

void GimbalConsole(void) {}

void GimbalSendCmd(void)
{
    const uint32_t now = HAL_GetTick();
    const bool want_enable =
        s_yaw_cmd_valid && s_yaw_cmd.valid &&
        s_yaw_cmd.request != BIG_YAW_REQUEST_HOLD &&
        !s_big_yaw_motor.offline;

    if (want_enable) {
        if (!s_dm_enabled &&
            (uint32_t)(now - s_last_dm_state_cmd_ms) >= GIMBAL_DIRECT_YAW_STATE_COMMAND_PERIOD_MS) {
            if (DmEnableChecked(&s_big_yaw_motor) == HAL_OK) {
                s_dm_enabled = true;
            }
            s_last_dm_state_cmd_ms = now;
        }
        s_big_yaw_motor.set.vel = s_dm_vel_cmd * (float)GIMBAL_DIRECT_YAW_PLATFORM_SIGN;
        (void)DmSpeedCtrlChecked(&s_big_yaw_motor);
    } else {
        s_big_yaw_motor.set.vel = 0.0f;
        (void)DmSpeedCtrlChecked(&s_big_yaw_motor);
        if (s_dm_enabled &&
            (uint32_t)(now - s_last_dm_state_cmd_ms) >= GIMBAL_DIRECT_YAW_STATE_COMMAND_PERIOD_MS) {
            (void)DmDisableChecked(&s_big_yaw_motor);
            s_dm_enabled = false;
            s_last_dm_state_cmd_ms = now;
        }
    }
}

float GetGimbalDeltaYawMid(void)
{
    return s_big_yaw_relative_rad;
}

bool GetGimbalInitJudgeReturn(void)
{
    return s_big_yaw_feedback_valid && !s_big_yaw_motor.offline;
}

fp32 CmdGimbalJointState(uint8_t axis)
{
    return (axis == AX_YAW) ? s_big_yaw_relative_rad : 0.0f;
}

#else
/*=============================================================================
 * 上板（云台板）：纯云台执行器（订阅 TOPIC_GIMBAL_CMD，发布 TOPIC_GIMBAL_FEED）
 *============================================================================*/

static Subscriber_t *s_gimbal_cmd_sub;
static Publisher_t *s_gimbal_feed_pub;
static GimbalCtrlMsg_t s_cmd;

static IMUAttitude_t s_imu_att;
static bool s_imu_att_valid;
static WorldYawPose s_world_pose;
static bool s_world_pose_valid;

static WorldYawState s_world_yaw_state;
static WorldPitchState s_world_pitch_state;
static MotorCtrl_t s_pitch_ctrl;
static float s_pitch_speed_ff;
static float s_pitch_grav_ff;

static BigYawFeedback_t s_big_yaw_fdb;
static bool s_big_yaw_fdb_valid;
static PitchActuatorFeedback_t s_pitch_fdb;
static bool s_pitch_fdb_valid;

static float s_manual_yaw_target_rad;
static float s_manual_pitch_target_rad;
static bool s_targets_latched;
static bool s_prev_auto_aim;
static uint32_t s_last_step_ms;

static float s_big_yaw_vel_cmd;
static float s_pitch_output_cmd;
static bool s_vision_fire_allowed;

void GimbalPublish(void) {}

void GimbalInit(void)
{
    s_gimbal_cmd_sub  = SubRegister(TOPIC_GIMBAL_CMD, sizeof(GimbalCtrlMsg_t));
    s_gimbal_feed_pub = PubRegister(TOPIC_GIMBAL_FEED, sizeof(GimbalFeedMsg_t));
    memset(&s_cmd, 0, sizeof(s_cmd));

    const PitchActuatorConfig_t pitch_cfg = {
        .can_bus          = GIMBAL_DIRECT_PITCH_CAN,
        .motor_id         = GIMBAL_DIRECT_PITCH_ID,
        .direction        = GIMBAL_DIRECT_PITCH_DIRECTION,
        .zero_ecd         = GIMBAL_PITCH_GM6020_ZERO_ECD,
        .output_max       = MAX_OUT_GIMBAL_PITCH_VELOCITY,
        .use_current_mode = (PITCH_GM6020_CURRENT_MODE != 0U),
    };
    PitchActuatorInit(&pitch_cfg);

    /* Pitch 声明式串级控制器：环路组合、反馈源、前馈开关与 PID 全由 robot_param_omni_gimbal.h 决定 */
    const MotorCtrlConfig_t pitch_ctrl_cfg = {
        .angle_pid = {
            .kp = KP_GIMBAL_PITCH_ANGLE,
            .ki = KI_GIMBAL_PITCH_ANGLE,
            .kd = KD_GIMBAL_PITCH_ANGLE,
            .max_out  = MAX_OUT_GIMBAL_PITCH_ANGLE,
            .max_iout = MAX_IOUT_GIMBAL_PITCH_ANGLE,
            .deadband = DEADBAND_GIMBAL_PITCH_ANGLE,
            .derivative_on_measurement = true,
        },
        .speed_pid = {
            .kp = KP_GIMBAL_PITCH_VELOCITY,
            .ki = KI_GIMBAL_PITCH_VELOCITY,
            .kd = KD_GIMBAL_PITCH_VELOCITY,
            .max_out  = MAX_OUT_GIMBAL_PITCH_VELOCITY,
            .max_iout = MAX_IOUT_GIMBAL_PITCH_VELOCITY,
            .deadband = 0.0f,
            .derivative_on_measurement = true,
        },
        .outer_loop               = PITCH_CTRL_OUTER_LOOP,
        .close_loop               = PITCH_CTRL_CLOSE_LOOP,
        .angle_feedback_source    = PITCH_CTRL_ANGLE_FEEDBACK,
        .speed_feedback_source    = PITCH_CTRL_SPEED_FEEDBACK,
        .feedforward_flags        = PITCH_CTRL_FEEDFORWARD,
        .other_angle_feedback_ptr = &s_world_pose.pitch,
        .other_speed_feedback_ptr = &s_world_pose.pitch_rate,
        .speed_feedforward_ptr    = &s_pitch_speed_ff,
        .current_feedforward_ptr  = &s_pitch_grav_ff,
        .output_max               = MAX_OUT_GIMBAL_PITCH_VELOCITY,
    };
    MotorCtrlInit(&s_pitch_ctrl, &pitch_ctrl_cfg);
    s_pitch_speed_ff = 0.0f;
    s_pitch_grav_ff  = 0.0f;

    WorldYawReset(&s_world_yaw_state);
    WorldPitchReset(&s_world_pitch_state);

    s_targets_latched = false;
    s_prev_auto_aim = false;
    s_last_step_ms = HAL_GetTick();
    s_big_yaw_vel_cmd = 0.0f;
    s_pitch_output_cmd = 0.0f;
    s_vision_fire_allowed = false;
}

void GimbalObserver(void)
{
    /* 1. 订阅 robot_cmd 发布的云台控制指令 */
    (void)SubGetMessage(s_gimbal_cmd_sub, &s_cmd);

    /* 2. 读取上板 IMU、下板大 Yaw 反馈与 Pitch GM6020 反馈 */
    s_imu_att_valid     = IMU_ReadAttitude(&s_imu_att);
    s_big_yaw_fdb_valid = BoardLinkGetBigYawFeedback(&s_big_yaw_fdb);
    s_pitch_fdb_valid   = PitchActuatorReadFeedback(&s_pitch_fdb);

    if (s_imu_att_valid) {
        const float pitch_j = s_pitch_fdb_valid ? s_pitch_fdb.angle_rad : 0.0f;
        s_world_pose_valid = WorldYawObserve(
            s_imu_att.q, s_imu_att.gyro, pitch_j, 0.0f, &s_world_pose);
    } else {
        s_world_pose_valid = false;
    }

#if PC_LINK_ENABLE
    if (s_imu_att_valid && s_world_pose_valid) {
        BoardRefereeState_t ref = {0};
        const bool ref_ok = BoardLinkGetRefereeState(&ref);
        SpGimbalState tx_state = {
            .mode         = s_cmd.auto_aim_active ? SP_VISION_AIM : SP_VISION_IDLE,
            .q            = { s_imu_att.q[0], s_imu_att.q[1], s_imu_att.q[2], s_imu_att.q[3] },
            .yaw          = s_world_pose.yaw,
            .yaw_vel      = s_world_pose.yaw_rate,
            .pitch        = s_world_pose.pitch,
            .pitch_vel    = s_world_pose.pitch_rate,
            .bullet_speed = (ref_ok && ref.bullet_speed_m_s > 5.0f) ? ref.bullet_speed_m_s : 24.0f,
            .bullet_count = 0U,
        };
        PcUsbSetState(&tx_state);
    }
#endif
}

void GimbalHandleException(void) {}
void GimbalSetMode(void) {}

void GimbalReference(void)
{
    const uint32_t now = HAL_GetTick();
    float dt = (float)(now - s_last_step_ms) * 0.001f;
    s_last_step_ms = now;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.002f;

    if (!s_cmd.enabled || !s_world_pose_valid) {
        s_targets_latched = false;
        s_prev_auto_aim = false;
        s_vision_fire_allowed = false;
        WorldYawReset(&s_world_yaw_state);
        WorldPitchReset(&s_world_pitch_state);
        MotorCtrlReset(&s_pitch_ctrl);
        s_big_yaw_vel_cmd = 0.0f;
        s_pitch_output_cmd = 0.0f;
        return;
    }

    if (!s_targets_latched || (s_prev_auto_aim && !s_cmd.auto_aim_active)) {
        s_manual_yaw_target_rad   = s_world_pose.yaw;
        s_manual_pitch_target_rad = ClampFloat(
            s_world_pose.pitch, GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
        s_targets_latched = true;
    }
    s_prev_auto_aim = s_cmd.auto_aim_active;

    /* 1. 单大 Yaw 世界系闭环 -> 目标世界角速度 */
    float world_yaw_rate_target = 0.0f;
    s_vision_fire_allowed = false;

#if PC_LINK_ENABLE
    if (s_cmd.auto_aim_active) {
        const WorldYawConfig wy_cfg = {
            .calibrated      = true,
            .angle_kp        = SINGLE_BIG_YAW_WORLD_KP,
            .speed_kp        = 1.0f,
            .speed_ki        = 0.0f,
            .integral_max    = 0.0f,
            .voltage_max     = GIMBAL_BIG_YAW_MAX_VEL_RAD_S,
            .world_rate_max  = GIMBAL_BIG_YAW_MAX_VEL_RAD_S,
            .world_accel_max = 40.0f,
            .brake_accel     = 30.0f,
            .joint_limit     = SINGLE_YAW_PI,
            .joint_margin    = 0.0f,
            .j_yaw           = 0.0f,
            .yaw_k           = 0.0f,
        };
        const WorldYawInput wy_in = {
            .now_ms         = now,
            .received_ms    = s_cmd.vision_received_ms,
            .frame          = s_cmd.vision_frame_count,
            .dt             = dt,
            .angle          = s_cmd.vision_yaw * SINGLE_YAW_VISION_YAW_SIGN,
            .rate           = s_cmd.vision_yaw_vel * SINGLE_YAW_VISION_YAW_SIGN *
                              SINGLE_YAW_VISION_VEL_FF_KV,
            .accel          = s_cmd.vision_yaw_acc * SINGLE_YAW_VISION_YAW_SIGN,
            .joint_angle    = 0.0f,
            .joint_rate     = 0.0f,
            .command_valid  = true,
            .feedback_valid = s_world_pose_valid,
            .pose           = s_world_pose,
        };
        WorldYawOutput wy_out = {0};
        WorldYawStep(&s_world_yaw_state, &wy_cfg, &wy_in, &wy_out);
        world_yaw_rate_target = wy_out.world_rate_target;
        s_vision_fire_allowed = wy_out.fire_allowed && s_cmd.vision_fire_request;
    } else
#endif
    {
        WorldYawReset(&s_world_yaw_state);
        const float manual_yaw_rate =
            s_cmd.yaw_stick * SINGLE_YAW_RC_MAX_RATE -
            s_cmd.mouse_x_raw * SINGLE_YAW_MOUSE_SENS_RAD_PER_COUNT / dt;
        s_manual_yaw_target_rad = WrapPi(
            s_manual_yaw_target_rad +
            s_cmd.yaw_stick * SINGLE_YAW_RC_MAX_RATE * dt -
            s_cmd.mouse_x_raw * SINGLE_YAW_MOUSE_SENS_RAD_PER_COUNT);
        const float yaw_err = WrapPi(s_manual_yaw_target_rad - s_world_pose.yaw);
        world_yaw_rate_target = ClampFloat(
            yaw_err * SINGLE_BIG_YAW_WORLD_KP + manual_yaw_rate * 0.15f,
            -GIMBAL_BIG_YAW_MAX_VEL_RAD_S,
            GIMBAL_BIG_YAW_MAX_VEL_RAD_S);
    }

    /* 底盘自转角速度前馈解耦 */
    const float chassis_rate =
        (s_big_yaw_fdb_valid && (s_big_yaw_fdb.flags & BIG_YAW_RATE_VALID)) ?
        s_big_yaw_fdb.chassis_rate_rad_s : 0.0f;
    s_big_yaw_vel_cmd = ClampFloat(
        world_yaw_rate_target - chassis_rate,
        -GIMBAL_BIG_YAW_MAX_VEL_RAD_S,
        GIMBAL_BIG_YAW_MAX_VEL_RAD_S);

    /* 2. Pitch 闭环（过洞锁水平 > 视觉自瞄 > 手动控制），经声明式 MotorCtrlCalc 计算 */
    s_pitch_speed_ff = 0.0f;
    s_pitch_grav_ff =
        GIMBAL_PITCH_GRAVITY_COS_OUT * cosf(s_world_pose.pitch) +
        GIMBAL_PITCH_GRAVITY_SIN_OUT * sinf(s_world_pose.pitch);

    const MotorCtrlMeasure_t pitch_fdb = {
        .angle   = s_pitch_fdb_valid ? s_pitch_fdb.angle_rad : s_world_pose.pitch,
        .speed   = s_pitch_fdb_valid ? s_pitch_fdb.vel_rad_s : s_world_pose.pitch_rate,
        .current = 0.0f,
    };

    if (s_cmd.pitch_lock_level) {
        WorldPitchReset(&s_world_pitch_state);
        MotorCtrlSetLoop(&s_pitch_ctrl, PITCH_CTRL_OUTER_LOOP, PITCH_CTRL_CLOSE_LOOP);
        s_manual_pitch_target_rad = s_cmd.pitch_lock_target_rad;
        s_pitch_output_cmd = MotorCtrlCalc(
            &s_pitch_ctrl, s_cmd.pitch_lock_target_rad, &pitch_fdb, dt);
    } else
#if PC_LINK_ENABLE
    if (s_cmd.auto_aim_active) {
        const WorldPitchConfig wp_cfg = {
            .calibrated      = true,
            .angle_kp        = KP_GIMBAL_PITCH_ANGLE,
            .world_rate_max  = MAX_OUT_GIMBAL_PITCH_ANGLE,
            .world_accel_max = 30.0f,
            .joint_limit     = GIMBAL_UPPER_LIMIT_PITCH,
            .joint_margin    = GIMBAL_PITCH_LIMIT_MARGIN,
            .j_pitch         = 0.0f,
        };
        const WorldPitchInput wp_in = {
            .now_ms         = now,
            .received_ms    = s_cmd.vision_received_ms,
            .frame          = s_cmd.vision_frame_count,
            .dt             = dt,
            .angle          = s_cmd.vision_pitch * SINGLE_YAW_VISION_PITCH_SIGN,
            .rate           = s_cmd.vision_pitch_vel * SINGLE_YAW_VISION_PITCH_SIGN *
                              SINGLE_YAW_VISION_VEL_FF_KV,
            .accel          = s_cmd.vision_pitch_acc * SINGLE_YAW_VISION_PITCH_SIGN,
            .imu_pitch      = s_world_pose.pitch,
            .imu_pitch_rate = s_world_pose.pitch_rate,
            .command_valid  = true,
            .feedback_valid = s_world_pose_valid,
        };
        WorldPitchOutput wp_out = {0};
        WorldPitchStep(&s_world_pitch_state, &wp_cfg, &wp_in, &wp_out);
        /* 视觉自瞄由 WorldPitch 输出目标角速度 -> 声明式切至速度内环 + 重力前馈 */
        MotorCtrlSetLoop(&s_pitch_ctrl, MOTOR_LOOP_SPEED, MOTOR_LOOP_SPEED);
        float rate_cmd = wp_out.rate_cmd;
        if (s_world_pose.pitch >= GIMBAL_UPPER_LIMIT_PITCH && rate_cmd > 0.0f) rate_cmd = 0.0f;
        if (s_world_pose.pitch <= GIMBAL_LOWER_LIMIT_PITCH && rate_cmd < 0.0f) rate_cmd = 0.0f;
        s_pitch_output_cmd = MotorCtrlCalc(&s_pitch_ctrl, rate_cmd, &pitch_fdb, dt);
    } else
#endif
    {
        WorldPitchReset(&s_world_pitch_state);
        MotorCtrlSetLoop(&s_pitch_ctrl, PITCH_CTRL_OUTER_LOOP, PITCH_CTRL_CLOSE_LOOP);
        s_manual_pitch_target_rad = ClampFloat(
            s_manual_pitch_target_rad +
            s_cmd.pitch_stick * SINGLE_PITCH_RC_MAX_RATE * dt -
            s_cmd.mouse_y_raw * SINGLE_PITCH_MOUSE_SENS_RAD_PER_COUNT,
            GIMBAL_LOWER_LIMIT_PITCH,
            GIMBAL_UPPER_LIMIT_PITCH);
        float ref_val = (PITCH_CTRL_OUTER_LOOP == MOTOR_LOOP_SPEED) ?
            (s_cmd.pitch_stick * SINGLE_PITCH_RC_MAX_RATE) : s_manual_pitch_target_rad;
        s_pitch_output_cmd = MotorCtrlCalc(&s_pitch_ctrl, ref_val, &pitch_fdb, dt);
    }
}

void GimbalConsole(void) {}

void GimbalSendCmd(void)
{
    /* 1. 驱动上板 Pitch GM6020 */
    if (s_cmd.enabled && s_world_pose_valid &&
        (!PITCH_OFFLINE_PROTECTION_ENABLE || s_pitch_fdb_valid)) {
        PitchActuatorSetOutput(s_pitch_output_cmd);
    } else {
        PitchActuatorStop();
    }

    /* 2. 发布 2ms 高频大 Yaw 速度指令给下板 DM-J4310 */
    BigYawCommand_t yaw_cmd = {
        .relative_target_rad = 0.0f,
        .velocity_cmd_rad_s  = (s_cmd.enabled && s_world_pose_valid) ? s_big_yaw_vel_cmd : 0.0f,
        .request             = (s_cmd.enabled && s_world_pose_valid) ?
                               BIG_YAW_REQUEST_VELOCITY : BIG_YAW_REQUEST_HOLD,
        .valid               = s_cmd.enabled && s_world_pose_valid,
    };
    BoardLinkPublishBigYawCommand(&yaw_cmd);

    /* 3. 发布 TOPIC_GIMBAL_FEED 给 robot_cmd 和 communication */
    const GimbalFeedMsg_t feed = {
        .yaw_world_rad       = s_world_pose_valid ? WrapPi(s_world_pose.yaw) : 0.0f,
        .pitch_world_rad     = s_world_pose_valid ? WrapPi(s_world_pose.pitch) : 0.0f,
        .imu_valid           = s_world_pose_valid,
        .pitch_online        = s_pitch_fdb_valid,
        .auto_aim_active     = s_cmd.auto_aim_active,
        .hole_pass_active    = s_cmd.hole_pass_active,
        .vision_fire_allowed = s_vision_fire_allowed,
    };
    (void)PubPushMessage(s_gimbal_feed_pub, &feed);
}

#endif /* GIMBAL_YAW_DOUBLE_ENABLE */

#endif /* GIMBAL_TYPE == GIMBAL_SINGLE_BIG_YAW */
