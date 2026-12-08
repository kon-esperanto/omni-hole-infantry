#include "single_yaw_gimbal.h"

#include "robot_param.h"

#if (GIMBAL_TYPE == GIMBAL_SINGLE_BIG_YAW)

#include "CAN_cmd_damiao.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#include "control_input.h"
#include "dual_yaw_can.h"
#include "gimbal.h"
#include "motor.h"
#include "pid.h"
#include "pitch_actuator.h"
#include "remote_control.h"
#include "robot_cmd.h"
#include "user_lib.h"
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

    /* 2ms 高频发布大 Yaw 相对角与底盘自转角速度给上板（用于前馈解耦与跟随投影） */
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

bool GimbalReadUpperState(BoardUpperState_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    return false;
}

bool GimbalReadRobotCmd(RobotCmdOutput_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    return false;
}

bool GimbalVisionFireAllowed(void) { return false; }
void GimbalFeedVtxPacket(const VtxInputPacket_t *packet) { (void)packet; }

#else
/*=============================================================================
 * 上板（云台板）：robot_cmd 集中仲裁 + 单大 Yaw 世界系闭环 + GM6020 Pitch 闭环
 *============================================================================*/

static ControlInputAdapter_t s_input_adapter;
static RobotCmdState_t s_robot_cmd_state;
static RobotCmdOutput_t s_robot_cmd_out;
static ControlInput_t s_ctrl_input;

static IMUAttitude_t s_imu_att;
static bool s_imu_att_valid;
static WorldYawPose s_world_pose;
static bool s_world_pose_valid;

static WorldYawState s_world_yaw_state;
static WorldPitchState s_world_pitch_state;
static pid_type_def s_pitch_angle_pid;
static pid_type_def s_pitch_vel_pid;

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

#if PC_LINK_ENABLE
static PcUsbSnapshot s_vision;
#endif

static void SnapshotRobotCmd(const RobotCmdOutput_t *src)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    s_robot_cmd_out = *src;
    __set_PRIMASK(mask);
}

void GimbalPublish(void) {}

void GimbalInit(void)
{
    ControlInputInit(&s_input_adapter);

    const RobotCmdConfig_t cmd_cfg = {
        .max_chassis_speed_m_s  = CHASSIS_RC_MAX_SPEED,
        .spin_chassis_speed_m_s = CHASSIS_SPIN_MAX_SPEED,
        .spin_wz_rad_s          = INFANTRY_SPIN_WZ_RAD_S,
        .hole_pass_speed_scale  = HOLE_PASS_SPEED_SCALE,
        .hole_pass_pitch_rad    = HOLE_PASS_PITCH_LEVEL_RAD,
    };
    RobotCmdInit(&s_robot_cmd_state, &cmd_cfg);

    const PitchActuatorConfig_t pitch_cfg = {
        .can_bus          = GIMBAL_DIRECT_PITCH_CAN,
        .motor_id         = GIMBAL_DIRECT_PITCH_ID,
        .direction        = GIMBAL_DIRECT_PITCH_DIRECTION,
        .zero_ecd         = GIMBAL_PITCH_GM6020_ZERO_ECD,
        .output_max       = MAX_OUT_GIMBAL_PITCH_VELOCITY,
        .use_current_mode = (PITCH_GM6020_CURRENT_MODE != 0U),
    };
    PitchActuatorInit(&pitch_cfg);

    const fp32 pitch_ang_pid[3] = {
        KP_GIMBAL_PITCH_ANGLE, KI_GIMBAL_PITCH_ANGLE, KD_GIMBAL_PITCH_ANGLE
    };
    const fp32 pitch_vel_pid[3] = {
        KP_GIMBAL_PITCH_VELOCITY, KI_GIMBAL_PITCH_VELOCITY, KD_GIMBAL_PITCH_VELOCITY
    };
    PID_init(&s_pitch_angle_pid, PID_POSITION, pitch_ang_pid,
             MAX_OUT_GIMBAL_PITCH_ANGLE, MAX_IOUT_GIMBAL_PITCH_ANGLE);
    PID_init(&s_pitch_vel_pid, PID_POSITION, pitch_vel_pid,
             MAX_OUT_GIMBAL_PITCH_VELOCITY, MAX_IOUT_GIMBAL_PITCH_VELOCITY);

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
    const uint32_t now = HAL_GetTick();

    /* 1. 采集 DT7 原始快照 -> 统一操控输入抽象层 */
    RC_ctrl_t rc_snap = {0};
    Dt7RawInput_t dt7 = {0};
    dt7.online = RC_ReadSnapshot(&rc_snap);
    if (dt7.online) {
        memcpy(dt7.ch, rc_snap.rc.ch, sizeof(dt7.ch));
        dt7.s[0]    = (uint8_t)rc_snap.rc.s[0];
        dt7.s[1]    = (uint8_t)rc_snap.rc.s[1];
        dt7.mouse_x = rc_snap.mouse.x;
        dt7.mouse_y = rc_snap.mouse.y;
        dt7.press_l = rc_snap.mouse.press_l;
        dt7.press_r = rc_snap.mouse.press_r;
        dt7.key_v   = rc_snap.key.v;
    }
    ControlInputUpdate(&s_input_adapter, &dt7, now, &s_ctrl_input);

    /* 2. 读取上板 IMU、下板大 Yaw 反馈、Pitch GM6020 反馈与视觉快照 */
    s_imu_att_valid = IMU_ReadAttitude(&s_imu_att);
    s_big_yaw_fdb_valid = BoardLinkGetBigYawFeedback(&s_big_yaw_fdb);
    s_pitch_fdb_valid = PitchActuatorReadFeedback(&s_pitch_fdb);

    if (s_imu_att_valid) {
        const float pitch_j = s_pitch_fdb_valid ? s_pitch_fdb.angle_rad : 0.0f;
        s_world_pose_valid = WorldYawObserve(
            s_imu_att.q, s_imu_att.gyro, pitch_j, 0.0f, &s_world_pose);
    } else {
        s_world_pose_valid = false;
    }

#if PC_LINK_ENABLE
    PcUsbRead(&s_vision);
    /* 上行发布当前云台世界姿态与弹速给视觉上位机（43B 帧格式不变） */
    if (s_imu_att_valid && s_world_pose_valid) {
        BoardRefereeState_t ref = {0};
        const bool ref_ok = BoardLinkGetRefereeState(&ref);
        SpGimbalState tx_state = {
            .mode         = s_robot_cmd_out.auto_aim_active ? SP_VISION_AIM : SP_VISION_IDLE,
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

void GimbalSetMode(void)
{
    bool vis_valid = false;
    uint8_t vis_mode = SP_VISION_IDLE;
#if PC_LINK_ENABLE
    vis_valid = s_vision.online && s_vision.command_valid;
    vis_mode  = s_vision.command.mode;
#endif

    RobotCmdOutput_t next_cmd;
    RobotCmdStep(&s_robot_cmd_state, &s_ctrl_input, vis_valid, vis_mode, &next_cmd);
    SnapshotRobotCmd(&next_cmd);
}

void GimbalReference(void)
{
    const uint32_t now = HAL_GetTick();
    float dt = (float)(now - s_last_step_ms) * 0.001f;
    s_last_step_ms = now;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.002f;

    const RobotCmdOutput_t cmd = s_robot_cmd_out;
    if (!cmd.gimbal_enabled || !s_world_pose_valid) {
        s_targets_latched = false;
        s_prev_auto_aim = false;
        s_vision_fire_allowed = false;
        WorldYawReset(&s_world_yaw_state);
        WorldPitchReset(&s_world_pitch_state);
        PID_clear(&s_pitch_angle_pid);
        PID_clear(&s_pitch_vel_pid);
        s_big_yaw_vel_cmd = 0.0f;
        s_pitch_output_cmd = 0.0f;
        return;
    }

    /* 首次使能或松开右键退出自瞄时，同步当前 IMU 世界角实现无缝切换 */
    if (!s_targets_latched || (s_prev_auto_aim && !cmd.auto_aim_active)) {
        s_manual_yaw_target_rad   = s_world_pose.yaw;
        s_manual_pitch_target_rad = ClampFloat(
            s_world_pose.pitch, GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
        s_targets_latched = true;
    }
    s_prev_auto_aim = cmd.auto_aim_active;

    /* 1. 单大 Yaw 世界系闭环 -> 目标世界角速度 */
    float world_yaw_rate_target = 0.0f;
    s_vision_fire_allowed = false;

#if PC_LINK_ENABLE
    if (cmd.auto_aim_active) {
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
            .joint_limit     = SINGLE_YAW_PI, /* 大 Yaw 无限位滑环 */
            .joint_margin    = 0.0f,
            .j_yaw           = 0.0f,
            .yaw_k           = 0.0f,
        };
        const WorldYawInput wy_in = {
            .now_ms         = now,
            .received_ms    = s_vision.command_received_ms,
            .frame          = s_vision.command_count,
            .dt             = dt,
            .angle          = s_vision.command.yaw * SINGLE_YAW_VISION_YAW_SIGN,
            .rate           = s_vision.command.yaw_vel * SINGLE_YAW_VISION_YAW_SIGN *
                              SINGLE_YAW_VISION_VEL_FF_KV,
            .accel          = s_vision.command.yaw_acc * SINGLE_YAW_VISION_YAW_SIGN,
            .joint_angle    = 0.0f,
            .joint_rate     = 0.0f,
            .command_valid  = true,
            .feedback_valid = s_world_pose_valid,
            .pose           = s_world_pose,
        };
        WorldYawOutput wy_out = {0};
        WorldYawStep(&s_world_yaw_state, &wy_cfg, &wy_in, &wy_out);
        world_yaw_rate_target = wy_out.world_rate_target;
        s_vision_fire_allowed = wy_out.fire_allowed && cmd.vision_fire_request;
    } else
#endif
    {
        WorldYawReset(&s_world_yaw_state);
        const float manual_yaw_rate =
            s_ctrl_input.yaw_stick * SINGLE_YAW_RC_MAX_RATE -
            s_ctrl_input.mouse_x_raw * SINGLE_YAW_MOUSE_SENS_RAD_PER_COUNT / dt;
        s_manual_yaw_target_rad = WrapPi(
            s_manual_yaw_target_rad +
            s_ctrl_input.yaw_stick * SINGLE_YAW_RC_MAX_RATE * dt -
            s_ctrl_input.mouse_x_raw * SINGLE_YAW_MOUSE_SENS_RAD_PER_COUNT);
        const float yaw_err = WrapPi(s_manual_yaw_target_rad - s_world_pose.yaw);
        world_yaw_rate_target = ClampFloat(
            yaw_err * SINGLE_BIG_YAW_WORLD_KP + manual_yaw_rate * 0.15f,
            -GIMBAL_BIG_YAW_MAX_VEL_RAD_S,
            GIMBAL_BIG_YAW_MAX_VEL_RAD_S);
    }

    /* 关键前馈解耦：大 Yaw 关节速度 = 世界系目标角速度 - 底盘自转角速度 */
    const float chassis_rate =
        (s_big_yaw_fdb_valid && (s_big_yaw_fdb.flags & BIG_YAW_RATE_VALID)) ?
        s_big_yaw_fdb.chassis_rate_rad_s : 0.0f;
    s_big_yaw_vel_cmd = ClampFloat(
        world_yaw_rate_target - chassis_rate,
        -GIMBAL_BIG_YAW_MAX_VEL_RAD_S,
        GIMBAL_BIG_YAW_MAX_VEL_RAD_S);

    /* 2. Pitch 闭环（过洞锁水平 > 视觉自瞄 > 手动控制） */
    float pitch_rate_target = 0.0f;
    if (cmd.pitch_lock_level) {
        /* 过洞模式：强制锁定水平零位，屏蔽手动 Pitch 与自瞄 */
        WorldPitchReset(&s_world_pitch_state);
        s_manual_pitch_target_rad = cmd.pitch_lock_target_rad;
        pitch_rate_target = PID_calc(
            &s_pitch_angle_pid, s_world_pose.pitch, cmd.pitch_lock_target_rad);
    } else
#if PC_LINK_ENABLE
    if (cmd.auto_aim_active) {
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
            .received_ms    = s_vision.command_received_ms,
            .frame          = s_vision.command_count,
            .dt             = dt,
            .angle          = s_vision.command.pitch * SINGLE_YAW_VISION_PITCH_SIGN,
            .rate           = s_vision.command.pitch_vel * SINGLE_YAW_VISION_PITCH_SIGN *
                              SINGLE_YAW_VISION_VEL_FF_KV,
            .accel          = s_vision.command.pitch_acc * SINGLE_YAW_VISION_PITCH_SIGN,
            .imu_pitch      = s_world_pose.pitch,
            .imu_pitch_rate = s_world_pose.pitch_rate,
            .command_valid  = true,
            .feedback_valid = s_world_pose_valid,
        };
        WorldPitchOutput wp_out = {0};
        WorldPitchStep(&s_world_pitch_state, &wp_cfg, &wp_in, &wp_out);
        pitch_rate_target = wp_out.rate_cmd;
    } else
#endif
    {
        WorldPitchReset(&s_world_pitch_state);
        s_manual_pitch_target_rad = ClampFloat(
            s_manual_pitch_target_rad +
            s_ctrl_input.pitch_stick * SINGLE_PITCH_RC_MAX_RATE * dt -
            s_ctrl_input.mouse_y_raw * SINGLE_PITCH_MOUSE_SENS_RAD_PER_COUNT,
            GIMBAL_LOWER_LIMIT_PITCH,
            GIMBAL_UPPER_LIMIT_PITCH);
        pitch_rate_target = PID_calc(
            &s_pitch_angle_pid, s_world_pose.pitch, s_manual_pitch_target_rad);
    }

    /* 软限位保护：接近上下限时截断外冲角速度 */
    if (s_world_pose.pitch >= GIMBAL_UPPER_LIMIT_PITCH && pitch_rate_target > 0.0f) {
        pitch_rate_target = 0.0f;
    } else if (s_world_pose.pitch <= GIMBAL_LOWER_LIMIT_PITCH && pitch_rate_target < 0.0f) {
        pitch_rate_target = 0.0f;
    }

    /* 串级速度环 + 余弦重力前馈 */
    const float vel_out = PID_calc(&s_pitch_vel_pid, s_world_pose.pitch_rate, pitch_rate_target);
    const float grav_ff =
        GIMBAL_PITCH_GRAVITY_COS_OUT * cosf(s_world_pose.pitch) +
        GIMBAL_PITCH_GRAVITY_SIN_OUT * sinf(s_world_pose.pitch);
    s_pitch_output_cmd = ClampFloat(
        vel_out + grav_ff,
        -MAX_OUT_GIMBAL_PITCH_VELOCITY,
        MAX_OUT_GIMBAL_PITCH_VELOCITY);
}

void GimbalConsole(void) {}

void GimbalSendCmd(void)
{
    const RobotCmdOutput_t cmd = s_robot_cmd_out;

    /* 1. 驱动上板 Pitch GM6020 */
    if (cmd.gimbal_enabled && s_world_pose_valid &&
        (!PITCH_OFFLINE_PROTECTION_ENABLE || s_pitch_fdb_valid)) {
        PitchActuatorSetOutput(s_pitch_output_cmd);
    } else {
        PitchActuatorStop();
    }

    /* 2. 发布 2ms 高频大 Yaw 速度指令给下板 DM-J4310 */
    BigYawCommand_t yaw_cmd = {
        .relative_target_rad = 0.0f,
        .velocity_cmd_rad_s  = (cmd.gimbal_enabled && s_world_pose_valid) ? s_big_yaw_vel_cmd : 0.0f,
        .request             = (cmd.gimbal_enabled && s_world_pose_valid) ?
                               BIG_YAW_REQUEST_VELOCITY : BIG_YAW_REQUEST_HOLD,
        .valid               = cmd.gimbal_enabled && s_world_pose_valid,
    };
    BoardLinkPublishBigYawCommand(&yaw_cmd);

    /* 3. 将云台系平移投影到底盘系，并计算步兵跟随/小陀螺 Wz 发给下板 */
    BoardNavigation_t nav = {0};
    nav.mode  = cmd.chassis_mode;
    nav.flags = cmd.chassis_flags;
    nav.valid = cmd.gimbal_enabled;

    if (cmd.gimbal_enabled) {
        const float rel = s_big_yaw_fdb_valid ? s_big_yaw_fdb.relative_angle_rad : 0.0f;
        const float c = cosf(rel);
        const float s = sinf(rel);
        nav.vx_m_s = cmd.chassis_vx_m_s * c - cmd.chassis_vy_m_s * s;
        nav.vy_m_s = cmd.chassis_vx_m_s * s + cmd.chassis_vy_m_s * c;

        if (cmd.chassis_mode == BOARD_MODE_SPIN) {
            nav.wz_rad_s = cmd.chassis_wz_rad_s;
        } else if (cmd.chassis_mode == BOARD_MODE_FOLLOW && s_big_yaw_fdb_valid) {
            const float err = WrapPi(rel);
            if (fabsf(err) > CHASSIS_FOLLOW_DEADBAND_RAD) {
                nav.wz_rad_s = ClampFloat(
                    err * KP_CHASSIS_FOLLOW_GIMBAL,
                    -CHASSIS_RC_MAX_VELOCITY,
                    CHASSIS_RC_MAX_VELOCITY);
            }
        }
    }
    BoardLinkPublishNavigation(&nav);
}

bool GimbalReadUpperState(BoardUpperState_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    out->yaw_angle_rad   = s_world_pose_valid ? WrapPi(s_world_pose.yaw) : 0.0f;
    out->pitch_angle_rad = s_world_pose_valid ? WrapPi(s_world_pose.pitch) : 0.0f;
    out->valid           = s_world_pose_valid;
    if (s_world_pose_valid)             out->flags |= UPPER_STATE_VALID;
    if (s_robot_cmd_out.auto_aim_active) out->flags |= UPPER_AUTO_AIM_ACTIVE;
    if (s_pitch_fdb_valid)              out->flags |= UPPER_PITCH_ONLINE;
    if (s_robot_cmd_out.hole_pass_active) out->flags |= UPPER_HOLE_PASS_ACTIVE;
    return out->valid;
}

bool GimbalReadRobotCmd(RobotCmdOutput_t *out)
{
    if (out == NULL) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = s_robot_cmd_out;
    __set_PRIMASK(mask);
    return true;
}

bool GimbalVisionFireAllowed(void)
{
    return s_vision_fire_allowed;
}

void GimbalFeedVtxPacket(const VtxInputPacket_t *packet)
{
    if (packet == NULL) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ControlInputFeedVtxPacket(&s_input_adapter, packet);
    __set_PRIMASK(mask);
}

#endif /* GIMBAL_YAW_DOUBLE_ENABLE */

#endif /* GIMBAL_TYPE == GIMBAL_SINGLE_BIG_YAW */
