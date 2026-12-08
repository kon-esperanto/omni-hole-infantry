#include "robot_cmd_app.h"

#include "robot_param.h"

#if (ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL) && (GIMBAL_TYPE == GIMBAL_SINGLE_BIG_YAW)

#include "dual_yaw_can.h"
#include "main.h"
#include "message_center.h"
#include "remote_control.h"
#include "robot_cmd.h"
#include "robot_topics.h"
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
#endif

#include <math.h>
#include <string.h>

#define ROBOT_CMD_PI 3.14159265358979f

static ControlInputAdapter_t s_input_adapter;
static RobotCmdState_t s_cmd_state;

static Publisher_t *s_gimbal_cmd_pub;
static Publisher_t *s_shoot_cmd_pub;
static Subscriber_t *s_gimbal_feed_sub;

static GimbalFeedMsg_t s_last_gimbal_feed;
static bool s_initialized;

static float WrapPi(float angle)
{
    while (angle > ROBOT_CMD_PI) angle -= 2.0f * ROBOT_CMD_PI;
    while (angle < -ROBOT_CMD_PI) angle += 2.0f * ROBOT_CMD_PI;
    return angle;
}

static float ClampFloat(float v, float lo, float hi)
{
    if (!isfinite(v)) return 0.0f;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void RobotCmdAppInit(void)
{
    if (s_initialized) return;
    ControlInputInit(&s_input_adapter);

    const RobotCmdConfig_t cfg = {
        .max_chassis_speed_m_s  = CHASSIS_RC_MAX_SPEED,
        .spin_chassis_speed_m_s = CHASSIS_SPIN_MAX_SPEED,
        .spin_wz_rad_s          = INFANTRY_SPIN_WZ_RAD_S,
        .hole_pass_speed_scale  = HOLE_PASS_SPEED_SCALE,
        .hole_pass_pitch_rad    = HOLE_PASS_PITCH_LEVEL_RAD,
    };
    RobotCmdInit(&s_cmd_state, &cfg);

    s_gimbal_cmd_pub  = PubRegister(TOPIC_GIMBAL_CMD, sizeof(GimbalCtrlMsg_t));
    s_shoot_cmd_pub   = PubRegister(TOPIC_SHOOT_CMD, sizeof(ShootCtrlMsg_t));
    s_gimbal_feed_sub = SubRegister(TOPIC_GIMBAL_FEED, sizeof(GimbalFeedMsg_t));
    memset(&s_last_gimbal_feed, 0, sizeof(s_last_gimbal_feed));
    s_initialized = true;
}

void RobotCmdAppStep(void)
{
    if (!s_initialized) RobotCmdAppInit();

    const uint32_t now = HAL_GetTick();

    /* 1. 订阅云台最新反馈（用于视觉开火二次确认等） */
    (void)SubGetMessage(s_gimbal_feed_sub, &s_last_gimbal_feed);

    /* 2. 读取 DT7 并经统一输入抽象层与图传链路仲裁 */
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

    ControlInput_t ctrl_in;
    ControlInputUpdate(&s_input_adapter, &dt7, now, &ctrl_in);

    /* 3. 读取视觉快照（37B/43B USB CDC，自动忽略 SEARCH） */
    bool vis_valid = false;
    uint8_t vis_mode = SP_VISION_IDLE;
#if PC_LINK_ENABLE
    PcUsbSnapshot vision = {0};
    PcUsbRead(&vision);
    vis_valid = vision.online && vision.command_valid;
    vis_mode  = vision.command.mode;
#endif

    /* 4. 集中命令仲裁（默认跟随 / 高速小陀螺 / 一键过洞 4 条规范 / 自瞄门控） */
    RobotCmdOutput_t cmd;
    RobotCmdStep(&s_cmd_state, &ctrl_in, vis_valid, vis_mode, &cmd);

    /* 5. 发布 TOPIC_GIMBAL_CMD 给云台应用 */
    GimbalCtrlMsg_t gimbal_msg = {
        .enabled               = cmd.gimbal_enabled,
        .hole_pass_active      = cmd.hole_pass_active,
        .pitch_lock_level      = cmd.pitch_lock_level,
        .pitch_lock_target_rad = cmd.pitch_lock_target_rad,
        .auto_aim_active       = cmd.auto_aim_active,
        .vision_fire_request   = cmd.vision_fire_request,
        .yaw_stick             = ctrl_in.yaw_stick,
        .pitch_stick           = ctrl_in.pitch_stick,
        .mouse_x_raw           = ctrl_in.mouse_x_raw,
        .mouse_y_raw           = ctrl_in.mouse_y_raw,
    };
#if PC_LINK_ENABLE
    if (cmd.auto_aim_active) {
        gimbal_msg.vision_yaw         = vision.command.yaw;
        gimbal_msg.vision_yaw_vel     = vision.command.yaw_vel;
        gimbal_msg.vision_yaw_acc     = vision.command.yaw_acc;
        gimbal_msg.vision_pitch       = vision.command.pitch;
        gimbal_msg.vision_pitch_vel   = vision.command.pitch_vel;
        gimbal_msg.vision_pitch_acc   = vision.command.pitch_acc;
        gimbal_msg.vision_received_ms = vision.command_received_ms;
        gimbal_msg.vision_frame_count = vision.command_count;
    }
#endif
    (void)PubPushMessage(s_gimbal_cmd_pub, &gimbal_msg);

    /* 6. 发布 TOPIC_SHOOT_CMD 给发射应用（叠加云台跟踪稳定门控） */
    ShootCtrlMsg_t shoot_msg = {
        .enabled             = cmd.gimbal_enabled,
        .fric_enabled        = cmd.fric_enabled,
        .fire_allowed        = cmd.fire_allowed,
        .manual_fire_request = cmd.manual_fire_request,
        .vision_fire_request = cmd.vision_fire_request && s_last_gimbal_feed.vision_fire_allowed,
    };
    (void)PubPushMessage(s_shoot_cmd_pub, &shoot_msg);

    /* 7. 将大 Yaw 坐标系底盘速度投影到底盘坐标系，经 CAN2 发给下板 */
    BigYawFeedback_t big_yaw_fdb = {0};
    const bool fdb_ok = BoardLinkGetBigYawFeedback(&big_yaw_fdb);

    BoardNavigation_t nav = {0};
    nav.mode  = cmd.chassis_mode;
    nav.flags = cmd.chassis_flags;
    nav.valid = cmd.gimbal_enabled;

    if (cmd.gimbal_enabled) {
        const float rel = fdb_ok ? big_yaw_fdb.relative_angle_rad : 0.0f;
        const float c = cosf(rel);
        const float s = sinf(rel);
        nav.vx_m_s = cmd.chassis_vx_m_s * c - cmd.chassis_vy_m_s * s;
        nav.vy_m_s = cmd.chassis_vx_m_s * s + cmd.chassis_vy_m_s * c;

        if (cmd.chassis_mode == BOARD_MODE_SPIN) {
            nav.wz_rad_s = cmd.chassis_wz_rad_s;
        } else if (cmd.chassis_mode == BOARD_MODE_FOLLOW && fdb_ok) {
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

void RobotCmdAppFeedVtxPacket(const VtxInputPacket_t *packet)
{
    if (packet == NULL) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ControlInputFeedVtxPacket(&s_input_adapter, packet);
    __set_PRIMASK(mask);
}

#else
void RobotCmdAppInit(void) {}
void RobotCmdAppStep(void) {}
void RobotCmdAppFeedVtxPacket(const VtxInputPacket_t *packet) { (void)packet; }
#endif
