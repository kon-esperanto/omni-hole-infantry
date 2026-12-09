#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "control_input.h"
#include "message_center.h"
#include "motor_controller.h"
#include "robot_cmd.h"
#include "robot_topics.h"

static bool Near(float a, float b, float eps)
{
    return fabsf(a - b) <= eps;
}

static void TestDt7AndVtxArbitration(void)
{
    ControlInputAdapter_t adapter;
    ControlInputInit(&adapter);
    ControlInput_t out;

    /* 两者均离线 -> DISABLED */
    Dt7RawInput_t dt7 = {0};
    ControlInputUpdate(&adapter, &dt7, 100U, &out);
    assert(out.source == CONTROL_SOURCE_NONE);
    assert(!out.enabled);

    /* 仅图传在线 -> VTX 接管，WASD + 右键 + V 生效 */
    VtxInputPacket_t vtx = {
        .mouse_x = 120,
        .mouse_y = -40,
        .press_r = 1U,
        .key_v   = KEY_BIND_FORWARD | KEY_BIND_BOOST,
        .timestamp_ms = 120U,
        .valid = true,
    };
    ControlInputFeedVtxPacket(&adapter, &vtx);
    ControlInputUpdate(&adapter, &dt7, 200U, &out);
    assert(out.source == CONTROL_SOURCE_VTX);
    assert(out.enabled);
    assert(Near(out.move_x, 1.0f, 1e-4f));
    assert(out.mouse_auto_aim_hold);
    assert(out.boost_hold);

    /* DT7 上线 -> 立即抢占优先权 */
    dt7.online = true;
    dt7.s[0] = 3U; /* S1 MID = 跟随 */
    dt7.s[1] = 2U; /* S2 DOWN = 手动 */
    dt7.ch[3] = 330;
    ControlInputUpdate(&adapter, &dt7, 220U, &out);
    assert(out.source == CONTROL_SOURCE_DT7);
    assert(out.enabled);
    assert(Near(out.move_x, 0.5f, 1e-3f));

    /* 图传超时 + DT7 离线 -> 安全失能 */
    dt7.online = false;
    ControlInputUpdate(&adapter, &dt7, 500U, &out);
    assert(out.source == CONTROL_SOURCE_NONE);
    assert(!out.enabled);
}

static void TestHolePassFourRulesAndSpin(void)
{
    ControlInputAdapter_t adapter;
    ControlInputInit(&adapter);
    RobotCmdState_t cmd_state;
    const RobotCmdConfig_t cfg = {
        .max_chassis_speed_m_s  = 2.0f,
        .spin_chassis_speed_m_s = 1.5f,
        .spin_wz_rad_s          = 8.0f,
        .hole_pass_speed_scale  = 0.55f,
        .hole_pass_pitch_rad    = 0.0f,
    };
    RobotCmdInit(&cmd_state, &cfg);

    Dt7RawInput_t dt7 = {0};
    ControlInput_t in;
    RobotCmdOutput_t cmd;

    /* 1. 常规模式：默认底盘跟随，按键 F 开启高速小陀螺，右键+视觉 AIM 允许自瞄 */
    VtxInputPacket_t vtx = {
        .press_r = 1U,
        .press_l = 1U,
        .key_v   = KEY_BIND_FORWARD | KEY_BIND_SPIN | KEY_BIND_FRIC | KEY_BIND_BOOST,
        .timestamp_ms = 100U,
        .valid = true,
    };
    ControlInputFeedVtxPacket(&adapter, &vtx);
    ControlInputUpdate(&adapter, &dt7, 110U, &in);
    RobotCmdStep(&cmd_state, &in, true, SP_VISION_AIM_FIRE, &cmd);
    assert(cmd.robot_mode == ROBOT_MODE_SPIN);
    assert(cmd.chassis_mode == BOARD_MODE_SPIN);
    assert(Near(cmd.chassis_wz_rad_s, 8.0f, 1e-4f));
    assert((cmd.chassis_flags & NAV_FLAG_BOOST) != 0U);
    assert(cmd.auto_aim_active);
    assert(cmd.fric_enabled);
    assert(cmd.fire_allowed);
    assert(cmd.manual_fire_request);
    assert(cmd.vision_fire_request);

    /* 2. 单击 V 进入一键过洞模式：验证全部 4 条联动规范 */
    vtx.key_v = KEY_BIND_FORWARD | KEY_BIND_HOLE_PASS;
    vtx.timestamp_ms = 120U;
    ControlInputFeedVtxPacket(&adapter, &vtx);
    ControlInputUpdate(&adapter, &dt7, 130U, &in);
    RobotCmdStep(&cmd_state, &in, true, SP_VISION_AIM_FIRE, &cmd);
    assert(cmd.robot_mode == ROBOT_MODE_HOLE_PASS);
    assert(cmd.hole_pass_active);
    /* 规范1: Pitch 强制锁水平零位 */
    assert(cmd.pitch_lock_level);
    assert(Near(cmd.pitch_lock_target_rad, 0.0f, 1e-6f));
    /* 规范2: 屏蔽自瞄与击发 */
    assert(!cmd.auto_aim_active);
    assert(!cmd.fire_allowed);
    assert(!cmd.manual_fire_request);
    assert(!cmd.vision_fire_request);
    /* 规范3: 自动退出小陀螺、切跟随、平移限速至 55% (2.0 * 0.55 = 1.1 m/s) */
    assert(cmd.chassis_mode == BOARD_MODE_FOLLOW);
    assert((cmd.chassis_flags & NAV_FLAG_HOLE_PASS) != 0U);
    assert(Near(cmd.chassis_wz_rad_s, 0.0f, 1e-6f));
    assert(Near(cmd.chassis_vx_m_s, 1.1f, 1e-4f));

    /* 3. 松开 V 再单击 V 退出过洞，回到默认跟随模式（小陀螺不会自动恢复） */
    vtx.key_v = KEY_BIND_FORWARD;
    vtx.timestamp_ms = 140U;
    ControlInputFeedVtxPacket(&adapter, &vtx);
    ControlInputUpdate(&adapter, &dt7, 150U, &in);
    RobotCmdStep(&cmd_state, &in, true, SP_VISION_AIM, &cmd);
    assert(cmd.hole_pass_active); /* 仍保持锁存 */

    vtx.key_v = KEY_BIND_FORWARD | KEY_BIND_HOLE_PASS;
    vtx.timestamp_ms = 160U;
    ControlInputFeedVtxPacket(&adapter, &vtx);
    ControlInputUpdate(&adapter, &dt7, 170U, &in);
    RobotCmdStep(&cmd_state, &in, true, SP_VISION_AIM, &cmd);
    assert(!cmd.hole_pass_active);
    assert(cmd.robot_mode == ROBOT_MODE_NORMAL);
    assert(cmd.chassis_mode == BOARD_MODE_FOLLOW);
    assert(Near(cmd.chassis_vx_m_s, 2.0f, 1e-4f));
    assert(cmd.auto_aim_active);

    /* 4. 视觉发送已废弃的 SP_VISION_SEARCH 时必须被门控拒绝 */
    RobotCmdStep(&cmd_state, &in, true, SP_VISION_SEARCH, &cmd);
    assert(!cmd.auto_aim_active);
    assert(!cmd.vision_fire_request);
}

static void TestMessageCenterPubSub(void)
{
    MessageCenterReset();
    Publisher_t *pub = PubRegister(TOPIC_SHOOT_CMD, sizeof(ShootCtrlMsg_t));
    Subscriber_t *sub1 = SubRegister(TOPIC_SHOOT_CMD, sizeof(ShootCtrlMsg_t));
    Subscriber_t *sub2 = SubRegister(TOPIC_SHOOT_CMD, sizeof(ShootCtrlMsg_t));
    assert(pub != NULL && sub1 != NULL && sub2 != NULL);

    /* 结构体大小不匹配必须拒绝注册 */
    assert(SubRegister(TOPIC_SHOOT_CMD, sizeof(ShootCtrlMsg_t) + 1U) == NULL);

    ShootCtrlMsg_t tx = {
        .enabled = true,
        .fric_enabled = true,
        .fire_allowed = false,
        .manual_fire_request = false,
        .vision_fire_request = false,
    };
    assert(PubPushMessage(pub, &tx) == 2U);

    ShootCtrlMsg_t rx1 = {0}, rx2 = {0};
    assert(SubGetMessage(sub1, &rx1) == 1U);
    assert(SubGetMessage(sub2, &rx2) == 1U);
    assert(rx1.enabled && rx1.fric_enabled && !rx1.fire_allowed);
    assert(rx2.enabled && rx2.fric_enabled && !rx2.fire_allowed);
    /* 队列读空后返回 0 */
    assert(SubGetMessage(sub1, &rx1) == 0U);
}

static void TestMotorControllerCascade(void)
{
    float ext_angle = 0.2f;
    float ext_speed = 0.5f;
    float speed_ff  = 1.0f;
    float grav_ff   = 500.0f;

    MotorCtrlConfig_t cfg = {
        .angle_pid = { .kp = 10.0f, .max_out = 20.0f },
        .speed_pid = { .kp = 100.0f, .max_out = 20000.0f },
        .outer_loop = MOTOR_LOOP_ANGLE,
        .close_loop = MOTOR_LOOP_ANGLE | MOTOR_LOOP_SPEED,
        .angle_feedback_source = MOTOR_FEED_EXTERNAL,
        .speed_feedback_source = MOTOR_FEED_EXTERNAL,
        .feedforward_flags = MOTOR_FF_SPEED | MOTOR_FF_CURRENT,
        .other_angle_feedback_ptr = &ext_angle,
        .other_speed_feedback_ptr = &ext_speed,
        .speed_feedforward_ptr = &speed_ff,
        .current_feedforward_ptr = &grav_ff,
        .output_max = 25000.0f,
    };
    MotorCtrl_t ctrl;
    MotorCtrlInit(&ctrl, &cfg);

    MotorCtrlMeasure_t fdb = { .angle = 0.0f, .speed = 0.0f, .current = 0.0f };
    /* angle_err = 0.5 - 0.2 = 0.3 -> spd_ref = 3.0 + 1.0(ff) = 4.0
     * spd_err = 4.0 - 0.5 = 3.5 -> out = 350.0 + 500.0(grav) = 850.0 */
    float out = MotorCtrlCalc(&ctrl, 0.5f, &fdb, 0.002f);
    assert(Near(out, 850.0f, 1e-3f));

    /* 声明式一键切换为单速度环 + 电机内部反馈 */
    MotorCtrlSetLoop(&ctrl, MOTOR_LOOP_SPEED, MOTOR_LOOP_SPEED);
    MotorCtrlSetFeedbackSource(&ctrl, MOTOR_LOOP_SPEED, MOTOR_FEED_INTERNAL);
    fdb.speed = 1.0f;
    /* spd_ref = 2.0 + 1.0(ff) = 3.0 -> spd_err = 2.0 -> out = 200 + 500 = 700.0 */
    out = MotorCtrlCalc(&ctrl, 2.0f, &fdb, 0.002f);
    assert(Near(out, 700.0f, 1e-3f));
}

int main(void)
{
    TestMessageCenterPubSub();
    TestMotorControllerCascade();
    TestDt7AndVtxArbitration();
    TestHolePassFourRulesAndSpin();
    printf("[PASS] test_robot_cmd_hole_pass\n");
    return 0;
}
