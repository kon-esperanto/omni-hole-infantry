#include "robot_cmd.h"

#include <math.h>
#include <string.h>

static void ClampPlanarVector(float *vx, float *vy, float max_speed)
{
    if (max_speed <= 0.0f) {
        *vx = 0.0f;
        *vy = 0.0f;
        return;
    }
    const float norm = hypotf(*vx, *vy);
    if (norm > max_speed) {
        const float scale = max_speed / norm;
        *vx *= scale;
        *vy *= scale;
    }
}

void RobotCmdInit(RobotCmdState_t *state, const RobotCmdConfig_t *config)
{
    if (state == NULL) return;
    memset(state, 0, sizeof(*state));
    if (config != NULL) {
        state->config = *config;
    } else {
        state->config.max_chassis_speed_m_s  = 2.0f;
        state->config.spin_chassis_speed_m_s = 1.5f;
        state->config.spin_wz_rad_s          = 8.0f;
        state->config.hole_pass_speed_scale  = 0.55f;
        state->config.hole_pass_pitch_rad    = 0.0f;
    }
}

void RobotCmdStep(RobotCmdState_t *state,
                  const ControlInput_t *input,
                  bool vision_valid,
                  uint8_t vision_mode,
                  RobotCmdOutput_t *out)
{
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    if (state == NULL || input == NULL ||
        input->source == CONTROL_SOURCE_NONE || !input->enabled) {
        if (state != NULL) {
            state->spin_latched = false;
            state->hole_pass_latched = false;
            state->fric_latched = false;
            state->prev_enabled = false;
        }
        out->robot_mode   = ROBOT_MODE_DISABLED;
        out->chassis_mode = BOARD_MODE_DISABLED;
        return;
    }

    state->prev_enabled = true;
    out->gimbal_enabled = true;
    out->ui_refresh_request = input->ui_refresh_edge;

    /* 1. 过洞模式仲裁：键鼠 V 单击 Toggle，或 DT7 左拨杆上档测试 */
    if (input->hole_pass_toggle_edge) {
        state->hole_pass_latched = !state->hole_pass_latched;
        if (state->hole_pass_latched) {
            state->spin_latched = false; /* 进入过洞立即清除小陀螺锁存 */
        }
    }
    const bool hole_pass = state->hole_pass_latched || input->dt7_hole_pass_hold;
    if (hole_pass) {
        state->spin_latched = false;
    }

    /* 2. 小陀螺仲裁：非过洞时支持键鼠 F Toggle 或 DT7 右拨杆上档 */
    if (!hole_pass && input->spin_toggle_edge) {
        state->spin_latched = !state->spin_latched;
    }
    const bool spin_active = !hole_pass && (state->spin_latched || input->dt7_spin_hold);

    /* 3. 摩擦轮锁存仲裁 */
    if (input->fric_toggle_edge) {
        state->fric_latched = !state->fric_latched;
    }
    if (input->dt7_fric_on_edge)  state->fric_latched = true;
    if (input->dt7_fric_off_edge) state->fric_latched = false;
    out->fric_enabled = state->fric_latched;

    /* 4. 整车模式与底盘速度/标志计算 */
    if (hole_pass) {
        out->robot_mode       = ROBOT_MODE_HOLE_PASS;
        out->hole_pass_active = true;
        out->pitch_lock_level = true;
        out->pitch_lock_target_rad = state->config.hole_pass_pitch_rad;

        /* 过洞规范：退出小陀螺、底盘跟随大 Yaw 正前方、平移限速至 50~60% */
        out->chassis_mode  = BOARD_MODE_FOLLOW;
        out->chassis_flags = NAV_FLAG_HOLE_PASS;
        const float max_v  = state->config.max_chassis_speed_m_s *
                             state->config.hole_pass_speed_scale;
        out->chassis_vx_m_s = input->move_x * max_v;
        out->chassis_vy_m_s = input->move_y * max_v;
        ClampPlanarVector(&out->chassis_vx_m_s, &out->chassis_vy_m_s, max_v);
        out->chassis_wz_rad_s = 0.0f;

        /* 过洞规范：屏蔽视觉自瞄与拨弹击发 */
        out->auto_aim_active     = false;
        out->fire_allowed        = false;
        out->manual_fire_request = false;
        out->vision_fire_request = false;
        return;
    }

    if (spin_active) {
        out->robot_mode       = ROBOT_MODE_SPIN;
        out->chassis_mode     = BOARD_MODE_SPIN;
        out->chassis_wz_rad_s = state->config.spin_wz_rad_s;
        const float max_v     = state->config.spin_chassis_speed_m_s;
        out->chassis_vx_m_s   = input->move_x * max_v;
        out->chassis_vy_m_s   = input->move_y * max_v;
        ClampPlanarVector(&out->chassis_vx_m_s, &out->chassis_vy_m_s, max_v);
    } else {
        out->robot_mode       = ROBOT_MODE_NORMAL;
        out->chassis_mode     = BOARD_MODE_FOLLOW; /* 步兵默认底盘跟随大 Yaw 正前方 */
        out->chassis_wz_rad_s = 0.0f;
        const float max_v     = state->config.max_chassis_speed_m_s;
        out->chassis_vx_m_s   = input->move_x * max_v;
        out->chassis_vy_m_s   = input->move_y * max_v;
        ClampPlanarVector(&out->chassis_vx_m_s, &out->chassis_vy_m_s, max_v);
    }

    if (input->boost_hold) {
        out->chassis_flags |= NAV_FLAG_BOOST;
    }

    /* 5. 视觉自瞄门控（按住右键或 DT7 自瞄挡位 + 视觉有效 + 仅响应 AIM/AIM_FIRE） */
    const bool aim_gate = input->mouse_auto_aim_hold || input->dt7_auto_aim_hold;
    const bool mode_is_aim =
        (vision_mode == SP_VISION_AIM || vision_mode == SP_VISION_AIM_FIRE);
    out->auto_aim_active = aim_gate && vision_valid && mode_is_aim;

    /* 6. 发射授权 */
    out->fire_allowed        = true;
    out->manual_fire_request = input->mouse_fire_hold || input->dt7_fire_hold;
    out->vision_fire_request =
        out->auto_aim_active && (vision_mode == SP_VISION_AIM_FIRE);
}
