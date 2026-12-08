#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

#include "control_input.h"
#include "dual_yaw_can.h"
#include "sp_vision_protocol.h"

#include <stdbool.h>
#include <stdint.h>

/*=============================================================================
 * 集中命令仲裁层（借鉴 LIF application/cmd/robot_cmd 思想）
 * 统一管理：DT7/图传仲裁、底盘跟随/小陀螺、一键过洞模式、视觉自瞄门控、发射授权。
 *============================================================================*/

typedef enum {
    ROBOT_MODE_DISABLED  = 0U,
    ROBOT_MODE_NORMAL    = 1U, /* 默认底盘跟随大 Yaw 正前方 */
    ROBOT_MODE_SPIN      = 2U, /* 常规步兵高速小陀螺 */
    ROBOT_MODE_HOLE_PASS = 3U, /* 一键过洞模式 */
} RobotMode_e;

typedef struct {
    float max_chassis_speed_m_s;    /* 常规平移最大速度 (m/s) */
    float spin_chassis_speed_m_s;   /* 小陀螺平移最大速度 (m/s) */
    float spin_wz_rad_s;            /* 常规步兵小陀螺角速度 (rad/s) */
    float hole_pass_speed_scale;    /* 过洞平移限速比例 (如 0.55) */
    float hole_pass_pitch_rad;      /* 过洞锁定水平 Pitch 角 (rad) */
} RobotCmdConfig_t;

typedef struct {
    RobotCmdConfig_t config;
    bool spin_latched;
    bool hole_pass_latched;
    bool fric_latched;
    bool prev_enabled;
} RobotCmdState_t;

typedef struct {
    RobotMode_e robot_mode;
    uint8_t chassis_mode;           /* BOARD_MODE_* */
    uint8_t chassis_flags;          /* NAV_FLAG_BOOST | NAV_FLAG_HOLE_PASS */
    float chassis_vx_m_s;           /* 云台/大 Yaw 坐标系下目标前向速度 */
    float chassis_vy_m_s;           /* 云台/大 Yaw 坐标系下目标左向速度 */
    float chassis_wz_rad_s;         /* 小陀螺角速度目标（非小陀螺为 0） */

    bool gimbal_enabled;
    bool hole_pass_active;
    bool pitch_lock_level;          /* 过洞时强制 Pitch 锁定水平角 */
    float pitch_lock_target_rad;

    bool auto_aim_active;           /* 仅非过洞 + 按住右键/自瞄挡位 + 视觉有效 */
    bool fric_enabled;
    bool fire_allowed;              /* 过洞/失能时严格为 false */
    bool manual_fire_request;
    bool vision_fire_request;
    bool ui_refresh_request;        /* 二期裁判 UI 刷新钩子 */
} RobotCmdOutput_t;

void RobotCmdInit(RobotCmdState_t *state, const RobotCmdConfig_t *config);
void RobotCmdStep(RobotCmdState_t *state,
                  const ControlInput_t *input,
                  bool vision_valid,
                  uint8_t vision_mode,
                  RobotCmdOutput_t *out);

#endif /* ROBOT_CMD_H */
