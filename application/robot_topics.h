#ifndef ROBOT_TOPICS_H
#define ROBOT_TOPICS_H

#include <stdbool.h>
#include <stdint.h>

/*=============================================================================
 * 应用层 Pub/Sub 话题契约（岳麓 robot_def.h 风格）
 * 所有 application/ 子模块仅通过以下话题名与结构体通信，互不直接引用内部实现。
 *============================================================================*/

#define TOPIC_GIMBAL_CMD    "gimbal_cmd"
#define TOPIC_GIMBAL_FEED   "gimbal_feed"
#define TOPIC_SHOOT_CMD     "shoot_cmd"
#define TOPIC_SHOOT_FEED    "shoot_feed"

/* robot_cmd -> gimbal */
typedef struct {
    bool enabled;
    bool hole_pass_active;
    bool pitch_lock_level;
    float pitch_lock_target_rad;
    bool auto_aim_active;
    bool vision_fire_request;

    /* 归一化手动输入（由 robot_cmd 仲裁 DT7/图传后下发） */
    float yaw_stick;
    float pitch_stick;
    float mouse_x_raw;
    float mouse_y_raw;

    /* 视觉目标快照（仅 auto_aim_active 时有效） */
    float vision_yaw;
    float vision_yaw_vel;
    float vision_yaw_acc;
    float vision_pitch;
    float vision_pitch_vel;
    float vision_pitch_acc;
    uint32_t vision_received_ms;
    uint32_t vision_frame_count;
} GimbalCtrlMsg_t;

/* gimbal -> robot_cmd & communication */
typedef struct {
    float yaw_world_rad;
    float pitch_world_rad;
    bool imu_valid;
    bool pitch_online;
    bool auto_aim_active;
    bool hole_pass_active;
    bool vision_fire_allowed;
} GimbalFeedMsg_t;

/* robot_cmd -> shoot */
typedef struct {
    bool enabled;
    bool fric_enabled;
    bool fire_allowed;          /* 过洞/失能严格为 false */
    bool manual_fire_request;
    bool vision_fire_request;   /* 已叠加 gimbal_feed.vision_fire_allowed 门控 */
} ShootCtrlMsg_t;

/* shoot -> communication */
typedef struct {
    float bullet_freq_hz;
    bool shoot_enabled;
    bool fric_ready;
} ShootFeedMsg_t;

#endif /* ROBOT_TOPICS_H */
