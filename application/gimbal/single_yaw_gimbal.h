#ifndef SINGLE_YAW_GIMBAL_H
#define SINGLE_YAW_GIMBAL_H

#include "dual_yaw_can.h"
#include "robot_cmd.h"

#include <stdbool.h>

/* 单大 Yaw 过洞步兵云台对外接口：
 * - 上板：集中仲裁结果快照（供 shoot_fric_trigger 与 communication_task 消费）
 * - 下板：大 Yaw DM-J4310 相对角接口（供 chassis_omni 做跟随与平移投影） */
bool GimbalReadUpperState(BoardUpperState_t *out);
bool GimbalReadRobotCmd(RobotCmdOutput_t *out);
bool GimbalVisionFireAllowed(void);
void GimbalFeedVtxPacket(const VtxInputPacket_t *packet);

#endif /* SINGLE_YAW_GIMBAL_H */
