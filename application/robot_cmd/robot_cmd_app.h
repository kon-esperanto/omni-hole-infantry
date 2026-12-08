#ifndef ROBOT_CMD_APP_H
#define ROBOT_CMD_APP_H

#include "control_input.h"

/* 强中心化 robot_cmd 应用层入口（岳麓 RobotCMDInit / RobotCMDTask 风格） */
void RobotCmdAppInit(void);
void RobotCmdAppStep(void);
void RobotCmdAppFeedVtxPacket(const VtxInputPacket_t *packet);

#endif /* ROBOT_CMD_APP_H */
