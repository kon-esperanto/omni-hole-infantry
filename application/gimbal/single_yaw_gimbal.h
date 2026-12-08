#ifndef SINGLE_YAW_GIMBAL_H
#define SINGLE_YAW_GIMBAL_H

/* 单大 Yaw 过洞步兵云台模块（岳麓 Pub/Sub 解耦版）：
 * - 上板：纯云台执行器，通过 message_center 订阅 TOPIC_GIMBAL_CMD 并发布 TOPIC_GIMBAL_FEED
 * - 下板：大 Yaw DM-J4310 2ms 速度执行器 + 相对角反馈发布器
 * 无需对外暴露内部状态结构体，避免应用层循环耦合。 */

#endif /* SINGLE_YAW_GIMBAL_H */
