# Sentry Dual-Yaw Control

Domain language for the dual-yaw sentry robot featuring a small-yaw turret mounted on a big-yaw platform over an omni-wheel chassis.

## Language

**Big-Yaw Relative Angle (大 Yaw 相对角)**:
The mechanical angle of the big-yaw axis relative to the chassis forward direction (left positive, right negative, in radians).
_Avoid_: 大 Yaw 航向角, 大 Yaw 世界角

**Small-Yaw Joint Angle (小 Yaw 关节角)**:
The mechanical angle of the small-yaw turret relative to the big-yaw platform forward direction, bounded by its physical travel limits.
_Avoid_: 小 Yaw 相对角

**Homing (上电回零)**:
The power-on initialization procedure that brings an axis to its mechanical zero position before enabling normal control.
_Avoid_: 回中

**Search Alignment (搜寻对正)**:
The active movement of the small-yaw turret toward zero joint angle during auxiliary omni-search so the main camera faces forward along the big-yaw axis.
_Avoid_: 回中, 归零

**Platform Rate (平台角速度)**:
The world-frame angular velocity of the big-yaw platform, equal to the sum of chassis yaw rate and big-yaw joint angular velocity.
_Avoid_: 大 Yaw 电机转速
