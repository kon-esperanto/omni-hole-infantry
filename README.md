# 全向轮过洞步兵电控工程（`omni-hole-infantry`）

基于 STM32F407（上下双 C 板 + FreeRTOS）的全向轮过洞步兵电控固件。架构融合了**岳麓经典三层解耦（`bsp` → `modules` → `application` + 内存 Pub/Sub + 强中心化 `robot_cmd`）**与**集中 `.h` 参数配置 + 声明式串级 PID 引擎**。

---

## 一、硬件与板间拓扑

- **主控拓扑**：上下双 C 板（通过 `ROBOT_BOARD_ROLE` 编译区分，CAN2 固定 8 字节单帧定点协议通信，详见 `modules/can_comm/board_link.h`）
  - **下板（底盘板，`BOARD_ROLE_CHASSIS=0`，板 ID=2）**
    - `CAN1`：4×`M3508` 全向轮（ID 1~4，`0x200`）+ Yaw `DM-J4310`（ESC_ID=5，原生速度模式 `0x205` / 反馈 `0x000`）
    - `CAN2`：板间高速链路（Yaw 反馈 2ms、状态 10ms、裁判热量/弹速 20ms）+ 超级电容（`0x061`/`0x051`，默认宏关闭）
    - `USART6`：裁判系统接收（二期可直接在 `modules/referee/` 扩展自定义 UI）
  - **上板（云台板，`BOARD_ROLE_GIMBAL=1`，板 ID=3）**
    - `CAN1`：摩擦轮 2×`M3508`（ID 1~2）+ 拨弹盘 1×`M2006`（ID 3，`0x200`）+ Pitch `GM6020`（ID 4，`0x1FF` 电压模式，宏预留 `0x1FE` 电流模式，抽象接口在 `modules/motor/pitch_actuator.[ch]`）
    - `CAN2`：板间高速链路（Yaw 目标角速度 2ms、底盘运动与过洞/超电标志 10ms、上板状态 20ms）
    - `USB CDC`：视觉上位机 `sp_vision_protocol`（保持 37B RX / 43B TX 帧格式不变，仅响应 `AIM`/`AIM_FIRE`）
    - 遥控/图传：DT7 调试优先，图传链路（`0x0304` / VT03）预留统一输入适配器 `modules/remote/control_input.[ch]`

---

## 二、目录结构（岳麓经典三层）

```text
omni-hole-infantry/
├── bsp/boards/                 # 板级外设驱动（CAN / USART / DBUS / DWT / FIFO / Log）
├── modules/                    # 中间件与外设驱动层（与业务逻辑隔离）
│   ├── algorithm/              # 纯算法层：统一 controller.[ch]、卡尔曼、CRC、AHRS、user_lib、signal_generator
│   ├── can_comm/               # 双板 2ms 高频 CAN2 链路（board_link.[ch]）
│   ├── imu/                    # BMI088 / IST8310 / IMU 解算任务
│   ├── master_machine/         # USB CDC 视觉协议（sp_vision_protocol / pc_usb_link）
│   ├── message_center/         # 零 malloc 线程安全内存 Pub/Sub 消息中心
│   ├── motor/                  # DJI / 达妙电机驱动、CAN_receive、pitch_actuator 抽象层
│   ├── referee/                # 裁判系统串口与协议解析
│   ├── remote/                 # DT7/SBUS 与统一操控输入抽象（control_input）
│   ├── super_cap/              # 超电 CAN 驱动与 RLS 底盘功率限制（默认宏=0）
│   ├── alarm/  led/  oled/     # 蜂鸣器、LED、OLED 外设任务
├── application/                # 纯应用层（通过 robot_topics.h 经 message_center 解耦）
│   ├── robot_cmd/              # 强中心化命令仲裁（robot_cmd.[ch] + robot_cmd_app.[ch]）
│   ├── gimbal/                 # 纯云台执行器（gimbal_infantry.[ch]、WorldYaw、WorldPitch）
│   ├── chassis/                # 纯全向轮底盘（四轮内环 + 车体速度外环 + 旋转角速度/航向保持环）
│   ├── shoot/                  # 纯发射执行器（双摩擦轮 + 拨弹盘防堵转 + 热量保护）
│   ├── communication/          # 板间通信调度任务（communication_task.c）
│   ├── robot_topics.h          # 应用层 Pub/Sub 话题契约
│   ├── robot_param_omni_gimbal.h    # 上板集中参数与声明式 PID/环路配置
│   └── robot_param_omni_infantry.h  # 下板集中参数与底盘闭环配置
└── tests/                      # PC 端宿主机单元测试（含过洞模式、Pub/Sub、声明式串级 PID 单测）
```

---

## 三、核心功能与键位说明

### 1. 一键过洞模式（纯软件联动）
进入过洞模式后，`robot_cmd` 集中强制执行以下 4 条联动规范：
1. **Pitch 锁水平**：强制目标为 `HOLE_PASS_PITCH_LEVEL_RAD`（默认 `0.0 rad`），屏蔽手动 Pitch 输入；
2. **禁自瞄与击发**：屏蔽视觉自瞄接管与拨弹击发；
3. **底盘对齐与限速**：立即退出小陀螺，强制切至底盘跟随云台正前方，并将平移速度限幅至 `55%`（`HOLE_PASS_SPEED_SCALE`）；
4. **切换方式**：键鼠单击 `V` 切换（Toggle），DT7 左拨杆 `S2` 上档可直接测试。

### 2. 操控映射（集中定义于 `modules/remote/control_input.h`）
- **键鼠（实战）**：`W/A/S/D` 平移、`鼠标` 控云台、`左键` 点射/长按连发、`右键按住` 视觉自瞄、`F` 开关高速小陀螺、`V` 切换过洞模式、`Shift` 按住超电爆发、`R` 开关摩擦轮、`B` 预留刷新裁判 UI。
- **DT7 遥控器（调试）**：
  - 右拨杆 `S1`：下=失能、中=底盘跟随、上=小陀螺；
  - 左拨杆 `S2`：下=手动、中=允许视觉自瞄、上=过洞模式测试；
  - 拨轮：上拨开摩擦轮、推满击发、下拨关摩擦轮。

---

## 四、PID 调参与声明式环路配置

所有 PID 参数与环路开关均集中在两个 `.h` 文件，调参无需改动 `.c` 逻辑代码：
- **上板**：修改 `application/robot_param_omni_gimbal.h`
  - Yaw 外环：`GIMBAL_YAW_WORLD_KP`（`DM-J4310` 速度内环在达妙上位机整定）
  - Pitch `GM6020` 声明式配置：`PITCH_CTRL_OUTER_LOOP` / `PITCH_CTRL_CLOSE_LOOP` / `PITCH_CTRL_ANGLE_FEEDBACK` / `PITCH_CTRL_SPEED_FEEDBACK` / `PITCH_CTRL_FEEDFORWARD` 及对应 PID / 重力前馈参数
  - 发射机构：`FRIC_CTRL_*`、`FRIC_SPEED_PID_*`、`TRIGGER_*_PID_*`
- **下板**：修改 `application/robot_param_omni_infantry.h`
  - 四轮速度内环：`KP/KI/KD_OMNI_VEL_ID1~4`
  - 车体速度外环 / 旋转角速度环 / 航向保持环：`CHASSIS_BODY_VEL_ENABLE`、`CHASSIS_YAW_RATE_ENABLE`、`CHASSIS_HEADING_ENABLE` 均有独立 `0/1` 开关
  - 超电与功率限制：`SUP_CAP_ENABLE`、`CHASSIS_POWER_LIMIT_ENABLE`、`REFEREE_POWER_LIMIT_ENABLE` 默认为 `0`，实车联调通过后改 `1` 开启

---

## 五、编译与测试

```powershell
# 下板（底盘板）固件
cmake --preset Debug
cmake --build --preset Debug

# 上板（云台板，关闭视觉）
cmake --preset Gimbal-Debug
cmake --build --preset Gimbal-Debug

# 上板（云台板，开启视觉 USB CDC）
cmake --preset Gimbal-Vision-Debug
cmake --build --preset Gimbal-Vision-Debug

# 宿主机单元测试（需本机 PATH 含 gcc）
powershell -ExecutionPolicy Bypass -File tests/control/run_hole_infantry.ps1
```
