#ifndef CONTROL_INPUT_H
#define CONTROL_INPUT_H

#include <stdbool.h>
#include <stdint.h>

/*=============================================================================
 * 集中键鼠按键映射宏表（操作手改键只需修改此处）
 *============================================================================*/
#ifndef KEY_BIND_FORWARD
#define KEY_BIND_FORWARD        (1U << 0)  /* W */
#endif
#ifndef KEY_BIND_BACKWARD
#define KEY_BIND_BACKWARD       (1U << 1)  /* S */
#endif
#ifndef KEY_BIND_LEFT
#define KEY_BIND_LEFT           (1U << 2)  /* A */
#endif
#ifndef KEY_BIND_RIGHT
#define KEY_BIND_RIGHT          (1U << 3)  /* D */
#endif
#ifndef KEY_BIND_BOOST
#define KEY_BIND_BOOST          (1U << 4)  /* Shift: 按住超电爆发加速 */
#endif
#ifndef KEY_BIND_FRIC
#define KEY_BIND_FRIC           (1U << 8)  /* R: 开关摩擦轮 */
#endif
#ifndef KEY_BIND_SPIN
#define KEY_BIND_SPIN           (1U << 9)  /* F: 开关小陀螺 */
#endif
#ifndef KEY_BIND_HOLE_PASS
#define KEY_BIND_HOLE_PASS      (1U << 14) /* V: 一键切换过洞模式 */
#endif
#ifndef KEY_BIND_UI_REFRESH
#define KEY_BIND_UI_REFRESH     (1U << 15) /* B: 二期刷新裁判 UI */
#endif

#define CONTROL_VTX_TIMEOUT_MS  250U

typedef enum {
    CONTROL_SOURCE_NONE = 0U,
    CONTROL_SOURCE_DT7  = 1U,
    CONTROL_SOURCE_VTX  = 2U,
} ControlSource_e;

/* 原始 DT7 快照（解耦 HAL/remote_control.h，便于宿主机单元测试） */
typedef struct {
    int16_t ch[5];      /* 0:RH, 1:RV, 2:LH, 3:LV, 4:Wheel */
    uint8_t s[2];       /* 0:S1(右), 1:S2(左) — 1=UP, 2=DOWN, 3=MID */
    int16_t mouse_x;
    int16_t mouse_y;
    uint8_t press_l;
    uint8_t press_r;
    uint16_t key_v;
    bool online;
} Dt7RawInput_t;

/* 图传链路统一输入包（参考 LIF VTXControlInit，兼容 0x0304 与 VT03 适配） */
typedef struct {
    int16_t mouse_x;
    int16_t mouse_y;
    uint8_t press_l;
    uint8_t press_r;
    uint16_t key_v;
    int16_t stick_lx;   /* VT03 可选摇杆 [-660, 660]，0x0304 填 0 */
    int16_t stick_ly;
    int16_t stick_rx;
    int16_t stick_ry;
    uint32_t timestamp_ms;
    bool valid;
} VtxInputPacket_t;

/* 归一化后的统一操控输入（供 robot_cmd 集中仲裁消费） */
typedef struct {
    ControlSource_e source;
    bool enabled;

    float move_x;               /* [-1, 1] 前向为正 */
    float move_y;               /* [-1, 1] 向左为正 */
    float yaw_stick;            /* [-1, 1] 摇杆左转为正 */
    float pitch_stick;          /* [-1, 1] 摇杆抬头为正 */
    float mouse_x_raw;          /* 原始鼠标 X 增量 */
    float mouse_y_raw;          /* 原始鼠标 Y 增量 */

    bool dt7_spin_hold;         /* DT7 S1 == UP */
    bool dt7_auto_aim_hold;     /* DT7 S2 == MID */
    bool dt7_hole_pass_hold;    /* DT7 S2 == UP */
    bool dt7_fric_on_edge;      /* DT7 拨轮上拨开启摩擦轮 */
    bool dt7_fric_off_edge;     /* DT7 拨轮下拨关闭摩擦轮 */
    bool dt7_fire_hold;         /* DT7 拨轮推满击发 */

    bool mouse_fire_hold;       /* 鼠标左键按住 */
    bool mouse_auto_aim_hold;   /* 鼠标右键按住 */
    bool boost_hold;            /* Shift 按住 */

    bool spin_toggle_edge;      /* F 上升沿 */
    bool hole_pass_toggle_edge; /* V 上升沿 */
    bool fric_toggle_edge;      /* R 上升沿 */
    bool ui_refresh_edge;       /* B 上升沿 */
} ControlInput_t;

typedef struct {
    uint16_t prev_key_v;
    bool prev_wheel_fric_on;
    bool prev_wheel_fric_off;
    VtxInputPacket_t vtx_packet;
} ControlInputAdapter_t;

void ControlInputInit(ControlInputAdapter_t *adapter);
void ControlInputFeedVtxPacket(ControlInputAdapter_t *adapter,
                               const VtxInputPacket_t *packet);
void ControlInputUpdate(ControlInputAdapter_t *adapter,
                        const Dt7RawInput_t *dt7,
                        uint32_t now_ms,
                        ControlInput_t *out);

#endif /* CONTROL_INPUT_H */
