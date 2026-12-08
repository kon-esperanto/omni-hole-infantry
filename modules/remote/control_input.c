#include "control_input.h"

#include <math.h>
#include <string.h>

#define DT7_SW_UP_VAL           1U
#define DT7_SW_DOWN_VAL         2U
#define DT7_SW_MID_VAL          3U
#define DT7_STICK_DEADBAND      30.0f
#define DT7_STICK_MAX           660.0f
#define DT7_WHEEL_FRIC_ON_TH    200
#define DT7_WHEEL_FIRE_TH       450
#define DT7_WHEEL_FRIC_OFF_TH   (-200)

static float NormalizeStick(int16_t raw)
{
    const float v = (float)raw;
    if (fabsf(v) <= DT7_STICK_DEADBAND) return 0.0f;
    float norm = v / DT7_STICK_MAX;
    if (norm > 1.0f) norm = 1.0f;
    if (norm < -1.0f) norm = -1.0f;
    return norm;
}

static float ClampUnit(float v)
{
    if (v > 1.0f) return 1.0f;
    if (v < -1.0f) return -1.0f;
    return v;
}

void ControlInputInit(ControlInputAdapter_t *adapter)
{
    if (adapter == NULL) return;
    memset(adapter, 0, sizeof(*adapter));
}

void ControlInputFeedVtxPacket(ControlInputAdapter_t *adapter,
                               const VtxInputPacket_t *packet)
{
    if (adapter == NULL || packet == NULL) return;
    adapter->vtx_packet = *packet;
}

void ControlInputUpdate(ControlInputAdapter_t *adapter,
                        const Dt7RawInput_t *dt7,
                        uint32_t now_ms,
                        ControlInput_t *out)
{
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    if (adapter == NULL) return;

    const bool dt7_online = (dt7 != NULL && dt7->online);
    const bool vtx_online =
        adapter->vtx_packet.valid &&
        (uint32_t)(now_ms - adapter->vtx_packet.timestamp_ms) < CONTROL_VTX_TIMEOUT_MS;

    uint16_t key_v = 0U;

    if (dt7_online) {
        out->source = CONTROL_SOURCE_DT7;
        /* S1 (s[0]): 下=失能, 中=底盘跟随, 上=小陀螺 */
        const uint8_t s_right = dt7->s[0];
        const uint8_t s_left  = dt7->s[1];
        out->enabled = (s_right == DT7_SW_MID_VAL || s_right == DT7_SW_UP_VAL);

        out->dt7_spin_hold      = (s_right == DT7_SW_UP_VAL);
        out->dt7_auto_aim_hold  = (s_left == DT7_SW_MID_VAL);
        out->dt7_hole_pass_hold = (s_left == DT7_SW_UP_VAL);

        /* 左摇杆平移 (ch[3]=前+, ch[2]=右+ -> 左+取反) */
        out->move_x = NormalizeStick(dt7->ch[3]);
        out->move_y = -NormalizeStick(dt7->ch[2]);
        /* 右摇杆云台 (ch[0]=右+ -> 左转+取反, ch[1]=上+) */
        out->yaw_stick   = -NormalizeStick(dt7->ch[0]);
        out->pitch_stick = NormalizeStick(dt7->ch[1]);

        /* 拨轮控摩擦轮与击发 */
        const bool wheel_on  = (dt7->ch[4] >= DT7_WHEEL_FRIC_ON_TH);
        const bool wheel_off = (dt7->ch[4] <= DT7_WHEEL_FRIC_OFF_TH);
        out->dt7_fric_on_edge  = wheel_on && !adapter->prev_wheel_fric_on;
        out->dt7_fric_off_edge = wheel_off && !adapter->prev_wheel_fric_off;
        out->dt7_fire_hold     = (dt7->ch[4] >= DT7_WHEEL_FIRE_TH);
        adapter->prev_wheel_fric_on  = wheel_on;
        adapter->prev_wheel_fric_off = wheel_off;

        /* 调试时 DT7 链路附带的键鼠通道仍可用 */
        key_v = dt7->key_v;
        out->mouse_x_raw = (float)dt7->mouse_x;
        out->mouse_y_raw = (float)dt7->mouse_y;
        out->mouse_fire_hold     = (dt7->press_l != 0U);
        out->mouse_auto_aim_hold = (dt7->press_r != 0U);
    } else if (vtx_online) {
        out->source  = CONTROL_SOURCE_VTX;
        out->enabled = true;

        key_v = adapter->vtx_packet.key_v;
        out->mouse_x_raw = (float)adapter->vtx_packet.mouse_x;
        out->mouse_y_raw = (float)adapter->vtx_packet.mouse_y;
        out->mouse_fire_hold     = (adapter->vtx_packet.press_l != 0U);
        out->mouse_auto_aim_hold = (adapter->vtx_packet.press_r != 0U);

        /* VT03 摇杆可选叠加 */
        out->move_x      = NormalizeStick(adapter->vtx_packet.stick_ly);
        out->move_y      = -NormalizeStick(adapter->vtx_packet.stick_lx);
        out->yaw_stick   = -NormalizeStick(adapter->vtx_packet.stick_rx);
        out->pitch_stick = NormalizeStick(adapter->vtx_packet.stick_ry);

        adapter->prev_wheel_fric_on  = false;
        adapter->prev_wheel_fric_off = false;
    } else {
        out->source  = CONTROL_SOURCE_NONE;
        out->enabled = false;
        adapter->prev_key_v = 0U;
        adapter->prev_wheel_fric_on  = false;
        adapter->prev_wheel_fric_off = false;
        return;
    }

    /* WASD 键盘平移叠加（与摇杆互斥/叠加后限幅至 [-1, 1]） */
    float kb_x = 0.0f;
    float kb_y = 0.0f;
    if (key_v & KEY_BIND_FORWARD)  kb_x += 1.0f;
    if (key_v & KEY_BIND_BACKWARD) kb_x -= 1.0f;
    if (key_v & KEY_BIND_LEFT)     kb_y += 1.0f;
    if (key_v & KEY_BIND_RIGHT)    kb_y -= 1.0f;
    out->move_x = ClampUnit(out->move_x + kb_x);
    out->move_y = ClampUnit(out->move_y + kb_y);

    out->boost_hold = (key_v & KEY_BIND_BOOST) != 0U;

    /* 按键上升沿检测 */
    const uint16_t rising = (uint16_t)(key_v & (uint16_t)(~adapter->prev_key_v));
    out->spin_toggle_edge      = (rising & KEY_BIND_SPIN) != 0U;
    out->hole_pass_toggle_edge = (rising & KEY_BIND_HOLE_PASS) != 0U;
    out->fric_toggle_edge      = (rising & KEY_BIND_FRIC) != 0U;
    out->ui_refresh_edge       = (rising & KEY_BIND_UI_REFRESH) != 0U;
    adapter->prev_key_v = key_v;
}
