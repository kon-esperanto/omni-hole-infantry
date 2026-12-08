#include "pitch_actuator.h"

#include "CAN_cmd_dji.h"
#include "CAN_receive.h"
#include "motor.h"

#include <math.h>
#include <string.h>

#define GM6020_ECD_FULL         8192.0f
#define GM6020_ECD_HALF         4096.0f
#define GM6020_TWO_PI           6.28318530718f
#define GM6020_RPM_TO_RAD_S     0.10471975512f /* 2*pi/60 */

static PitchActuatorConfig_t s_cfg;
static Motor_s s_pitch_motor;
static bool s_initialized;

static float WrapPi(float angle)
{
    while (angle > 3.14159265f) angle -= GM6020_TWO_PI;
    while (angle < -3.14159265f) angle += GM6020_TWO_PI;
    return angle;
}

static int16_t ClampToInt16(float value, float limit)
{
    if (!isfinite(value)) return 0;
    if (limit > 30000.0f) limit = 30000.0f;
    if (value > limit) value = limit;
    if (value < -limit) value = -limit;
    return (int16_t)value;
}

static void SendGm6020SingleSlot(uint8_t can_bus, uint8_t motor_id,
                                 bool current_mode, int16_t cmd)
{
    const uint16_t std_id = current_mode ? 0x1FEU : 0x1FFU;
    int16_t slots[4] = {0, 0, 0, 0};
    if (motor_id >= 1U && motor_id <= 4U) {
        slots[motor_id - 1U] = cmd;
    }
    CanCmdDjiMotor(can_bus, std_id, slots[0], slots[1], slots[2], slots[3]);
}

void PitchActuatorInit(const PitchActuatorConfig_t *config)
{
    if (config == NULL) return;
    s_cfg = *config;
    if (s_cfg.direction != -1) s_cfg.direction = 1;
    if (s_cfg.output_max <= 0.0f) s_cfg.output_max = 25000.0f;

    MotorInit(&s_pitch_motor, s_cfg.motor_id, s_cfg.can_bus,
              DJI_M6020, s_cfg.direction, 1.0f,
              s_cfg.use_current_mode ? DJI_CURRENT_MODE : DJI_VOLTAGE_MODE);
    s_initialized = true;
}

bool PitchActuatorReadFeedback(PitchActuatorFeedback_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    if (!s_initialized) return false;

    GetMotorMeasure(&s_pitch_motor);
    if (s_pitch_motor.offline) {
        out->online = false;
        return false;
    }

    const DjiMotorMeasure_t *raw = GetDjiMotorMeasurePoint(s_cfg.can_bus, s_cfg.motor_id);
    float diff_ecd = (float)((int32_t)raw->ecd - (int32_t)s_cfg.zero_ecd);
    if (diff_ecd > GM6020_ECD_HALF)  diff_ecd -= GM6020_ECD_FULL;
    if (diff_ecd < -GM6020_ECD_HALF) diff_ecd += GM6020_ECD_FULL;

    out->angle_rad = WrapPi(diff_ecd * (GM6020_TWO_PI / GM6020_ECD_FULL) * (float)s_cfg.direction);
    out->vel_rad_s = (float)raw->speed_rpm * GM6020_RPM_TO_RAD_S * (float)s_cfg.direction;
    out->online = true;
    return true;
}

void PitchActuatorSetOutput(float cmd)
{
    if (!s_initialized) return;
    const float signed_cmd = cmd * (float)s_cfg.direction;
    const int16_t raw_cmd = ClampToInt16(signed_cmd, s_cfg.output_max);
    SendGm6020SingleSlot(s_cfg.can_bus, s_cfg.motor_id, s_cfg.use_current_mode, raw_cmd);
}

void PitchActuatorStop(void)
{
    if (!s_initialized) return;
    SendGm6020SingleSlot(s_cfg.can_bus, s_cfg.motor_id, s_cfg.use_current_mode, 0);
}
