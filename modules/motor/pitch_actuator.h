#ifndef PITCH_ACTUATOR_H
#define PITCH_ACTUATOR_H

#include <stdbool.h>
#include <stdint.h>

/*=============================================================================
 * Pitch 执行器统一抽象接口
 * 当前默认实现：DJI GM6020（上板 CAN1 ID 4，0x1FF 电压模式 / 0x1FE 电流模式宏预留）。
 * 后续若更换 Pitch 电机（如 DM-J4310），只需新增实现并切换配置宏，上层控制与过洞逻辑零改动。
 *============================================================================*/

#ifndef PITCH_ACTUATOR_TYPE_GM6020
#define PITCH_ACTUATOR_TYPE_GM6020  1U
#endif

#ifndef PITCH_ACTUATOR_TYPE
#define PITCH_ACTUATOR_TYPE PITCH_ACTUATOR_TYPE_GM6020
#endif

/* GM6020 模式开关：0 = 0x1FF 电压模式（默认），1 = 0x1FE 电流模式（新固件预留） */
#ifndef PITCH_GM6020_CURRENT_MODE
#define PITCH_GM6020_CURRENT_MODE   0U
#endif

typedef struct {
    uint8_t can_bus;
    uint8_t motor_id;           /* 1..4 */
    int8_t direction;           /* +1 或 -1 */
    uint16_t zero_ecd;          /* 水平零位对应的编码器值 [0, 8191] */
    float output_max;           /* 电压/电流输出上限（如 25000.0f） */
    bool use_current_mode;      /* false: 0x1FF 电压模式; true: 0x1FE 电流模式 */
} PitchActuatorConfig_t;

typedef struct {
    float angle_rad;            /* 相对水平零位的机械角 (rad) */
    float vel_rad_s;            /* 机械角速度 (rad/s) */
    bool online;
} PitchActuatorFeedback_t;

void PitchActuatorInit(const PitchActuatorConfig_t *config);
bool PitchActuatorReadFeedback(PitchActuatorFeedback_t *out);
void PitchActuatorSetOutput(float cmd);
void PitchActuatorStop(void);

#endif /* PITCH_ACTUATOR_H */
