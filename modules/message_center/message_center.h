#ifndef MESSAGE_CENTER_H
#define MESSAGE_CENTER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*=============================================================================
 * 岳麓经典内存 Pub/Sub 消息中心（零 malloc、FreeRTOS/ISR 临界区安全、可宿主机单测）
 * 严格遵循三层依赖：application -> modules -> bsp
 *   - 应用层各模块（robot_cmd / gimbal / shoot / chassis / communication）
 *     仅通过话题名收发结构体快照，互不直接包含对方头文件或访问全局状态。
 *============================================================================*/

#define MSG_CENTER_MAX_TOPIC_NAME_LEN   32U
#define MSG_CENTER_MAX_TOPICS           16U
#define MSG_CENTER_MAX_SUBSCRIBERS      24U
#define MSG_CENTER_MAX_PAYLOAD_BYTES    96U
#define MSG_CENTER_QUEUE_SIZE           1U

typedef struct MessageSubscriber {
    uint8_t buffer[MSG_CENTER_QUEUE_SIZE][MSG_CENTER_MAX_PAYLOAD_BYTES];
    uint16_t data_len;
    uint8_t front_idx;
    uint8_t back_idx;
    uint8_t count;
    bool in_use;
    struct MessageSubscriber *next_sub;
} Subscriber_t;

typedef struct MessagePublisher {
    char topic_name[MSG_CENTER_MAX_TOPIC_NAME_LEN + 1U];
    uint16_t data_len;
    bool in_use;
    bool pub_registered;
    Subscriber_t *first_sub;
} Publisher_t;

/* 兼容岳麓 basic_framework API */
Publisher_t *PubRegister(const char *name, uint16_t data_len);
Subscriber_t *SubRegister(const char *name, uint16_t data_len);
uint8_t PubPushMessage(Publisher_t *pub, const void *data_ptr);
uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr);

/* 宿主机单元测试复位用 */
void MessageCenterReset(void);

#endif /* MESSAGE_CENTER_H */
