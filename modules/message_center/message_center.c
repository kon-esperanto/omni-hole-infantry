#include "message_center.h"

#include <string.h>

#if defined(STM32F407xx)
#include "cmsis_compiler.h"
static inline uint32_t MsgCenterEnterCritical(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}
static inline void MsgCenterExitCritical(uint32_t mask)
{
    __set_PRIMASK(mask);
}
#else
static inline uint32_t MsgCenterEnterCritical(void) { return 0U; }
static inline void MsgCenterExitCritical(uint32_t mask) { (void)mask; }
#endif

static Publisher_t s_topics[MSG_CENTER_MAX_TOPICS];
static Subscriber_t s_subs[MSG_CENTER_MAX_SUBSCRIBERS];

static bool NameValid(const char *name)
{
    if (name == NULL || name[0] == '\0') return false;
    return strlen(name) <= MSG_CENTER_MAX_TOPIC_NAME_LEN;
}

static Publisher_t *FindOrCreateTopicLocked(const char *name, uint16_t data_len)
{
    if (!NameValid(name) || data_len == 0U || data_len > MSG_CENTER_MAX_PAYLOAD_BYTES) {
        return NULL;
    }

    Publisher_t *free_slot = NULL;
    for (size_t i = 0U; i < MSG_CENTER_MAX_TOPICS; ++i) {
        if (s_topics[i].in_use) {
            if (strcmp(s_topics[i].topic_name, name) == 0) {
                if (s_topics[i].data_len != data_len) {
                    return NULL; /* 同名话题结构体大小不匹配 */
                }
                return &s_topics[i];
            }
        } else if (free_slot == NULL) {
            free_slot = &s_topics[i];
        }
    }

    if (free_slot == NULL) return NULL;
    memset(free_slot, 0, sizeof(*free_slot));
    strncpy(free_slot->topic_name, name, MSG_CENTER_MAX_TOPIC_NAME_LEN);
    free_slot->topic_name[MSG_CENTER_MAX_TOPIC_NAME_LEN] = '\0';
    free_slot->data_len = data_len;
    free_slot->in_use = true;
    return free_slot;
}

void MessageCenterReset(void)
{
    const uint32_t mask = MsgCenterEnterCritical();
    memset(s_topics, 0, sizeof(s_topics));
    memset(s_subs, 0, sizeof(s_subs));
    MsgCenterExitCritical(mask);
}

Publisher_t *PubRegister(const char *name, uint16_t data_len)
{
    const uint32_t mask = MsgCenterEnterCritical();
    Publisher_t *topic = FindOrCreateTopicLocked(name, data_len);
    if (topic != NULL) {
        topic->pub_registered = true;
    }
    MsgCenterExitCritical(mask);
    return topic;
}

Subscriber_t *SubRegister(const char *name, uint16_t data_len)
{
    const uint32_t mask = MsgCenterEnterCritical();
    Publisher_t *topic = FindOrCreateTopicLocked(name, data_len);
    if (topic == NULL) {
        MsgCenterExitCritical(mask);
        return NULL;
    }

    Subscriber_t *sub = NULL;
    for (size_t i = 0U; i < MSG_CENTER_MAX_SUBSCRIBERS; ++i) {
        if (!s_subs[i].in_use) {
            sub = &s_subs[i];
            break;
        }
    }
    if (sub == NULL) {
        MsgCenterExitCritical(mask);
        return NULL;
    }

    memset(sub, 0, sizeof(*sub));
    sub->data_len = data_len;
    sub->in_use = true;

    if (topic->first_sub == NULL) {
        topic->first_sub = sub;
    } else {
        Subscriber_t *tail = topic->first_sub;
        while (tail->next_sub != NULL) {
            tail = tail->next_sub;
        }
        tail->next_sub = sub;
    }

    MsgCenterExitCritical(mask);
    return sub;
}

uint8_t PubPushMessage(Publisher_t *pub, const void *data_ptr)
{
    if (pub == NULL || data_ptr == NULL || !pub->in_use) return 0U;

    const uint32_t mask = MsgCenterEnterCritical();
    uint8_t pushed = 0U;
    for (Subscriber_t *iter = pub->first_sub; iter != NULL; iter = iter->next_sub) {
        if (iter->count >= MSG_CENTER_QUEUE_SIZE) {
            iter->front_idx = (uint8_t)((iter->front_idx + 1U) % MSG_CENTER_QUEUE_SIZE);
            iter->count--;
        }
        memcpy(iter->buffer[iter->back_idx], data_ptr, pub->data_len);
        iter->back_idx = (uint8_t)((iter->back_idx + 1U) % MSG_CENTER_QUEUE_SIZE);
        iter->count++;
        pushed++;
    }
    MsgCenterExitCritical(mask);
    return pushed;
}

uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr)
{
    if (sub == NULL || data_ptr == NULL || !sub->in_use) return 0U;

    const uint32_t mask = MsgCenterEnterCritical();
    if (sub->count == 0U) {
        MsgCenterExitCritical(mask);
        return 0U;
    }
    memcpy(data_ptr, sub->buffer[sub->front_idx], sub->data_len);
    sub->front_idx = (uint8_t)((sub->front_idx + 1U) % MSG_CENTER_QUEUE_SIZE);
    sub->count--;
    MsgCenterExitCritical(mask);
    return 1U;
}
