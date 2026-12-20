#include "message_center.h"
#include "stdlib.h"
#include "string.h"
#include "bsp_log.h"

// 哨兵节点不代表实际话题，首个话题和后续话题可以按相同方式插入。
static Publisher_t message_center = {
    .topic_name      = "Message_Manager",
    .first_subs      = NULL,
    .next_topic_node = NULL
};

static void CheckName(char *name)
{
    if (strnlen(name, MAX_TOPIC_NAME_LEN + 1) >= MAX_TOPIC_NAME_LEN)
    {
        LOGERROR("EVENT NAME TOO LONG:%s", name);
        while (1)
            ;
    }
}

static void CheckLen(uint8_t len1, uint8_t len2)
{
    if (len1 != len2)
    {
        LOGERROR("EVENT LEN NOT SAME:%d,%d", len1, len2);
        while (1)
            ;
    }
}

Publisher_t *PubRegister(char *name, uint8_t data_len)
{
    CheckName(name);

    // 同名话题复用已有节点，消息长度必须一致。
    Publisher_t *node = &message_center;
    while (node->next_topic_node)
    {
        node = node->next_topic_node;
        if (strcmp(node->topic_name, name) == 0)
        {
            CheckLen(data_len, node->data_len);
            node->pub_registered_flag = 1;
            return node;
        }
    }

    // 没有同名话题，在链表末尾追加节点。
    node->next_topic_node = (Publisher_t *)malloc(sizeof(Publisher_t));
    memset(node->next_topic_node, 0, sizeof(Publisher_t));

    node->next_topic_node->data_len = data_len;
    strcpy(node->next_topic_node->topic_name, name);
    node->pub_registered_flag = 1;

    return node->next_topic_node;
}

Subscriber_t *SubRegister(char *name, uint8_t data_len)
{
    Publisher_t *pub = PubRegister(name, data_len);

    // 每个订阅者都有独立的消息副本，读取进度互不影响。
    Subscriber_t *ret = (Subscriber_t *)malloc(sizeof(Subscriber_t));
    memset(ret, 0, sizeof(Subscriber_t));

    ret->data_len = data_len;
    for (size_t i = 0; i < QUEUE_SIZE; ++i)
    {
        ret->queue[i] = malloc(data_len);
    }

    // 首位订阅者直接挂到话题节点上。
    if (pub->first_subs == NULL)
    {
        pub->first_subs = ret;
        return ret;
    }

    // 后续订阅者按注册顺序追加到链表末尾。
    Subscriber_t *sub = pub->first_subs;
    while (sub->next_subs_queue)
    {
        sub = sub->next_subs_queue;
    }
    sub->next_subs_queue = ret;

    return ret;
}

uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr)
{
    // 队列为空时保留调用方缓冲区的原内容。
    if (sub->temp_size == 0)
    {
        return 0;
    }

    memcpy(data_ptr, sub->queue[sub->front_idx], sub->data_len);
    sub->front_idx = (sub->front_idx++) % QUEUE_SIZE;
    sub->temp_size--;

    return 1;
}

uint8_t PubPushMessage(Publisher_t *pub, void *data_ptr)
{
    static Subscriber_t *iter;

    iter = pub->first_subs;
    while (iter)
    {
        // 队列已满时先移除最旧的消息，给新消息腾出一个槽位。
        if (iter->temp_size == QUEUE_SIZE)
        {
            iter->front_idx = (iter->front_idx + 1) % QUEUE_SIZE;
            iter->temp_size--;
        }

        memcpy(iter->queue[iter->back_idx], data_ptr, pub->data_len);
        iter->back_idx = (iter->back_idx + 1) % QUEUE_SIZE;
        iter->temp_size++;

        iter = iter->next_subs_queue;
    }

    return 1;
}
