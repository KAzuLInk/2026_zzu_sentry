/**
 * @file message_center.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 进程内消息中心。每个订阅者通过独立队列接收同一话题的消息。
 * @version 0.1
 * @date 2022-11-30
 *
 * @copyright Copyright (c) 2022
 */

#ifndef PUBSUB_H
#define PUBSUB_H

#include "stdint.h"

#define MAX_TOPIC_NAME_LEN 32  // 话题名长度必须小于此值，单位为字节
#define MAX_TOPIC_COUNT    12  // 话题数量常量
#define QUEUE_SIZE         1   // 每个订阅者可保留的消息条数

// 每个订阅者独立维护队列和读写位置。
typedef struct mqt
{
    void   *queue[QUEUE_SIZE];  // 各槽位的消息存储地址
    uint8_t data_len;           // 单条消息的字节数
    uint8_t front_idx;          // 下一条待读消息的位置
    uint8_t back_idx;           // 下一条消息的写入位置
    uint8_t temp_size;          // 未读消息条数

    struct mqt *next_subs_queue;  // 同一话题的下一位订阅者
} Subscriber_t;

// 每个话题对应一个发布者节点，节点持有该话题的订阅者链表。
typedef struct ent
{
    char    topic_name[MAX_TOPIC_NAME_LEN + 1];  // 预留字符串结束符的位置
    uint8_t data_len;                            // 单条消息的字节数

    Subscriber_t *first_subs;           // 订阅者链表的首节点
    struct ent   *next_topic_node;      // 话题链表的下一节点
    uint8_t       pub_registered_flag;  // 发布者注册标记
} Publisher_t;

/**
 * @brief 为指定话题创建一个独立的订阅队列。
 * @param name 话题名称。
 * @param data_len 单条消息的字节数，同一话题须保持一致。
 * @return 新建的订阅者。
 */
Subscriber_t *SubRegister(char *name, uint8_t data_len);

/**
 * @brief 注册话题，已存在的同名话题复用原节点。
 * @param name 话题名称。
 * @param data_len 单条消息的字节数，同一话题须保持一致。
 * @return 话题对应的发布者。
 */
Publisher_t *PubRegister(char *name, uint8_t data_len);

/**
 * @brief 取出一条未读消息。
 * @param sub 订阅者。
 * @param data_ptr 接收缓冲区，至少能容纳一条消息。
 * @return 取到消息时返回 1，队列为空时返回 0。
 */
uint8_t SubGetMessage(Subscriber_t *sub, void *data_ptr);

/**
 * @brief 将消息分别复制到各订阅队列。队列已满时丢弃最旧的消息。
 * @param pub 发布者。
 * @param data_ptr 待发送的消息地址。
 * @return 当前实现固定返回 1，包括没有订阅者的情况。
 */
uint8_t PubPushMessage(Publisher_t *pub, void *data_ptr);

#endif  // PUBSUB_H
