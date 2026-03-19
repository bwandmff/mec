#ifndef __MESSAGE_H__
#define __MESSAGE_H__

#include "common.h"
#include <pthread.h>

#define MAX_QUEUE_SIZE 10000

typedef enum {
    MSG_QUEUE_RAW,       /* 原始传感器数据 */
    MSG_QUEUE_PROCESSED, /* 处理后数据 */
    MSG_QUEUE_DISTRIBUTE /* 待分发数据 */
} queue_type_t;

typedef struct message {
    uint8_t  *data;
    size_t    len;
    uint64_t  timestamp;
    int       sensor_id;
    struct message *next;
} message_t;

typedef struct {
    message_t   *head;
    message_t   *tail;
    size_t      count;
    size_t      max_size;
    pthread_mutex_t lock;
    pthread_cond_t  cond;
    bool        shutdown;
} msg_queue_t;

/* Message Queue API */
msg_queue_t* msg_queue_create(size_t max_size);
void         msg_queue_destroy(msg_queue_t *queue);
int          msg_queue_push(msg_queue_t *queue, const uint8_t *data, size_t len, int sensor_id);
message_t*   msg_queue_pop(msg_queue_t *queue, int timeout_ms);
size_t       msg_queue_size(msg_queue_t *queue);

#endif /* __MESSAGE_H__ */
