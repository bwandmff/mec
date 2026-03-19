#define _POSIX_C_SOURCE 199309L

#include "message.h"
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <time.h>

/* Memory pool for messages */
#define MSG_POOL_SIZE  256
#define MSG_DATA_POOL_SIZE  128
#define MSG_DATA_BLOCK_SIZE 2048  /* Default data block size */

typedef struct msg_pool_node {
    message_t msg;
    struct msg_pool_node *next;
} msg_pool_node_t;

typedef struct {
    uint8_t *data;
    size_t size;
    struct msg_data_pool *next;
} msg_data_block_t;

typedef struct msg_data_pool {
    msg_data_block_t *blocks;
    uint8_t *free_ptr;
    uint8_t *end_ptr;
    struct msg_data_pool *next_pool;
} msg_data_pool_t;

static msg_pool_node_t g_msg_pool[MSG_POOL_SIZE];
static msg_pool_node_t *g_msg_free_list = NULL;
static msg_data_pool_t *g_data_pool = NULL;
static pthread_mutex_t g_pool_lock = PTHREAD_MUTEX_INITIALIZER;

/* Initialize message pool */
static void msg_pool_init(void) {
    static bool initialized = false;
    if (initialized) return;
    
    pthread_mutex_lock(&g_pool_lock);
    if (initialized) {
        pthread_mutex_unlock(&g_pool_lock);
        return;
    }
    
    /* Initialize free list */
    g_msg_free_list = NULL;
    for (int i = 0; i < MSG_POOL_SIZE; i++) {
        g_msg_pool[i].next = g_msg_free_list;
        g_msg_free_list = &g_msg_pool[i];
    }
    
    /* Allocate initial data pool */
    msg_data_pool_t *pool = calloc(1, sizeof(msg_data_pool_t));
    if (pool) {
        pool->blocks = calloc(MSG_DATA_POOL_SIZE, sizeof(msg_data_block_t));
        if (pool->blocks) {
            pool->blocks[0].data = calloc(MSG_DATA_POOL_SIZE, MSG_DATA_BLOCK_SIZE);
            if (pool->blocks[0].data) {
                pool->blocks[0].size = MSG_DATA_POOL_SIZE * MSG_DATA_BLOCK_SIZE;
                pool->free_ptr = pool->blocks[0].data;
                pool->end_ptr = pool->blocks[0].data + pool->blocks[0].size;
                pool->next_pool = NULL;
                g_data_pool = pool;
            }
        }
    }
    
    initialized = true;
    pthread_mutex_unlock(&g_pool_lock);
}

/* Allocate message from pool */
static message_t* msg_alloc_from_pool(void) {
    msg_pool_init();
    
    pthread_mutex_lock(&g_pool_lock);
    if (g_msg_free_list) {
        msg_pool_node_t *node = g_msg_free_list;
        g_msg_free_list = node->next;
        pthread_mutex_unlock(&g_pool_lock);
        memset(&node->msg, 0, sizeof(message_t));
        return &node->msg;
    }
    pthread_mutex_unlock(&g_pool_lock);
    
    /* Fallback to malloc if pool exhausted */
    return calloc(1, sizeof(message_t));
}

/* Free message to pool */
static void msg_free_to_pool(message_t *msg) {
    if (!msg) return;
    
    msg_pool_node_t *node = (msg_pool_node_t *)msg;
    
    pthread_mutex_lock(&g_pool_lock);
    if (node >= g_msg_pool && node < g_msg_pool + MSG_POOL_SIZE) {
        node->next = g_msg_free_list;
        g_msg_free_list = node;
        pthread_mutex_unlock(&g_pool_lock);
        return;
    }
    pthread_mutex_unlock(&g_pool_lock);
    
    /* Not in pool, this shouldn't happen normally */
    free(msg);
}

/* Allocate data buffer from pool */
static uint8_t* msg_data_alloc_from_pool(size_t len) {
    msg_pool_init();
    
    pthread_mutex_lock(&g_pool_lock);
    
    /* Try to allocate from existing pools */
    msg_data_pool_t *pool = g_data_pool;
    while (pool) {
        size_t remaining = pool->end_ptr - pool->free_ptr;
        if (remaining >= len) {
            uint8_t *ptr = pool->free_ptr;
            pool->free_ptr += len;
            pthread_mutex_unlock(&g_pool_lock);
            return ptr;
        }
        pool = pool->next_pool;
    }
    
    /* Need new pool */
    size_t alloc_size = (len > MSG_DATA_BLOCK_SIZE) ? 
        ((len + MSG_DATA_BLOCK_SIZE - 1) / MSG_DATA_BLOCK_SIZE) * MSG_DATA_BLOCK_SIZE :
        MSG_DATA_POOL_SIZE * MSG_DATA_BLOCK_SIZE;
    
    msg_data_pool_t *new_pool = calloc(1, sizeof(msg_data_pool_t));
    if (new_pool) {
        new_pool->blocks = calloc(MSG_DATA_POOL_SIZE, sizeof(msg_data_block_t));
        if (new_pool->blocks) {
            new_pool->blocks[0].data = malloc(alloc_size);
            if (new_pool->blocks[0].data) {
                new_pool->blocks[0].size = alloc_size;
                new_pool->free_ptr = new_pool->blocks[0].data + len;
                new_pool->end_ptr = new_pool->blocks[0].data + alloc_size;
                new_pool->next_pool = g_data_pool;
                g_data_pool = new_pool;
                pthread_mutex_unlock(&g_pool_lock);
                return new_pool->blocks[0].data;
            }
        }
    }
    
    pthread_mutex_unlock(&g_pool_lock);
    
    /* Fallback to malloc */
    uint8_t *ptr = malloc(len);
    return ptr;
}

msg_queue_t* msg_queue_create(size_t max_size) {
    msg_queue_t *queue = calloc(1, sizeof(msg_queue_t));
    if (!queue) return NULL;

    queue->max_size = max_size > 0 ? max_size : MAX_QUEUE_SIZE;
    pthread_mutex_init(&queue->lock, NULL);
    pthread_cond_init(&queue->cond, NULL);
    
    msg_pool_init();

    return queue;
}

void msg_queue_destroy(msg_queue_t *queue) {
    if (!queue) return;

    pthread_mutex_lock(&queue->lock);
    
    message_t *msg = queue->head;
    while (msg) {
        message_t *next = msg->next;
        if (msg->data) free(msg->data);
        msg_free_to_pool(msg);
        msg = next;
    }

    pthread_mutex_unlock(&queue->lock);
    pthread_mutex_destroy(&queue->lock);
    pthread_cond_destroy(&queue->cond);
    free(queue);
}

int msg_queue_push(msg_queue_t *queue, const uint8_t *data, size_t len, int sensor_id) {
    if (!queue || !data || queue->shutdown) return -1;

    message_t *msg = msg_alloc_from_pool();
    if (!msg) return -1;

    msg->data = msg_data_alloc_from_pool(len);
    if (!msg->data) {
        msg_free_to_pool(msg);
        return -1;
    }

    memcpy(msg->data, data, len);
    msg->len = len;
    msg->timestamp = get_timestamp_ms();
    msg->sensor_id = sensor_id;
    msg->next = NULL;

    pthread_mutex_lock(&queue->lock);

    if (queue->count >= queue->max_size) {
        /* Drop oldest message */
        message_t *old = queue->head;
        queue->head = old->next;
        if (old->data) free(old->data);  /* Can't return to pool easily */
        msg_free_to_pool(old);
        queue->count--;
    }

    if (queue->tail) {
        queue->tail->next = msg;
    } else {
        queue->head = msg;
    }
    queue->tail = msg;
    queue->count++;

    pthread_cond_signal(&queue->cond);
    pthread_mutex_unlock(&queue->lock);

    return 0;
}

message_t* msg_queue_pop(msg_queue_t *queue, int timeout_ms) {
    if (!queue) return NULL;

    pthread_mutex_lock(&queue->lock);

    while (queue->count == 0 && !queue->shutdown) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += timeout_ms / 1000;
        ts.tv_nsec += (timeout_ms % 1000) * 1000000;
        
        int ret = pthread_cond_timedwait(&queue->cond, &queue->lock, &ts);
        if (ret == ETIMEDOUT) {
            pthread_mutex_unlock(&queue->lock);
            return NULL;
        }
    }

    if (queue->shutdown) {
        pthread_mutex_unlock(&queue->lock);
        return NULL;
    }

    message_t *msg = queue->head;
    queue->head = msg->next;
    if (!queue->head) {
        queue->tail = NULL;
    }
    queue->count--;

    pthread_mutex_unlock(&queue->lock);

    return msg;
}

size_t msg_queue_size(msg_queue_t *queue) {
    if (!queue) return 0;
    size_t size;
    pthread_mutex_lock(&queue->lock);
    size = queue->count;
    pthread_mutex_unlock(&queue->lock);
    return size;
}
