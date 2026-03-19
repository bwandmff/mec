#ifndef __COMMON_H__
#define __COMMON_H__

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <sys/time.h>

/* Version */
#define MEC_VERSION "1.0.0"
#define MEC_MAGIC 0x54524350  /* "TRCP" */

/* Message Types */
#define MSG_TYPE_HEARTBEAT  1
#define MSG_TYPE_DATA       2
#define MSG_TYPE_CONTROL    3
#define MSG_TYPE_ALARM      4

/* Log Levels */
#define LOG_LEVEL_ERROR   0
#define LOG_LEVEL_WARN    1
#define LOG_LEVEL_INFO    2
#define LOG_LEVEL_DEBUG   3

/* Sensor Types */
#define SENSOR_TYPE_RADAR      1
#define SENSOR_TYPE_CAMERA     2
#define SENSOR_TYPE_LIDAR      3
#define SENSOR_TYPE_LOOP       4
#define SENSOR_TYPE_WEATHER    5

/* Protocol Types */
#define PROTOCOL_RTSP   1
#define PROTOCOL_CAN    2
#define PROTOCOL_SERIAL 3
#define PROTOCOL_UDP    4
#define PROTOCOL_TCP    5
#define PROTOCOL_MQTT   6
#define PROTOCOL_MODBUS 7

/* Protocol Buffer */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t msg_type;
    uint32_t payload_len;
    uint32_t checksum;
    uint8_t  payload[];
} __attribute__((packed)) trcp_header_t;

/* Timestamp */
static inline uint64_t get_timestamp_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

/* Logging */
void log_init(const char *level, const char *file);
void log_message(int level, const char *tag, const char *fmt, ...);

/* Macros - GNU99 allows ##__VA_ARGS__ for empty args */
#define LOG_ERROR(tag, fmt, ...) log_message(LOG_LEVEL_ERROR, tag, fmt, ##__VA_ARGS__)
#define LOG_WARN(tag, fmt, ...)  log_message(LOG_LEVEL_WARN, tag, fmt, ##__VA_ARGS__)
#define LOG_INFO(tag, fmt, ...)  log_message(LOG_LEVEL_INFO, tag, fmt, ##__VA_ARGS__)
#define LOG_DEBUG(tag, fmt, ...) log_message(LOG_LEVEL_DEBUG, tag, fmt, ##__VA_ARGS__)

#endif /* __COMMON_H__ */
