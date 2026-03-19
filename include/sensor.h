#ifndef __SENSOR_H__
#define __SENSOR_H__

#include "common.h"
#include "message.h"

/* Sensor Configuration */
typedef struct {
    char      id[64];
    int       type;
    int       protocol;
    char      params[256];
    bool      enabled;
    uint32_t  timeout_ms;
} sensor_config_t;

/* Sensor Status */
typedef enum {
    SENSOR_OFFLINE = 0,
    SENSOR_CONNECTING,
    SENSOR_ONLINE,
    SENSOR_ERROR
} sensor_status_t;

/* Sensor Object Data */
typedef struct {
    uint64_t timestamp;
    uint32_t sensor_id;
    float    position_x;
    float    position_y;
    float    velocity_x;
    float    velocity_y;
    float    acceleration_x;
    float    acceleration_y;
    float    object_class;
    float    confidence;
    uint8_t  track_id;
    uint8_t  flags;
} object_track_t;

/* Sensor Manager */
typedef struct sensor_manager sensor_manager_t;

/* API */
sensor_manager_t* sensor_manager_create(msg_queue_t *raw_queue);
int               sensor_manager_add(sensor_manager_t *mgr, const sensor_config_t *config);
int               sensor_manager_start(sensor_manager_t *mgr);
int               sensor_manager_stop(sensor_manager_t *mgr);
void              sensor_manager_destroy(sensor_manager_t *mgr);
sensor_status_t   sensor_manager_get_status(sensor_manager_t *mgr, const char *sensor_id);

#endif /* __SENSOR_H__ */
