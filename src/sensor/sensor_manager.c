/*
 * @file sensor_manager.c
 * @brief Sensor manager implementation
 */

#include "sensor.h"
#include <pthread.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

struct sensor_manager {
    msg_queue_t    *raw_queue;
    sensor_config_t sensors[32];
    int             sensor_count;
    pthread_t       thread;
    bool           running;
    bool           started;
};

static void* sensor_manager_thread(void *arg) {
    sensor_manager_t *mgr = (sensor_manager_t*)arg;
    
    LOG_INFO("sensor_mgr", "Sensor manager thread started");

    while (mgr->running) {
        /* TODO: Poll sensors, receive data */
        /* TODO: Push raw data to queue */
        sleep(1);
    }

    LOG_INFO("sensor_mgr", "Sensor manager thread stopped");
    return NULL;
}

sensor_manager_t* sensor_manager_create(msg_queue_t *raw_queue) {
    sensor_manager_t *mgr = calloc(1, sizeof(sensor_manager_t));
    if (!mgr) return NULL;
    mgr->raw_queue = raw_queue;
    return mgr;
}

int sensor_manager_add(sensor_manager_t *mgr, const sensor_config_t *config) {
    if (!mgr || mgr->sensor_count >= 32) return -1;
    memcpy(&mgr->sensors[mgr->sensor_count++], config, sizeof(sensor_config_t));
    LOG_INFO("sensor_mgr", "Added sensor: %s", config->id);
    return 0;
}

int sensor_manager_start(sensor_manager_t *mgr) {
    if (!mgr) return -1;
    if (mgr->started) return 0;  /* Already started */
    
    mgr->running = true;
    int ret = pthread_create(&mgr->thread, NULL, sensor_manager_thread, mgr);
    if (ret != 0) {
        LOG_ERROR("sensor_mgr", "Failed to create thread: %s", strerror(ret));
        mgr->running = false;
        return -1;
    }
    mgr->started = true;
    return 0;
}

int sensor_manager_stop(sensor_manager_t *mgr) {
    if (!mgr) return -1;
    if (!mgr->started) return 0;  /* Not started */
    
    mgr->running = false;
    pthread_join(mgr->thread, NULL);
    mgr->started = false;
    return 0;
}

void sensor_manager_destroy(sensor_manager_t *mgr) {
    if (mgr) free(mgr);
}

sensor_status_t sensor_manager_get_status(sensor_manager_t *mgr, const char *sensor_id) {
    (void)mgr; (void)sensor_id;
    return SENSOR_ONLINE;  /* TODO */
}
