#ifndef __SENSOR_DRIVER_H__
#define __SENSOR_DRIVER_H__

#include "sensor.h"
#include "message.h"

/* RTSP Client */
void* rtsp_client_create(const char *url, msg_queue_t *queue);
int   rtsp_client_start(void *handle);
int   rtsp_client_stop(void *handle);
void  rtsp_client_destroy(void *handle);

/* Serial Client */
void* serial_client_create(const char *device, int baudrate, msg_queue_t *queue);
int   serial_client_start(void *handle);
int   serial_client_stop(void *handle);
void  serial_client_destroy(void *handle);

#endif /* __SENSOR_DRIVER_H__ */
