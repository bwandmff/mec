#ifndef __CONFIG_H__
#define __CONFIG_H__

#include "sensor.h"
#include "processor.h"
#include "distributor.h"

/* Configuration loader */
int config_load(const char *filename, 
               sensor_config_t *sensors, int *sensor_count,
               processor_config_t *proc_cfg,
               tcp_config_t *tcp_cfg,
               udp_config_t *udp_cfg,
               mqtt_config_t *mqtt_cfg);

int config_save(const char *filename,
               sensor_config_t *sensors, int sensor_count,
               processor_config_t *proc_cfg,
               tcp_config_t *tcp_cfg,
               udp_config_t *udp_cfg,
               mqtt_config_t *mqtt_cfg);

#endif /* __CONFIG_H__ */
