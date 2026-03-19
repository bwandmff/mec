#ifndef __PROCESSOR_H__
#define __PROCESSOR_H__

#include "common.h"
#include "message.h"
#include "sensor.h"

/* Processor Configuration */
typedef struct {
    bool     fusion_enabled;
    char     fusion_method[32];  /* kalman */
    bool     filter_enabled;
    char     filter_method[32];  /* moving_average, median */
    int      filter_window_size;
} processor_config_t;

/* Processor Module */
typedef struct processor {
    msg_queue_t       *input_queue;
    msg_queue_t       *output_queue;
    processor_config_t config;
    bool              running;
    bool              started;
    pthread_t         thread;
    void             *priv;
} processor_t;

/* API */
processor_t* processor_create(msg_queue_t *input, msg_queue_t *output, const processor_config_t *config);
int           processor_start(processor_t *proc);
int           processor_stop(processor_t *proc);
void          processor_destroy(processor_t *proc);

/* Data Parser */
int parser_radar_parse(const uint8_t *data, size_t len, object_track_t *objects, int max_count);
int parser_camera_parse(const uint8_t *data, size_t len, object_track_t *objects, int max_count);
int parser_lidar_parse(const uint8_t *data, size_t len, object_track_t *objects, int max_count);

/* Data Fusion */
int fusion_kalman_update(processor_t *proc, object_track_t *input, object_track_t *output);
void fusion_predict_all(float dt);
void fusion_cleanup(void);
uint16_t fusion_update(float x, float y, uint8_t sensor_id, float timestamp);
int fusion_get_track_count(void);
int fusion_get_tracks(object_track_t *tracks, int max_count);

/* Data Filter */
int filter_moving_average(float *data, int size, int window);
int filter_median(float *data, int size);

#endif /* __PROCESSOR_H__ */
