/*
 * @file parser.c
 * @brief Data parsers for radar, camera, lidar
 */

#include "processor.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* Radar Parser 
 * Assume binary format: 
 * [header:2B] [id:1B] [count:1B] [objects...]
 * Each object: [x:4B] [y:4B] [vx:4B] [vy:4B] [class:1B] [conf:1B]
 */
#define RADAR_HEADER 0xAA55

int parser_radar_parse(const uint8_t *data, size_t len, object_track_t *objects, int max_count) {
    if (!data || !objects || len < 4) return 0;

    /* Check header */
    uint16_t header = (data[0] << 8) | data[1];
    if (header != RADAR_HEADER) {
        LOG_DEBUG("parser", "Invalid radar header: 0x%04X", header);
        return 0;
    }

    int obj_count = data[3];
    if (obj_count > max_count) obj_count = max_count;

    const uint8_t *ptr = data + 4;
    for (int i = 0; i < obj_count; i++) {
        if (ptr + 18 > data + len) break;

        objects[i].timestamp = get_timestamp_ms();
        objects[i].sensor_id = data[2];

        /* Parse position */
        memcpy(&objects[i].position_x, ptr, 4);
        memcpy(&objects[i].position_y, ptr + 4, 4);
        memcpy(&objects[i].velocity_x, ptr + 8, 4);
        memcpy(&objects[i].velocity_y, ptr + 12, 4);
        
        objects[i].object_class = ptr[16];
        objects[i].confidence = ptr[17] / 255.0f;
        objects[i].track_id = i;
        objects[i].flags = 0;

        ptr += 18;
    }

    LOG_DEBUG("parser", "Parsed %d radar objects", obj_count);
    return obj_count;
}

/* Camera Parser
 * Assume JSON format: 
 * {"objects": [{"x": 1.0, "y": 2.0, "class": "car", "confidence": 0.9}, ...]}
 */
int parser_camera_parse(const uint8_t *data, size_t len, object_track_t *objects, int max_count) {
    if (!data || !objects || len < 10) return 0;

    /* Simple JSON parsing - find objects array */
    /* This is a simplified version - in production use json parser */
    const char *str = (const char*)data;
    
    /* Look for "objects" */
    const char *obj_start = strstr(str, "\"objects\"");
    if (!obj_start) return 0;

    int count = 0;
    const char *p = obj_start;
    
    while (count < max_count && p < str + len) {
        /* Find next object start */
        p = strstr(p, "{\"x\":");
        if (!p) break;

        /* Parse x, y */
        float x = 0, y = 0;
        char class_name[32] = {0};
        float conf = 0;

        sscanf(p, "{\"x\":%f,\"y\":%f,\"class\": \"%[^\"]\", \"confidence\":%f", 
                &x, &y, class_name, &conf);

        objects[count].timestamp = get_timestamp_ms();
        objects[count].sensor_id = 0;
        objects[count].position_x = x;
        objects[count].position_y = y;
        objects[count].velocity_x = 0;
        objects[count].velocity_y = 0;
        objects[count].confidence = conf;
        objects[count].track_id = count;
        
        /* Map class name to ID */
        if (strcmp(class_name, "car") == 0) objects[count].object_class = 1;
        else if (strcmp(class_name, "person") == 0) objects[count].object_class = 2;
        else if (strcmp(class_name, "bike") == 0) objects[count].object_class = 3;
        else objects[count].object_class = 0;

        count++;
        p += 10;
    }

    LOG_DEBUG("parser", "Parsed %d camera objects", count);
    return count;
}

/* Lidar Parser
 * Assume PointCloud format:
 * [timestamp:8B] [point_count:4B] [points...]
 * Each point: [x:4B] [y:4B] [z:4B] [intensity:1B]
 */
int parser_lidar_parse(const uint8_t *data, size_t len, object_track_t *objects, int max_count) {
    if (!data || !objects || len < 12) return 0;

    uint64_t timestamp;
    memcpy(&timestamp, data, 8);
    int point_count;
    memcpy(&point_count, data + 8, 4);

    if (point_count > max_count) point_count = max_count;

    const float *points = (const float*)(data + 12);
    
    /* Cluster points into objects (simplified) */
    /* In production use DBSCAN or Euclidean clustering */
    int obj_count = 0;
    for (int i = 0; i < point_count && obj_count < max_count; i++) {
        /* Use intensity to filter */
        uint8_t intensity = ((const uint8_t*)(data + 12 + point_count * 16))[i];
        if (intensity < 50) continue;  /* Filter low intensity */

        /* Simple clustering: group nearby points */
        bool found = false;
        for (int j = 0; j < obj_count; j++) {
            float dx = points[i*4] - objects[j].position_x;
            float dy = points[i*4+1] - objects[j].position_y;
            if (dx*dx + dy*dy < 1.0) {  /* Within 1m */
                /* Update centroid */
                int n = (objects[j].flags >> 2) + 1;
                objects[j].position_x = (objects[j].position_x * (n-1) + points[i*4]) / n;
                objects[j].position_y = (objects[j].position_y * (n-1) + points[i*4+1]) / n;
                objects[j].flags = (objects[j].flags & 0x03) | ((n) << 2);
                found = true;
                break;
            }
        }

        if (!found) {
            objects[obj_count].timestamp = timestamp;
            objects[obj_count].sensor_id = 0;
            objects[obj_count].position_x = points[i*4];
            objects[obj_count].position_y = points[i*4+1];
            objects[obj_count].position_x = points[i*4+2];
            objects[obj_count].velocity_x = 0;
            objects[obj_count].velocity_y = 0;
            objects[obj_count].confidence = intensity / 255.0f;
            objects[obj_count].object_class = 1;  /* Default: obstacle */
            objects[obj_count].track_id = obj_count;
            objects[obj_count].flags = (1 << 2);  /* 1 point */
            obj_count++;
        }
    }

    LOG_DEBUG("parser", "Parsed %d lidar objects from %d points", obj_count, point_count);
    return obj_count;
}
