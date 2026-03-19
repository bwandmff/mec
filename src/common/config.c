/*
 * @file config.c
 * @brief Configuration file loader
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sensor.h"
#include "processor.h"
#include "distributor.h"

/* Simple JSON parser for config */
typedef enum {
    JSON_NULL,
    JSON_OBJECT,
    JSON_ARRAY,
    JSON_STRING,
    JSON_NUMBER,
    JSON_TRUE,
    JSON_FALSE
} json_type_t;

typedef struct json_value {
    json_type_t type;
    char       *str;
    double      num;
    void       *obj;
} json_value_t;

static void json_skip_whitespace(const char **p) {
    while (**p && (**p == ' ' || **p == '\t' || **p == '\n' || **p == '\r')) (*p)++;
}

static int json_parse_object(const char **p, void *config);

static json_value_t* json_parse_value(const char **p) {
    json_skip_whitespace(p);
    if (!**p) return NULL;

    json_value_t *v = calloc(1, sizeof(json_value_t));
    if (!v) return NULL;

    switch (**p) {
        case '{':
            (*p)++;
            if (json_parse_object(p, v) == 0) {
                v->type = JSON_OBJECT;
            }
            break;
        case '[':
            (*p)++;
            v->type = JSON_ARRAY;
            /* TODO: parse array */
            break;
        case '"':
            (*p)++;
            {
                const char *start = *p;
                while (**p && **p != '"') (*p)++;
                size_t len = *p - start;
                v->str = malloc(len + 1);
                if (v->str) {
                    memcpy(v->str, start, len);
                    v->str[len] = '\0';
                }
                v->type = JSON_STRING;
                if (**p == '"') (*p)++;
            }
            break;
        case 't':
            if (strncmp(*p, "true", 4) == 0) {
                v->type = JSON_TRUE;
                (*p) += 4;
            }
            break;
        case 'f':
            if (strncmp(*p, "false", 5) == 0) {
                v->type = JSON_FALSE;
                (*p) += 5;
            }
            break;
        default:
            if (**p == '-' || (**p >= '0' && **p <= '9')) {
                char *end;
                v->num = strtod(*p, &end);
                *p = end;
                v->type = JSON_NUMBER;
            }
            break;
    }

    return v;
}

static int json_parse_object(const char **p, void *config) {
    (void)config;
    json_skip_whitespace(p);
    if (**p != '{') return -1;
    (*p)++;

    while (**p && **p != '}') {
        json_skip_whitespace(p);
        if (**p != '"') break;
        (*p)++;

        /* Parse key */
        const char *key_start = *p;
        while (**p && **p != '"') (*p)++;
        size_t key_len = *p - key_start;
        char key[64] = {0};
        if (key_len < sizeof(key)) {
            memcpy(key, key_start, key_len);
        }

        if (**p == '"') (*p)++;
        json_skip_whitespace(p);
        if (**p == ':') (*p)++;

        json_value_t *value = json_parse_value(p);
        if (value) {
            /* TODO: Store value based on key */
            LOG_DEBUG("config", "Key: %s", key);
            free(value->str);
            free(value);
        }

        json_skip_whitespace(p);
        if (**p == ',') (*p)++;
    }

    if (**p == '}') (*p)++;
    return 0;
}

/* Load config from file */
int config_load(const char *filename, 
                sensor_config_t *sensors, int *sensor_count,
                processor_config_t *proc_cfg,
                tcp_config_t *tcp_cfg,
                udp_config_t *udp_cfg,
                mqtt_config_t *mqtt_cfg) {
    
    (void)sensors;
    (void)sensor_count;
    (void)proc_cfg;
    (void)tcp_cfg;
    (void)udp_cfg;
    (void)mqtt_cfg;
    
    FILE *fp = fopen(filename, "r");
    if (!fp) {
        LOG_ERROR("config", "Failed to open config file: %s", filename);
        return -1;
    }

    /* Get file size */
    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);

    char *content = malloc(fsize + 1);
    if (!content) {
        fclose(fp);
        return -1;
    }

    if (fread(content, 1, fsize, fp) != (size_t)fsize) {
        LOG_WARN("config", "Failed to read full config file", 0);
    }
    content[fsize] = '\0';
    fclose(fp);

    /* Parse JSON */
    const char *p = content;
    json_value_t root = {0};
    root.type = JSON_OBJECT;
    json_parse_object(&p, &root);

    /* TODO: Extract values */

    free(content);

    LOG_INFO("config", "Config loaded from %s", filename);
    return 0;
}

/* Save config to file */
int config_save(const char *filename,
                sensor_config_t *sensors, int sensor_count,
                processor_config_t *proc_cfg,
                tcp_config_t *tcp_cfg,
                udp_config_t *udp_cfg,
                mqtt_config_t *mqtt_cfg) {
    
    (void)proc_cfg;
    (void)tcp_cfg;
    (void)udp_cfg;
    (void)mqtt_cfg;
    
    FILE *fp = fopen(filename, "w");
    if (!fp) {
        LOG_ERROR("config", "Failed to save config: %s", filename);
        return -1;
    }

    fprintf(fp, "{\n");
    fprintf(fp, "  \"server\": {\n");
    fprintf(fp, "    \"log_level\": \"INFO\",\n");
    fprintf(fp, "    \"log_file\": \"/var/log/mec/mec.log\"\n");
    fprintf(fp, "  },\n");

    /* Sensors */
    fprintf(fp, "  \"sensors\": [\n");
    for (int i = 0; i < sensor_count; i++) {
        fprintf(fp, "    {\n");
        fprintf(fp, "      \"id\": \"%s\",\n", sensors[i].id);
        fprintf(fp, "      \"type\": %d,\n", sensors[i].type);
        fprintf(fp, "      \"protocol\": %d,\n", sensors[i].protocol);
        fprintf(fp, "      \"params\": \"%s\",\n", sensors[i].params);
        fprintf(fp, "      \"enabled\": %s\n", sensors[i].enabled ? "true" : "false");
        fprintf(fp, "    }%s\n", (i < sensor_count - 1) ? "," : "");
    }
    fprintf(fp, "  ],\n");

    /* Distribution */
    fprintf(fp, "  \"distribution\": {\n");
    fprintf(fp, "    \"tcp\": {\n");
    fprintf(fp, "      \"enabled\": true,\n");
    fprintf(fp, "      \"port\": %d\n", tcp_cfg->port);
    fprintf(fp, "    },\n");
    fprintf(fp, "    \"udp\": {\n");
    fprintf(fp, "      \"enabled\": true,\n");
    fprintf(fp, "      \"port\": %d\n", udp_cfg->port);
    fprintf(fp, "    },\n");
    fprintf(fp, "    \"mqtt\": {\n");
    fprintf(fp, "      \"enabled\": false,\n");
    fprintf(fp, "      \"broker\": \"%s:%d\"\n", mqtt_cfg->broker_url, mqtt_cfg->broker_port);
    fprintf(fp, "    }\n");
    fprintf(fp, "  }\n");
    fprintf(fp, "}\n");

    fclose(fp);
    LOG_INFO("config", "Config saved to %s", filename);
    return 0;
}
