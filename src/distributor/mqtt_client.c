/*
 * @file mqtt_client.c
 * @brief MQTT Client using Eclipse Paho MQTT C Library
 * @description: Full-featured MQTT client with auto-reconnect
 */

#include "distributor.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <stdbool.h>
#include "MQTTClient.h"

#define MQTT_RECONNECT_INTERVAL 5  /* seconds */

typedef struct {
    MQTTClient             client;
    mqtt_config_t         config;
    bool                  connected;
    bool                  running;
    bool                  reconnecting;
    pthread_t             thread;
    pthread_t             reconnect_thread;
    msg_queue_t          *queue;
    pthread_mutex_t       lock;
    pthread_cond_t        cond;
} mqtt_wrapper_t;

static mqtt_wrapper_t *g_mqtt = NULL;

static void delivery_callback(void *context, MQTTClient_deliveryToken dt) {
    (void)context;
    LOG_INFO("mqtt", "Message delivered: %d", 0, dt);
}

static int msgarrvd_callback(void *context, char *topicName, int topicLen, MQTTClient_message *message) {
    mqtt_wrapper_t *mqtt = (mqtt_wrapper_t*)context;
    
    (void)topicLen;
    
    if (!mqtt) return 0;

    char *payload = (char*)message->payload;
    
    LOG_INFO("mqtt", "Received on topic [%s]: %.*s", 0, topicName, message->payloadlen, payload);

    if (mqtt->queue) {
        uint8_t *data = malloc(message->payloadlen);
        if (data) {
            memcpy(data, payload, message->payloadlen);
            msg_queue_push(mqtt->queue, data, message->payloadlen, 0);
        }
    }

    MQTTClient_freeMessage(&message);
    MQTTClient_free(topicName);
    
    return 1;
}

static void connlost_callback(void *context, char *cause) {
    mqtt_wrapper_t *mqtt = (mqtt_wrapper_t*)context;
    if (mqtt) {
        LOG_ERROR("mqtt", "Connection lost: %s", 0, cause ? cause : "unknown");
        pthread_mutex_lock(&mqtt->lock);
        mqtt->connected = false;
        pthread_cond_signal(&mqtt->cond);
        pthread_mutex_unlock(&mqtt->lock);
    }
}

static int mqtt_do_connect(mqtt_wrapper_t *mqtt) {
    if (!mqtt) return -1;

    char client_id[64];
    if (mqtt->config.client_id[0]) {
        strncpy(client_id, mqtt->config.client_id, sizeof(client_id));
        client_id[sizeof(client_id) - 1] = '\0';
    } else {
        snprintf(client_id, sizeof(client_id), "mec_client_%d", getpid());
    }

    MQTTClient_create(&mqtt->client, 
                     mqtt->config.broker_url, 
                     client_id,
                     MQTTCLIENT_PERSISTENCE_NONE,
                     NULL);

    MQTTClient_setCallbacks(mqtt->client, mqtt, 
                           connlost_callback, 
                           msgarrvd_callback, 
                           delivery_callback);

    MQTTClient_connectOptions conn_opts = MQTTClient_connectOptions_initializer;
    conn_opts.keepAliveInterval = mqtt->config.keepalive;
    conn_opts.cleansession = 1;
    conn_opts.retryInterval = 2;

    if (mqtt->config.username[0]) {
        conn_opts.username = mqtt->config.username;
    }
    if (mqtt->config.password[0]) {
        conn_opts.password = mqtt->config.password;
    }

    LOG_INFO("mqtt", "Connecting to %s:%d ...", 0, mqtt->config.broker_url, mqtt->config.broker_port);
    
    int rc = MQTTClient_connect(mqtt->client, &conn_opts);

    if (rc != MQTTCLIENT_SUCCESS) {
        LOG_ERROR("mqtt", "Connection failed, code: %d", 0, rc);
        MQTTClient_destroy(&mqtt->client);
        return -1;
    }

    if (mqtt->config.sub_topic[0]) {
        rc = MQTTClient_subscribe(mqtt->client, mqtt->config.sub_topic, mqtt->config.qos);
        if (rc != MQTTCLIENT_SUCCESS) {
            LOG_WARN("mqtt", "Failed to subscribe to %s, code: %d", 0, mqtt->config.sub_topic, rc);
        } else {
            LOG_INFO("mqtt", "Subscribed to: %s (QoS %d)", 0, mqtt->config.sub_topic, mqtt->config.qos);
        }
    }

    return 0;
}

static void* mqtt_reconnect_thread(void *arg) {
    mqtt_wrapper_t *mqtt = (mqtt_wrapper_t*)arg;
    int retry_interval = MQTT_RECONNECT_INTERVAL;
    
    while (mqtt->running) {
        pthread_mutex_lock(&mqtt->lock);
        
        while (mqtt->connected && mqtt->running) {
            pthread_cond_wait(&mqtt->cond, &mqtt->lock);
        }
        
        if (!mqtt->running) {
            pthread_mutex_unlock(&mqtt->lock);
            break;
        }
        
        mqtt->reconnecting = true;
        pthread_mutex_unlock(&mqtt->lock);
        
        LOG_INFO("mqtt", "Attempting to reconnect in %d seconds...", 0, retry_interval);
        
        sleep(retry_interval);
        
        if (!mqtt->running) break;
        
        LOG_INFO("mqtt", "Reconnecting to MQTT broker...", 0);
        
        if (mqtt_do_connect(mqtt) == 0) {
            LOG_INFO("mqtt", "Reconnected successfully", 0);
            pthread_mutex_lock(&mqtt->lock);
            mqtt->connected = true;
            mqtt->reconnecting = false;
            pthread_mutex_unlock(&mqtt->lock);
            retry_interval = MQTT_RECONNECT_INTERVAL;
        } else {
            LOG_ERROR("mqtt", "Reconnection failed", 0);
            retry_interval = (retry_interval < 60) ? retry_interval * 2 : 60;
        }
    }
    
    return NULL;
}

int mqtt_client_init(const mqtt_config_t *config, msg_queue_t *queue) {
    if (!config) {
        LOG_ERROR("mqtt", "Config is NULL", 0);
        return -1;
    }

    if (g_mqtt) {
        mqtt_client_deinit();
    }

    g_mqtt = calloc(1, sizeof(mqtt_wrapper_t));
    if (!g_mqtt) {
        LOG_ERROR("mqtt", "Failed to allocate memory", 0);
        return -1;
    }

    memcpy(&g_mqtt->config, config, sizeof(mqtt_config_t));
    g_mqtt->queue = queue;
    g_mqtt->running = true;
    g_mqtt->reconnecting = false;
    pthread_mutex_init(&g_mqtt->lock, NULL);
    pthread_cond_init(&g_mqtt->cond, NULL);

    if (mqtt_do_connect(g_mqtt) != 0) {
        LOG_ERROR("mqtt", "Initial connection failed, starting reconnect thread...", 0);
    }

    g_mqtt->connected = (mqtt_do_connect(g_mqtt) == 0);
    
    pthread_create(&g_mqtt->reconnect_thread, NULL, mqtt_reconnect_thread, g_mqtt);

    LOG_INFO("mqtt", "MQTT client initialized, connected=%s", 0, g_mqtt->connected ? "true" : "false");

    return 0;
}

int mqtt_client_publish(const char *topic, const void *payload, size_t len, int qos) {
    if (!g_mqtt) {
        return -1;
    }

    pthread_mutex_lock(&g_mqtt->lock);
    bool connected = g_mqtt->connected;
    pthread_mutex_unlock(&g_mqtt->lock);

    if (!connected) {
        LOG_ERROR("mqtt", "MQTT client not connected", 0);
        return -1;
    }

    if (!topic || !payload) {
        LOG_ERROR("mqtt", "Invalid parameters", 0);
        return -1;
    }

    pthread_mutex_lock(&g_mqtt->lock);

    MQTTClient_message pubmsg = MQTTClient_message_initializer;
    pubmsg.payload = (void*)payload;
    pubmsg.payloadlen = len;
    pubmsg.qos = qos;
    pubmsg.retained = 0;

    MQTTClient_deliveryToken token;
    int rc = MQTTClient_publishMessage(g_mqtt->client, topic, &pubmsg, &token);

    pthread_mutex_unlock(&g_mqtt->lock);

    if (rc != MQTTCLIENT_SUCCESS) {
        LOG_ERROR("mqtt", "Failed to publish, return code: %d", 0, rc);
        return -1;
    }

    if (qos > 0) {
        MQTTClient_waitForCompletion(g_mqtt->client, token, 10000);
    }

    return 0;
}

int mqtt_client_subscribe(const char *topic, int qos) {
    if (!g_mqtt) {
        return -1;
    }

    pthread_mutex_lock(&g_mqtt->lock);
    bool connected = g_mqtt->connected;
    pthread_mutex_unlock(&g_mqtt->lock);

    if (!connected) {
        LOG_ERROR("mqtt", "MQTT client not connected", 0);
        return -1;
    }

    if (!topic) {
        LOG_ERROR("mqtt", "Topic is NULL", 0);
        return -1;
    }

    int rc = MQTTClient_subscribe(g_mqtt->client, topic, qos);
    
    if (rc != MQTTCLIENT_SUCCESS) {
        LOG_ERROR("mqtt", "Failed to subscribe to %s, code: %d", 0, topic, rc);
        return -1;
    }

    LOG_INFO("mqtt", "Subscribed to: %s (QoS %d)", 0, topic, qos);
    return 0;
}

int mqtt_client_unsubscribe(const char *topic) {
    if (!g_mqtt || !g_mqtt->connected) {
        return -1;
    }

    if (!topic) {
        return -1;
    }

    int rc = MQTTClient_unsubscribe(g_mqtt->client, topic);
    
    if (rc != MQTTCLIENT_SUCCESS) {
        LOG_ERROR("mqtt", "Failed to unsubscribe from %s, code: %d", 0, topic, rc);
        return -1;
    }

    LOG_INFO("mqtt", "Unsubscribed from: %s", 0, topic);
    return 0;
}

int mqtt_client_deinit(void) {
    if (!g_mqtt) {
        return 0;
    }

    g_mqtt->running = false;
    
    pthread_mutex_lock(&g_mqtt->lock);
    g_mqtt->connected = true;
    pthread_cond_signal(&g_mqtt->cond);
    pthread_mutex_unlock(&g_mqtt->lock);

    if (g_mqtt->reconnect_thread) {
        pthread_join(g_mqtt->reconnect_thread, NULL);
    }

    if (g_mqtt->connected) {
        MQTTClient_disconnect(g_mqtt->client, 10000);
    }

    MQTTClient_destroy(&g_mqtt->client);
    pthread_mutex_destroy(&g_mqtt->lock);
    pthread_cond_destroy(&g_mqtt->cond);
    
    free(g_mqtt);
    g_mqtt = NULL;

    LOG_INFO("mqtt", "MQTT client deinitialized", 0);
    return 0;
}

bool mqtt_client_is_connected(void) {
    if (!g_mqtt) return false;
    pthread_mutex_lock(&g_mqtt->lock);
    bool connected = g_mqtt->connected;
    pthread_mutex_unlock(&g_mqtt->lock);
    return connected;
}
