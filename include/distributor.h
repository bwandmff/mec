#ifndef __DISTRIBUTOR_H__
#define __DISTRIBUTOR_H__

#include "common.h"
#include "message.h"

/* TCP Server Config */
typedef struct {
    char    bind_ip[32];
    int     port;
    int     max_connections;
    bool    keepalive;
} tcp_config_t;

/* UDP Server Config */
typedef struct {
    char    bind_ip[32];
    int     port;
    int     buffer_size;
    bool    multicast_enable;
    char    multicast_group[32];
} udp_config_t;

/* MQTT Client Config */
typedef struct {
    char    broker_url[128];
    int     broker_port;
    char    client_id[64];
    char    username[64];
    char    password[64];
    char    pub_topic[128];
    char    sub_topic[128];
    int     qos;
    int     keepalive;
    bool    tls_enable;
} mqtt_config_t;

/* Distributor Module */
typedef struct distributor {
    msg_queue_t *input_queue;
    pthread_t    tcp_server;
    pthread_t    udp_server;
    pthread_t    mqtt_client;
    tcp_config_t tcp_cfg;
    udp_config_t udp_cfg;
    mqtt_config_t mqtt_cfg;
    bool         running;
} distributor_t;

/* API */
distributor_t* distributor_create(msg_queue_t *queue);
int            distributor_add_tcp(distributor_t *dist, const tcp_config_t *cfg);
int            distributor_add_udp(distributor_t *dist, const udp_config_t *cfg);
int            distributor_add_mqtt(distributor_t *dist, const mqtt_config_t *cfg);
int            distributor_start(distributor_t *dist);
int            distributor_stop(distributor_t *dist);
void           distributor_destroy(distributor_t *dist);

/* MQTT Client API */
int mqtt_client_init(const mqtt_config_t *config, msg_queue_t *queue);
int mqtt_client_publish(const char *topic, const void *payload, size_t len, int qos);
int mqtt_client_subscribe(const char *topic, int qos);
int mqtt_client_unsubscribe(const char *topic);
int mqtt_client_deinit(void);
bool mqtt_client_is_connected(void);

#endif /* __DISTRIBUTOR_H__ */
