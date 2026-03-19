/*
 * @file distributor.c
 * @brief Data distributor implementation
 */

#include "distributor.h"
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

static void* tcp_server_thread(void *arg) {
    distributor_t *dist = (distributor_t*)arg;
    LOG_INFO("dist_tcp", "TCP server thread started on port %d", dist->tcp_cfg.port);
    
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) {
        LOG_ERROR("dist_tcp", "Failed to create socket: %s", strerror(errno));
        return NULL;
    }

    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(dist->tcp_cfg.port);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        LOG_ERROR("dist_tcp", "Failed to bind port %d: %s", dist->tcp_cfg.port, strerror(errno));
        close(sock);
        return NULL;
    }

    listen(sock, dist->tcp_cfg.max_connections);

    while (dist->running) {
        struct sockaddr_in client;
        socklen_t len = sizeof(client);
        int client_sock = accept(sock, (struct sockaddr*)&client, &len);
        
        if (client_sock < 0) continue;
        LOG_DEBUG("dist_tcp", "New TCP connection from %s:%d", 
                  inet_ntoa(client.sin_addr), ntohs(client.sin_port));
        close(client_sock);
    }

    close(sock);
    return NULL;
}

static void* udp_server_thread(void *arg) {
    distributor_t *dist = (distributor_t*)arg;
    LOG_INFO("dist_udp", "UDP server thread started on port %d", dist->udp_cfg.port);
    
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return NULL;

    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(dist->udp_cfg.port);
    addr.sin_addr.s_addr = INADDR_ANY;
    bind(sock, (struct sockaddr*)&addr, sizeof(addr));

    uint8_t buf[4096];
    while (dist->running) {
        struct sockaddr_in from;
        socklen_t len = sizeof(from);
        ssize_t n = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr*)&from, &len);
        if (n > 0) {
            LOG_DEBUG("dist_udp", "Received %zd bytes", n);
        }
    }

    close(sock);
    return NULL;
}

static void* mqtt_client_thread(void *arg) {
    distributor_t *dist = (distributor_t*)arg;
    LOG_INFO("dist_mqtt", "MQTT client thread started, broker: %s:%d", 
             dist->mqtt_cfg.broker_url, dist->mqtt_cfg.broker_port);
    
    while (dist->running) {
        sleep(1);
    }
    LOG_INFO("dist_mqtt", "MQTT client thread stopped");
    return NULL;
}

distributor_t* distributor_create(msg_queue_t *queue) {
    distributor_t *dist = calloc(1, sizeof(distributor_t));
    if (!dist) return NULL;
    dist->input_queue = queue;
    return dist;
}

int distributor_add_tcp(distributor_t *dist, const tcp_config_t *cfg) {
    if (!dist || !cfg) return -1;
    memcpy(&dist->tcp_cfg, cfg, sizeof(tcp_config_t));
    LOG_INFO("distributor", "TCP server configured on port %d", cfg->port);
    return 0;
}

int distributor_add_udp(distributor_t *dist, const udp_config_t *cfg) {
    if (!dist || !cfg) return -1;
    memcpy(&dist->udp_cfg, cfg, sizeof(udp_config_t));
    LOG_INFO("distributor", "UDP server configured on port %d", cfg->port);
    return 0;
}

int distributor_add_mqtt(distributor_t *dist, const mqtt_config_t *cfg) {
    if (!dist || !cfg) return -1;
    memcpy(&dist->mqtt_cfg, cfg, sizeof(mqtt_config_t));
    LOG_INFO("distributor", "MQTT configured: %s:%d", cfg->broker_url, cfg->broker_port);
    return 0;
}

int distributor_start(distributor_t *dist) {
    if (!dist) return -1;
    dist->running = true;
    
    int ret;
    ret = pthread_create(&dist->tcp_server, NULL, tcp_server_thread, dist);
    if (ret != 0) {
        LOG_ERROR("distributor", "Failed to create TCP thread: %s", strerror(ret));
    }
    
    ret = pthread_create(&dist->udp_server, NULL, udp_server_thread, dist);
    if (ret != 0) {
        LOG_ERROR("distributor", "Failed to create UDP thread: %s", strerror(ret));
    }
    
    ret = pthread_create(&dist->mqtt_client, NULL, mqtt_client_thread, dist);
    if (ret != 0) {
        LOG_ERROR("distributor", "Failed to create MQTT thread: %s", strerror(ret));
    }
    
    return 0;
}

int distributor_stop(distributor_t *dist) {
    if (!dist) return -1;
    dist->running = false;
    pthread_join(dist->tcp_server, NULL);
    pthread_join(dist->udp_server, NULL);
    pthread_join(dist->mqtt_client, NULL);
    return 0;
}

void distributor_destroy(distributor_t *dist) {
    if (dist) {
        free(dist);
    }
}
