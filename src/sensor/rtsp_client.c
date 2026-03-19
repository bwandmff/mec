/*
 * @file rtsp_client.c
 * @brief RTSP Client for camera access
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include "sensor.h"

/* RTSP Client */
typedef struct {
    int      sock;
    char     url[256];
    char     ip[32];
    int      port;
    char     auth[64];
    bool     running;
    pthread_t thread;
    msg_queue_t *queue;
} rtsp_client_t;

static int rtsp_parse_url(const char *url, char *ip, int *port) {
    /* rtsp://ip:port/path */
    if (sscanf(url, "rtsp://%[^:]:%d", ip, port) >= 1) {
        return 0;
    }
    return -1;
}

static int __attribute__((unused)) rtsp_send_request(rtsp_client_t *client, const char *cmd) {
    (void)client;
    if (send(client->sock, cmd, strlen(cmd), 0) < 0) {
        LOG_ERROR("rtsp", "Send failed", 0);
        return -1;
    }
    return 0;
}

static void* rtsp_thread(void *arg) {
    rtsp_client_t *client = (rtsp_client_t*)arg;
    char buffer[4096];

    LOG_INFO("rtsp", "RTSP thread started, connecting to %s:%d", client->ip, client->port);

    while (client->running) {
        ssize_t n = recv(client->sock, buffer, sizeof(buffer) - 1, 0);
        if (n > 0) {
            buffer[n] = '\0';
            LOG_DEBUG("rtsp", "Received %zd bytes", n);
            
            /* Push to queue */
            if (client->queue) {
                char *dup_str = malloc(n + 1);
                if (dup_str) {
                    memcpy(dup_str, buffer, n);
                    dup_str[n] = '\0';
                    msg_queue_push(client->queue, (uint8_t*)dup_str, n, 0);
                }
            }
        } else if (n < 0) {
            LOG_ERROR("rtsp", "Receive error", 0);
            break;
        }
    }

    LOG_INFO("rtsp", "RTSP thread stopped", 0);
    return NULL;
}

void* rtsp_client_create(const char *url, msg_queue_t *queue) {
    rtsp_client_t *client = calloc(1, sizeof(rtsp_client_t));
    if (!client) return NULL;

    strncpy(client->url, url, sizeof(client->url) - 1);
    client->queue = queue;

    /* Parse URL */
    if (rtsp_parse_url(url, client->ip, &client->port) != 0) {
        LOG_ERROR("rtsp", "Invalid RTSP URL: %s", url);
        free(client);
        return NULL;
    }

    if (client->port == 0) client->port = 554;

    /* Create socket */
    client->sock = socket(AF_INET, SOCK_STREAM, 0);
    if (client->sock < 0) {
        LOG_ERROR("rtsp", "Failed to create socket", 0);
        free(client);
        return NULL;
    }

    /* Connect */
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(client->port);
    inet_pton(AF_INET, client->ip, &addr.sin_addr);

    if (connect(client->sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        LOG_ERROR("rtsp", "Failed to connect to %s:%d", client->ip, client->port);
        close(client->sock);
        free(client);
        return NULL;
    }

    LOG_INFO("rtsp", "Connected to %s:%d", client->ip, client->port);
    return client;
}

int rtsp_client_start(void *handle) {
    rtsp_client_t *client = (rtsp_client_t*)handle;
    if (!client) return -1;

    client->running = true;
    pthread_create(&client->thread, NULL, rtsp_thread, client);
    return 0;
}

int rtsp_client_stop(void *handle) {
    rtsp_client_t *client = (rtsp_client_t*)handle;
    if (!client) return -1;

    client->running = false;
    pthread_join(client->thread, NULL);
    return 0;
}

void rtsp_client_destroy(void *handle) {
    rtsp_client_t *client = (rtsp_client_t*)handle;
    if (!client) return;

    rtsp_client_stop(handle);
    if (client->sock >= 0) close(client->sock);
    free(client);
}
