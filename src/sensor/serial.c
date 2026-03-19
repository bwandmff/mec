/*
 * @file can_parser.c
 * @brief CAN Bus / Serial parser for radar
 */

#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include "sensor.h"

/* CAN/Serial Client */
typedef struct {
    int      fd;
    char     device[64];
    int      baudrate;
    bool     running;
    pthread_t thread;
    msg_queue_t *queue;
} serial_client_t;

static int serial_open(const char *device, int baudrate) {
    int fd = open(device, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        LOG_ERROR("serial", "Failed to open %s: %s", device, strerror(errno));
        return -1;
    }

    /* Configure serial */
    struct termios tty = {0};
    if (tcgetattr(fd, &tty) != 0) {
        LOG_ERROR("serial", "tcgetattr failed", 0);
        close(fd);
        return -1;
    }

    /* Set baudrate */
    speed_t speed;
    switch (baudrate) {
        case 9600:  speed = B9600; break;
        case 19200: speed = B19200; break;
        case 38400: speed = B38400; break;
        case 57600: speed = B57600; break;
        case 115200: speed = B115200; break;
        default:    speed = B115200; break;
    }

    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    /* 8N1, no flow control */
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_iflag &= ~IGNBRK;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 5;

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    //tty.c_cflag &= ~CRTSCTS;  /* Not available on all platforms */

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        LOG_ERROR("serial", "tcsetattr failed", 0);
        close(fd);
        return -1;
    }

    tcflush(fd, TCIOFLUSH);

    LOG_INFO("serial", "Serial port %s opened at %d baud", device, baudrate);
    return fd;
}

static void* serial_thread(void *arg) {
    serial_client_t *client = (serial_client_t*)arg;
    uint8_t buffer[4096];
    int buffer_pos = 0;

    LOG_INFO("serial", "Serial thread started on %s", client->device);

    while (client->running) {
        ssize_t n = read(client->fd, buffer + buffer_pos, sizeof(buffer) - buffer_pos);
        if (n > 0) {
            buffer_pos += n;

            /* Process complete frames */
            while (buffer_pos >= 8) {  /* CAN frame minimum */
                /* Look for frame start */
                int frame_start = -1;
                for (int i = 0; i < buffer_pos - 7; i++) {
                    if (buffer[i] == 0xAA && buffer[i+1] == 0x55) {
                        frame_start = i;
                        break;
                    }
                }

                if (frame_start >= 0) {
                    int frame_len = 8 + buffer[frame_start + 2];
                    if (frame_start + frame_len <= buffer_pos) {
                        /* Push to queue */
                        if (client->queue) {
                            msg_queue_push(client->queue, buffer + frame_start, frame_len, 0);
                        }
                        memmove(buffer, buffer + frame_start + frame_len, buffer_pos - frame_start - frame_len);
                        buffer_pos -= frame_start + frame_len;
                    } else {
                        break;
                    }
                } else {
                    /* No frame found, keep last bytes */
                    if (buffer_pos > 16) {
                        memmove(buffer, buffer + buffer_pos - 16, 16);
                        buffer_pos = 16;
                    }
                }
            }
        } else if (n < 0 && errno != EAGAIN) {
            LOG_ERROR("serial", "Read error: %s", strerror(errno));
            break;
        }
        usleep(10000);  /* 10ms */
    }

    LOG_INFO("serial", "Serial thread stopped", 0);
    return NULL;
}

void* serial_client_create(const char *device, int baudrate, msg_queue_t *queue) {
    serial_client_t *client = calloc(1, sizeof(serial_client_t));
    if (!client) return NULL;

    strncpy(client->device, device, sizeof(client->device) - 1);
    client->baudrate = baudrate;
    client->queue = queue;

    client->fd = serial_open(device, baudrate);
    if (client->fd < 0) {
        free(client);
        return NULL;
    }

    return client;
}

int serial_client_start(void *handle) {
    serial_client_t *client = (serial_client_t*)handle;
    if (!client) return -1;

    client->running = true;
    pthread_create(&client->thread, NULL, serial_thread, client);
    return 0;
}

int serial_client_stop(void *handle) {
    serial_client_t *client = (serial_client_t*)handle;
    if (!client) return -1;

    client->running = false;
    if (client->thread) pthread_join(client->thread, NULL);
    return 0;
}

void serial_client_destroy(void *handle) {
    serial_client_t *client = (serial_client_t*)handle;
    if (!client) return;

    serial_client_stop(handle);
    if (client->fd >= 0) close(client->fd);
    free(client);
}
