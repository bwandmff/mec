/*
 * @file main.c
 * @brief MEC Server - Main Entry
 * @brief 智能交通多传感器接入处理与数据分发系统
 */

#include <signal.h>
#include <getopt.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <stdatomic.h>
#include <errno.h>
#include "common.h"
#include "config.h"
#include "message.h"
#include "sensor.h"
#include "processor.h"
#include "distributor.h"

static struct {
    msg_queue_t       *raw_queue;
    msg_queue_t       *process_queue;
    msg_queue_t       *distribute_queue;
    sensor_manager_t  *sensor_mgr;
    processor_t       *processor;
    distributor_t     *distributor;
    atomic_bool       running;
} g_ctx;

static volatile sig_atomic_t g_sig_received = 0;

static void signal_handler(int sig) {
    (void)sig;
    g_sig_received = 1;
}

static void print_usage(const char *prog) {
    printf("Usage: %s [options]\n", prog);
    printf("Options:\n");
    printf("  -c, --config <file>   Configuration file (default: config/mec_config.json)\n");
    printf("  -l, --log <level>    Log level: ERROR, WARN, INFO, DEBUG\n");
    printf("  -f, --log-file <file> Log file\n");
    printf("  -h, --help           Show this help\n");
    printf("\nExample:\n");
    printf("  %s -c config/mec_config.json -l INFO -f /var/log/mec/mec.log\n", prog);
}

static void load_default_config(
    sensor_config_t *sensors, int *sensor_count,
    processor_config_t *proc_cfg,
    tcp_config_t *tcp_cfg,
    udp_config_t *udp_cfg,
    mqtt_config_t *mqtt_cfg) {
    
    (void)sensors;
    (void)sensor_count;
    
    strcpy(proc_cfg->fusion_method, "kalman");
    proc_cfg->fusion_enabled = true;
    strcpy(proc_cfg->filter_method, "moving_average");
    proc_cfg->filter_enabled = true;
    proc_cfg->filter_window_size = 5;
    
    strcpy(tcp_cfg->bind_ip, "0.0.0.0");
    tcp_cfg->port = 9001;
    tcp_cfg->max_connections = 10;
    tcp_cfg->keepalive = true;
    
    strcpy(udp_cfg->bind_ip, "0.0.0.0");
    udp_cfg->port = 9002;
    udp_cfg->buffer_size = 4096;
    udp_cfg->multicast_enable = false;
    
    strcpy(mqtt_cfg->broker_url, "tcp://localhost");
    mqtt_cfg->broker_port = 1883;
    strcpy(mqtt_cfg->client_id, "mec-client");
    mqtt_cfg->qos = 1;
    mqtt_cfg->keepalive = 60;
    mqtt_cfg->tls_enable = false;
}

int main(int argc, char *argv[]) {
    const char *config_file = "config/mec_config.json";
    const char *log_level = "INFO";
    const char *log_file = NULL;

    static struct option long_options[] = {
        {"config",   required_argument, 0, 'c'},
        {"log",      required_argument, 0, 'l'},
        {"log-file", required_argument, 0, 'f'},
        {"help",     no_argument,       0, 'h'},
        {0, 0, 0, 0}
    };

    int opt;
    while ((opt = getopt_long(argc, argv, "c:l:f:h", long_options, NULL)) != -1) {
        switch (opt) {
            case 'c': config_file = optarg; break;
            case 'l': log_level = optarg; break;
            case 'f': log_file = optarg; break;
            case 'h': print_usage(argv[0]); return 0;
            default:  print_usage(argv[0]); return 1;
        }
    }

    /* Setup signal handler with sigaction (async-signal-safe) */
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;  /* No SA_RESTART, allow interruptible syscalls */
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    log_init(log_level, log_file);
    LOG_INFO("main", "=== MEC Server v%s starting ===", MEC_VERSION);
    LOG_INFO("main", "Config: %s", config_file);

    g_ctx.raw_queue = msg_queue_create(MAX_QUEUE_SIZE);
    g_ctx.process_queue = msg_queue_create(MAX_QUEUE_SIZE);
    g_ctx.distribute_queue = msg_queue_create(MAX_QUEUE_SIZE);

    if (!g_ctx.raw_queue || !g_ctx.process_queue || !g_ctx.distribute_queue) {
        LOG_ERROR("main", "Failed to create message queues");
        return 1;
    }

    sensor_config_t sensors[32];
    int sensor_count = 0;
    processor_config_t proc_cfg;
    tcp_config_t tcp_cfg;
    udp_config_t udp_cfg;
    mqtt_config_t mqtt_cfg;

    /* Load default config first */
    load_default_config(sensors, &sensor_count, &proc_cfg, &tcp_cfg, &udp_cfg, &mqtt_cfg);

    /* Try to load config from file */
    if (config_file && access(config_file, F_OK) == 0) {
        int ret = config_load(config_file, sensors, &sensor_count, 
                              &proc_cfg, &tcp_cfg, &udp_cfg, &mqtt_cfg);
        if (ret == 0) {
            LOG_INFO("main", "Config loaded from %s", config_file);
        } else {
            LOG_WARN("main", "Failed to load config, using defaults");
        }
    } else {
        LOG_INFO("main", "Using default config (no config file)");
    }

    g_ctx.sensor_mgr = sensor_manager_create(g_ctx.raw_queue);
    if (!g_ctx.sensor_mgr) {
        LOG_ERROR("main", "Failed to create sensor manager");
        return 1;
    }

    g_ctx.processor = processor_create(g_ctx.raw_queue, g_ctx.process_queue, &proc_cfg);
    if (!g_ctx.processor) {
        LOG_ERROR("main", "Failed to create processor");
        return 1;
    }

    g_ctx.distributor = distributor_create(g_ctx.distribute_queue);
    if (!g_ctx.distributor) {
        LOG_ERROR("main", "Failed to create distributor");
        return 1;
    }

    distributor_add_tcp(g_ctx.distributor, &tcp_cfg);
    distributor_add_udp(g_ctx.distributor, &udp_cfg);
    distributor_add_mqtt(g_ctx.distributor, &mqtt_cfg);

    LOG_INFO("main", "Starting modules...");

    int ret;
    ret = sensor_manager_start(g_ctx.sensor_mgr);
    if (ret != 0) {
        LOG_ERROR("main", "Failed to start sensor manager: %s", strerror(ret));
    }

    ret = processor_start(g_ctx.processor);
    if (ret != 0) {
        LOG_ERROR("main", "Failed to start processor: %s", strerror(ret));
    }

    ret = distributor_start(g_ctx.distributor);
    if (ret != 0) {
        LOG_ERROR("main", "Failed to start distributor: %s", strerror(ret));
    }

    atomic_store(&g_ctx.running, true);
    
    while (atomic_load(&g_ctx.running) && !g_sig_received) {
        sleep(1);
    }

    LOG_INFO("main", "Shutting down...");

    sensor_manager_stop(g_ctx.sensor_mgr);
    processor_stop(g_ctx.processor);
    distributor_stop(g_ctx.distributor);

    sensor_manager_destroy(g_ctx.sensor_mgr);
    processor_destroy(g_ctx.processor);
    distributor_destroy(g_ctx.distributor);

    msg_queue_destroy(g_ctx.raw_queue);
    msg_queue_destroy(g_ctx.process_queue);
    msg_queue_destroy(g_ctx.distribute_queue);

    LOG_INFO("main", "=== MEC Server stopped ===");

    return 0;
}
