/*
 * @file processor.c
 * @brief Data processor implementation
 */

#include "processor.h"
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

static void* processor_thread(void *arg) {
    processor_t *proc = (processor_t*)arg;
    LOG_INFO("processor", "Processor thread started");

    while (proc->running) {
        message_t *msg = msg_queue_pop(proc->input_queue, 1000);
        if (!msg) continue;

        /* TODO: Parse, Fusion, Filter */
        /* TODO: Push to output queue */

        free(msg->data);
        free(msg);
    }

    LOG_INFO("processor", "Processor thread stopped");
    return NULL;
}

processor_t* processor_create(msg_queue_t *input, msg_queue_t *output, const processor_config_t *config) {
    processor_t *proc = calloc(1, sizeof(processor_t));
    if (!proc) return NULL;
    proc->input_queue = input;
    proc->output_queue = output;
    proc->running = false;
    proc->started = false;
    if (config) memcpy(&proc->config, config, sizeof(processor_config_t));
    return proc;
}

int processor_start(processor_t *proc) {
    if (!proc) return -1;
    if (proc->started) return 0;
    
    proc->running = true;
    int ret = pthread_create(&proc->thread, NULL, processor_thread, proc);
    if (ret != 0) {
        LOG_ERROR("processor", "Failed to create thread: %s", strerror(ret));
        proc->running = false;
        return -1;
    }
    proc->started = true;
    return 0;
}

int processor_stop(processor_t *proc) {
    if (!proc) return -1;
    if (!proc->started) return 0;
    
    proc->running = false;
    pthread_join(proc->thread, NULL);
    proc->started = false;
    return 0;
}

void processor_destroy(processor_t *proc) {
    if (proc) free(proc);
}
