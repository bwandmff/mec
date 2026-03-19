/*
 * @file common.c
 * @brief Common utilities implementation
 */

#include "common.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <pthread.h>

static FILE *log_fp = NULL;
static int log_level = LOG_LEVEL_INFO;
static pthread_mutex_t log_mutex = PTHREAD_MUTEX_INITIALIZER;

void log_init(const char *level, const char *file) {
    if (file) {
        log_fp = fopen(file, "a");
        if (!log_fp) {
            fprintf(stderr, "Failed to open log file: %s\n", file);
        }
    } else {
        log_fp = stdout;
    }

    if (strcmp(level, "ERROR") == 0) log_level = LOG_LEVEL_ERROR;
    else if (strcmp(level, "WARN") == 0)  log_level = LOG_LEVEL_WARN;
    else if (strcmp(level, "INFO") == 0)  log_level = LOG_LEVEL_INFO;
    else if (strcmp(level, "DEBUG") == 0) log_level = LOG_LEVEL_DEBUG;
}

void log_message(int level, const char *tag, const char *fmt, ...) {
    if (level > log_level) return;

    const char *level_str[] = {"ERROR", "WARN", "INFO", "DEBUG"};
    
    time_t now = time(NULL);
    struct tm *tm_info = localtime(&now);
    char time_buf[32];
    strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", tm_info);

    pthread_mutex_lock(&log_mutex);
    
    if (log_fp) {
        fprintf(log_fp, "[%s] [%s] [%s] ", time_buf, level_str[level], tag);
        va_list args;
        va_start(args, fmt);
        vfprintf(log_fp, fmt, args);
        va_end(args);
        fprintf(log_fp, "\n");
        fflush(log_fp);
    }

    pthread_mutex_unlock(&log_mutex);
}
