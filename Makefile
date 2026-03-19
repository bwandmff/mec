# Makefile for MEC System

CC = gcc
CFLAGS = -Wall -Wextra -Wpedantic -std=gnu99 -O2 -g -D_POSIX_C_SOURCE=199309L
LDFLAGS = -lpthread -lm

# Directories
SRC_DIR = src
INC_DIR = include
BUILD_DIR = build
BIN_DIR = bin
PAHO_DIR = ext/paho.mqtt.c
PAHO_LIB = $(PAHO_DIR)/build/src

# Source files
COMMON_SRC = $(SRC_DIR)/common/log.c $(SRC_DIR)/common/message.c $(SRC_DIR)/common/config.c
SENSOR_SRC = $(SRC_DIR)/sensor/sensor_manager.c $(SRC_DIR)/sensor/rtsp_client.c $(SRC_DIR)/sensor/serial.c
PROCESSOR_SRC = $(SRC_DIR)/processor/processor.c $(SRC_DIR)/processor/parser.c $(SRC_DIR)/processor/fusion.c
DISTRIBUTOR_SRC = $(SRC_DIR)/distributor/distributor.c $(SRC_DIR)/distributor/mqtt_client.c
MAIN_SRC = $(SRC_DIR)/main.c

SRC = $(COMMON_SRC) $(SENSOR_SRC) $(PROCESSOR_SRC) $(DISTRIBUTOR_SRC) $(MAIN_SRC)

# Objects
OBJ = $(SRC:$(SRC_DIR)/%.c=$(BUILD_DIR)/%.o)

# Target
TARGET = $(BIN_DIR)/mec-server

# Paho MQTT library
PAHO_INCLUDE = -I$(PAHO_DIR)/src
PAHO_LIB_PATH = -L$(PAHO_LIB)
PAHO_LIBS = -lpaho-mqtt3c

.PHONY: all clean dirs install uninstall paho

all: paho dirs $(TARGET)

paho:
	@echo "Paho MQTT library already built"

$(TARGET): $(OBJ)
	@echo "Linking $@..."
	$(CC) $(OBJ) $(PAHO_LIB_PATH) $(LDFLAGS) $(PAHO_LIBS) -o $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c
	@echo "Compiling $<..."
	$(CC) $(CFLAGS) $(PAHO_INCLUDE) -I$(INC_DIR) -c $< -o $@

clean:
	rm -rf $(BUILD_DIR) $(BIN_DIR)

install:
	install -m 755 $(TARGET) /usr/local/bin/
	install -d /var/log/mec
	install -m 644 config/mec_config.json /etc/mec/

uninstall:
	rm -f /usr/local/bin/mec-server
	rm -rf /var/log/mec

.DEFAULT_GOAL := all
