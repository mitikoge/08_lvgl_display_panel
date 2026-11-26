#pragma once

#include <stdbool.h>

typedef struct mqtt_broker_core mqtt_broker_core_t;

mqtt_broker_core_t *mqtt_broker_core_start(void);
void mqtt_broker_core_poll(mqtt_broker_core_t *broker, int timeout_ms);
bool mqtt_broker_core_restart_required(const mqtt_broker_core_t *broker);
void mqtt_broker_core_stop(mqtt_broker_core_t *broker);

