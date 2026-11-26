#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the embedded MQTT broker service.
 *
 * The service listens for Wi-Fi/IP events. It starts the broker only after
 * the station has an IPv4 address, stops it when the station disconnects and
 * retries automatically after startup/listener failures.
 */
esp_err_t mqtt_broker_service_init(void);

#ifdef __cplusplus
}
#endif

