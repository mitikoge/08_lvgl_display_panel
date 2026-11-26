#pragma once

#include <stdbool.h>

typedef struct {
    bool wifi_ready;
    bool ap_active;
    bool sta_connected;
    bool internet_connected;
    bool web_active;
    char ap_ssid[32];
    char sta_ssid[32];
    char ip[16];
    char status[48];
} wifi_web_status_t;

void wifi_web_init(void);
const wifi_web_status_t *wifi_web_get_status(void);
const char *wifi_web_get_ssid(void);
const char *wifi_web_get_password(void);
bool wifi_web_set_credentials(const char *ssid, const char *password);
