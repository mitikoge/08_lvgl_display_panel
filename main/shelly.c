#include "shelly.h"

#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/ip4_addr.h"

#include "storage.h"

static const char *TAG = "shelly";

typedef struct {
    const char *name;
    char ip[16];
} shelly_device_config_t;

// Inserisci qui gli IP reali degli Shelly dimmer.
static shelly_device_config_t SHELLY_DIMMERS[] = {
    {.name = "Sala", .ip = "192.168.1.108"},
    {.name = "Camera", .ip = ""},
};

// Inserisci qui gli IP reali degli Shelly 1PM Mini.
static shelly_device_config_t SHELLY_SWITCHES[] = {
    {.name = "Disimpegno", .ip = ""},
    {.name = "Ingresso", .ip = ""},
    {.name = "Aplick", .ip = ""},
};

// Inserisci qui gli IP reali degli Shelly tapparella.
static shelly_device_config_t SHELLY_COVERS[] = {
    {.name = "Tapparella Sala", .ip = ""},
    {.name = "Tapparella Camera", .ip = ""},
    {.name = "Tapparella Open-space", .ip = ""},
    {.name = "Tapparella Bagno", .ip = ""},
    {.name = "Tapparella Cucina", .ip = ""},
};

#define SHELLY_ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))
#define SHELLY_ONLINE_POLL_INTERVAL_MS 5000ULL
#define SHELLY_OFFLINE_RETRY_INTERVAL_MS 30000ULL

enum {
    SHELLY_DEVICE_COUNT = SHELLY_ARRAY_SIZE(SHELLY_DIMMERS) +
                          SHELLY_ARRAY_SIZE(SHELLY_SWITCHES) +
                          SHELLY_ARRAY_SIZE(SHELLY_COVERS),
};

static shelly_dimmer_status_t dimmer_status[sizeof(SHELLY_DIMMERS) / sizeof(SHELLY_DIMMERS[0])];
static shelly_switch_status_t switch_status[sizeof(SHELLY_SWITCHES) / sizeof(SHELLY_SWITCHES[0])];
static shelly_cover_status_t cover_status[sizeof(SHELLY_COVERS) / sizeof(SHELLY_COVERS[0])];
static char shelly_url[160];
static size_t next_device_poll;
static uint64_t device_next_poll_ms[SHELLY_DEVICE_COUNT];

typedef struct {
    char *data;
    size_t size;
    size_t length;
} shelly_http_response_t;

static esp_err_t shelly_http_event_handler(esp_http_client_event_t *event)
{
    shelly_http_response_t *response = event->user_data;
    if (event->event_id != HTTP_EVENT_ON_DATA || response == NULL || event->data == NULL) {
        return ESP_OK;
    }

    size_t available = response->size - response->length - 1;
    size_t copy_length = (size_t)event->data_len < available ? (size_t)event->data_len : available;
    if (copy_length > 0) {
        memcpy(response->data + response->length, event->data, copy_length);
        response->length += copy_length;
        response->data[response->length] = '\0';
    }
    return ESP_OK;
}

static shelly_device_config_t *shelly_config_at(shelly_device_type_t type, size_t index)
{
    if (type == SHELLY_DEVICE_DIMMER && index < sizeof(SHELLY_DIMMERS) / sizeof(SHELLY_DIMMERS[0])) {
        return &SHELLY_DIMMERS[index];
    }
    if (type == SHELLY_DEVICE_SWITCH && index < sizeof(SHELLY_SWITCHES) / sizeof(SHELLY_SWITCHES[0])) {
        return &SHELLY_SWITCHES[index];
    }
    if (type == SHELLY_DEVICE_COVER && index < sizeof(SHELLY_COVERS) / sizeof(SHELLY_COVERS[0])) {
        return &SHELLY_COVERS[index];
    }
    return NULL;
}

static void shelly_config_key(shelly_device_type_t type, size_t index, char key[8])
{
    char prefix = type == SHELLY_DEVICE_DIMMER ? 'd' :
                  type == SHELLY_DEVICE_SWITCH ? 's' : 'c';
    snprintf(key, 8, "sh%c%u", prefix, (unsigned)index);
}

static void shelly_load_saved_ips(void)
{
    for (int type = SHELLY_DEVICE_DIMMER; type <= SHELLY_DEVICE_COVER; type++) {
        for (size_t i = 0; i < shelly_config_count((shelly_device_type_t)type); i++) {
            shelly_device_config_t *config = shelly_config_at((shelly_device_type_t)type, i);
            char key[8];
            shelly_config_key((shelly_device_type_t)type, i, key);
            storage_load_string(key, config->ip, sizeof(config->ip));
        }
    }
}

void shelly_init(void)
{
    shelly_load_saved_ips();

    for (size_t i = 0; i < shelly_dimmer_count(); i++) {
        dimmer_status[i].name = SHELLY_DIMMERS[i].name;
        dimmer_status[i].ip = SHELLY_DIMMERS[i].ip;
        dimmer_status[i].configured = SHELLY_DIMMERS[i].ip[0] != '\0';
        dimmer_status[i].on = false;
        dimmer_status[i].brightness = 70;
    }

    for (size_t i = 0; i < shelly_cover_count(); i++) {
        cover_status[i].name = SHELLY_COVERS[i].name;
        cover_status[i].ip = SHELLY_COVERS[i].ip;
        cover_status[i].configured = SHELLY_COVERS[i].ip[0] != '\0';
        cover_status[i].state = SHELLY_COVER_UNKNOWN;
        cover_status[i].position_valid = false;
        cover_status[i].position = 0;
    }

    for (size_t i = 0; i < shelly_switch_count(); i++) {
        switch_status[i].name = SHELLY_SWITCHES[i].name;
        switch_status[i].ip = SHELLY_SWITCHES[i].ip;
        switch_status[i].configured = SHELLY_SWITCHES[i].ip[0] != '\0';
        switch_status[i].on = false;
    }

    ESP_LOGI(TAG, "Shelly module ready: %u dimmer, %u switch, %u cover",
             (unsigned)shelly_dimmer_count(),
             (unsigned)shelly_switch_count(),
             (unsigned)(sizeof(SHELLY_COVERS) / sizeof(SHELLY_COVERS[0])));
}

static cJSON *shelly_http_get_json(const char *url)
{
    char body[512] = {0};
    shelly_http_response_t response = {
        .data = body,
        .size = sizeof(body),
    };

    esp_http_client_config_t config = {
        .url = url,
        .timeout_ms = 900,
        .event_handler = shelly_http_event_handler,
        .user_data = &response,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) {
        return NULL;
    }

    esp_err_t err = esp_http_client_perform(client);
    int status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (err != ESP_OK || status_code < 200 || status_code >= 300) {
        ESP_LOGW(TAG, "Status request failed: %s (%d) %s",
                 esp_err_to_name(err), status_code, url);
        return NULL;
    }

    cJSON *root = cJSON_Parse(body);
    if (root == NULL) {
        ESP_LOGW(TAG, "Invalid status JSON from %s", url);
    }
    return root;
}

static bool shelly_dimmer_read_status(size_t index)
{
    shelly_dimmer_status_t *dimmer = &dimmer_status[index];
    char url[96];
    snprintf(url, sizeof(url), "http://%s/rpc/Light.GetStatus?id=0", dimmer->ip);

    cJSON *root = shelly_http_get_json(url);
    if (root == NULL) {
        return false;
    }

    const cJSON *output = cJSON_GetObjectItemCaseSensitive(root, "output");
    const cJSON *brightness = cJSON_GetObjectItemCaseSensitive(root, "brightness");
    if (cJSON_IsBool(output)) {
        dimmer->on = cJSON_IsTrue(output);
    }
    if (cJSON_IsNumber(brightness)) {
        int value = brightness->valueint;
        dimmer->brightness = value < 1 ? 1 : (value > 100 ? 100 : value);
    }
    cJSON_Delete(root);

    ESP_LOGI(TAG, "Dimmer %u feedback: %s, %d%%",
             (unsigned)index, dimmer->on ? "ON" : "OFF", dimmer->brightness);
    return true;
}

static bool shelly_switch_read_status(size_t index)
{
    shelly_switch_status_t *sw = &switch_status[index];
    char url[96];
    snprintf(url, sizeof(url), "http://%s/rpc/Switch.GetStatus?id=0", sw->ip);

    cJSON *root = shelly_http_get_json(url);
    if (root == NULL) {
        return false;
    }

    const cJSON *output = cJSON_GetObjectItemCaseSensitive(root, "output");
    if (cJSON_IsBool(output)) {
        sw->on = cJSON_IsTrue(output);
    }
    cJSON_Delete(root);
    ESP_LOGI(TAG, "Switch %u feedback: %s", (unsigned)index, sw->on ? "ON" : "OFF");
    return true;
}

static bool shelly_cover_read_status(size_t index)
{
    shelly_cover_status_t *cover = &cover_status[index];
    char url[96];
    snprintf(url, sizeof(url), "http://%s/rpc/Cover.GetStatus?id=0", cover->ip);

    cJSON *root = shelly_http_get_json(url);
    if (root == NULL) {
        return false;
    }

    const cJSON *state = cJSON_GetObjectItemCaseSensitive(root, "state");
    const cJSON *position = cJSON_GetObjectItemCaseSensitive(root, "current_pos");
    if (cJSON_IsString(state)) {
        if (strcmp(state->valuestring, "opening") == 0) {
            cover->state = SHELLY_COVER_OPENING;
        } else if (strcmp(state->valuestring, "closing") == 0) {
            cover->state = SHELLY_COVER_CLOSING;
        } else if (strcmp(state->valuestring, "stopped") == 0) {
            cover->state = SHELLY_COVER_STOPPED;
        } else {
            cover->state = SHELLY_COVER_UNKNOWN;
        }
    }
    cover->position_valid = cJSON_IsNumber(position);
    if (cover->position_valid) {
        int value = position->valueint;
        cover->position = value < 0 ? 0 : (value > 100 ? 100 : value);
    }
    cJSON_Delete(root);

    ESP_LOGI(TAG, "Cover %u feedback: %s%s%d%s", (unsigned)index,
             shelly_cover_state_text(cover->state),
             cover->position_valid ? " " : "",
             cover->position_valid ? cover->position : 0,
             cover->position_valid ? "%" : "");
    return true;
}

void shelly_update(void)
{
    size_t dimmer_count = shelly_dimmer_count();
    size_t switch_count = shelly_switch_count();
    size_t cover_count = shelly_cover_count();
    size_t total = dimmer_count + switch_count + cover_count;
    uint64_t now_ms = (uint64_t)esp_timer_get_time() / 1000ULL;

    for (size_t attempt = 0; attempt < total; attempt++) {
        size_t slot = next_device_poll % total;
        next_device_poll = (slot + 1) % total;
        bool configured = false;
        bool success = false;

        if (slot < dimmer_count && dimmer_status[slot].configured) {
            configured = true;
            if (now_ms >= device_next_poll_ms[slot]) {
                success = shelly_dimmer_read_status(slot);
            }
        }
        if (slot >= dimmer_count && slot < dimmer_count + switch_count) {
            size_t index = slot - dimmer_count;
            if (switch_status[index].configured) {
                configured = true;
                if (now_ms >= device_next_poll_ms[slot]) {
                    success = shelly_switch_read_status(index);
                }
            }
        }
        if (slot >= dimmer_count + switch_count) {
            size_t index = slot - dimmer_count - switch_count;
            if (cover_status[index].configured) {
                configured = true;
                if (now_ms >= device_next_poll_ms[slot]) {
                    success = shelly_cover_read_status(index);
                }
            }
        }

        if (!configured || now_ms < device_next_poll_ms[slot]) {
            continue;
        }

        device_next_poll_ms[slot] = now_ms +
            (success ? SHELLY_ONLINE_POLL_INTERVAL_MS
                     : SHELLY_OFFLINE_RETRY_INTERVAL_MS);
        break;
    }
}

size_t shelly_dimmer_count(void)
{
    return sizeof(SHELLY_DIMMERS) / sizeof(SHELLY_DIMMERS[0]);
}

const shelly_dimmer_status_t *shelly_dimmer_at(size_t index)
{
    if (index >= shelly_dimmer_count()) {
        return NULL;
    }

    return &dimmer_status[index];
}

size_t shelly_cover_count(void)
{
    return sizeof(SHELLY_COVERS) / sizeof(SHELLY_COVERS[0]);
}

const shelly_cover_status_t *shelly_cover_at(size_t index)
{
    if (index >= shelly_cover_count()) {
        return NULL;
    }

    return &cover_status[index];
}

const char *shelly_cover_state_text(shelly_cover_state_t state)
{
    if (state == SHELLY_COVER_OPENING) {
        return "Apre";
    }
    if (state == SHELLY_COVER_CLOSING) {
        return "Chiude";
    }
    if (state == SHELLY_COVER_STOPPED) {
        return "Ferma";
    }
    return "Stato --";
}

size_t shelly_switch_count(void)
{
    return sizeof(SHELLY_SWITCHES) / sizeof(SHELLY_SWITCHES[0]);
}

const shelly_switch_status_t *shelly_switch_at(size_t index)
{
    if (index >= shelly_switch_count()) {
        return NULL;
    }

    return &switch_status[index];
}

static bool shelly_dimmer_send(size_t index)
{
    shelly_dimmer_status_t *dimmer = &dimmer_status[index];
    if (!dimmer->configured) {
        ESP_LOGW(TAG, "Dimmer %u not configured", (unsigned)index);
        return false;
    }

    if (dimmer->on) {
        snprintf(shelly_url, sizeof(shelly_url), "http://%s/rpc/Light.Set?id=0&on=true&brightness=%d",
                 dimmer->ip, dimmer->brightness);
    } else {
        snprintf(shelly_url, sizeof(shelly_url), "http://%s/rpc/Light.Set?id=0&on=false", dimmer->ip);
    }

    esp_http_client_config_t config = {
        .url = shelly_url,
        .timeout_ms = 1800,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) {
        return false;
    }

    esp_err_t err = esp_http_client_perform(client);
    int status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    ESP_LOGI(TAG, "Dimmer %u request %s -> %s (%d)",
             (unsigned)index, shelly_url, esp_err_to_name(err), status_code);
    bool ok = err == ESP_OK && status_code >= 200 && status_code < 300;

    /* Un Dimmer Gen3 non calibrato rifiuta il parametro brightness, ma puo
     * comunque accendere l'uscita. Dopo la calibrazione il primo comando
     * riesce e questo tentativo aggiuntivo non viene eseguito. */
    if (!ok && dimmer->on) {
        snprintf(shelly_url, sizeof(shelly_url),
                 "http://%s/rpc/Light.Set?id=0&on=true", dimmer->ip);

        config.url = shelly_url;
        client = esp_http_client_init(&config);
        if (client == NULL) {
            return false;
        }

        err = esp_http_client_perform(client);
        status_code = esp_http_client_get_status_code(client);
        esp_http_client_cleanup(client);

        ESP_LOGI(TAG, "Dimmer %u uncalibrated fallback %s -> %s (%d)",
                 (unsigned)index, shelly_url, esp_err_to_name(err), status_code);
        ok = err == ESP_OK && status_code >= 200 && status_code < 300;
    }

    return ok;
}

bool shelly_dimmer_control(size_t index, const char *command)
{
    if (index >= shelly_dimmer_count() || command == NULL) {
        return false;
    }

    shelly_dimmer_status_t *dimmer = &dimmer_status[index];
    if (strcmp(command, "toggle") == 0) {
        dimmer->on = !dimmer->on;
    } else if (strcmp(command, "up") == 0) {
        dimmer->brightness += 10;
        if (dimmer->brightness > 100) {
            dimmer->brightness = 100;
        }
        dimmer->on = true;
    } else if (strcmp(command, "down") == 0) {
        dimmer->brightness -= 10;
        if (dimmer->brightness < 1) {
            dimmer->brightness = 1;
        }
        dimmer->on = true;
    } else {
        return false;
    }

    return shelly_dimmer_send(index);
}

bool shelly_dimmer_set_brightness(size_t index, int brightness)
{
    if (index >= shelly_dimmer_count()) {
        return false;
    }

    if (brightness < 1) {
        brightness = 1;
    } else if (brightness > 100) {
        brightness = 100;
    }

    shelly_dimmer_status_t *dimmer = &dimmer_status[index];
    dimmer->brightness = brightness;
    dimmer->on = true;

    return shelly_dimmer_send(index);
}

bool shelly_switch_toggle(size_t index)
{
    if (index >= shelly_switch_count()) {
        return false;
    }

    shelly_switch_status_t *sw = &switch_status[index];
    if (!sw->configured) {
        ESP_LOGW(TAG, "Switch %u not configured", (unsigned)index);
        return false;
    }

    sw->on = !sw->on;
    snprintf(shelly_url, sizeof(shelly_url), "http://%s/rpc/Switch.Set?id=0&on=%s",
             sw->ip, sw->on ? "true" : "false");

    esp_http_client_config_t config = {
        .url = shelly_url,
        .timeout_ms = 1800,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) {
        return false;
    }

    esp_err_t err = esp_http_client_perform(client);
    int status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    ESP_LOGI(TAG, "Switch %u request %s -> %s (%d)",
             (unsigned)index, shelly_url, esp_err_to_name(err), status_code);
    return err == ESP_OK && status_code >= 200 && status_code < 300;
}

bool shelly_cover_control(size_t index, const char *command)
{
    if (index >= shelly_cover_count() || command == NULL) {
        return false;
    }

    shelly_cover_status_t *cover = &cover_status[index];
    if (!cover->configured) {
        ESP_LOGW(TAG, "Cover %u not configured", (unsigned)index);
        return false;
    }

    const char *rpc_method = NULL;
    if (strcmp(command, "open") == 0) {
        rpc_method = "Cover.Open";
    } else if (strcmp(command, "stop") == 0) {
        rpc_method = "Cover.Stop";
    } else if (strcmp(command, "close") == 0) {
        rpc_method = "Cover.Close";
    } else {
        return false;
    }

    snprintf(shelly_url, sizeof(shelly_url), "http://%s/rpc/%s?id=0", cover->ip, rpc_method);

    esp_http_client_config_t config = {
        .url = shelly_url,
        .timeout_ms = 1800,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) {
        return false;
    }

    esp_err_t err = esp_http_client_perform(client);
    int status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    ESP_LOGI(TAG, "Cover %u request %s -> %s (%d)",
             (unsigned)index, shelly_url, esp_err_to_name(err), status_code);
    bool ok = err == ESP_OK && status_code >= 200 && status_code < 300;
    if (ok) {
        cover->state = strcmp(command, "open") == 0 ? SHELLY_COVER_OPENING :
                       strcmp(command, "close") == 0 ? SHELLY_COVER_CLOSING :
                       SHELLY_COVER_STOPPED;
    }
    return ok;
}

size_t shelly_config_count(shelly_device_type_t type)
{
    if (type == SHELLY_DEVICE_DIMMER) {
        return sizeof(SHELLY_DIMMERS) / sizeof(SHELLY_DIMMERS[0]);
    }
    if (type == SHELLY_DEVICE_SWITCH) {
        return sizeof(SHELLY_SWITCHES) / sizeof(SHELLY_SWITCHES[0]);
    }
    if (type == SHELLY_DEVICE_COVER) {
        return sizeof(SHELLY_COVERS) / sizeof(SHELLY_COVERS[0]);
    }
    return 0;
}

const char *shelly_config_name(shelly_device_type_t type, size_t index)
{
    shelly_device_config_t *config = shelly_config_at(type, index);
    return config != NULL ? config->name : "";
}

const char *shelly_config_ip(shelly_device_type_t type, size_t index)
{
    shelly_device_config_t *config = shelly_config_at(type, index);
    return config != NULL ? config->ip : "";
}

bool shelly_config_set_ip(shelly_device_type_t type, size_t index, const char *ip)
{
    shelly_device_config_t *config = shelly_config_at(type, index);
    if (config == NULL || ip == NULL) {
        return false;
    }

    if (ip[0] != '\0') {
        ip4_addr_t address;
        if (!ip4addr_aton(ip, &address)) {
            ESP_LOGW(TAG, "Invalid Shelly IP: %s", ip);
            return false;
        }
    }

    snprintf(config->ip, sizeof(config->ip), "%s", ip);
    memset(device_next_poll_ms, 0, sizeof(device_next_poll_ms));
    next_device_poll = 0;

    if (type == SHELLY_DEVICE_DIMMER) {
        dimmer_status[index].ip = config->ip;
        dimmer_status[index].configured = config->ip[0] != '\0';
    } else if (type == SHELLY_DEVICE_SWITCH) {
        switch_status[index].ip = config->ip;
        switch_status[index].configured = config->ip[0] != '\0';
    } else {
        cover_status[index].ip = config->ip;
        cover_status[index].configured = config->ip[0] != '\0';
    }

    char key[8];
    shelly_config_key(type, index, key);
    bool saved = storage_save_string(key, config->ip);
    ESP_LOGI(TAG, "Shelly config %s -> %s%s",
             config->name,
             config->ip[0] != '\0' ? config->ip : "not configured",
             saved ? "" : " (save failed)");
    return saved;
}
