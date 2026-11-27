#include "wifi_web.h"

#include <stdio.h>
#include <stdarg.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/ip4_addr.h"

#include "climate.h"
#include "rtc_time.h"
#include "shelly.h"
#include "sonoff_zigbee.h"
#include "storage.h"
#include "trv_schedule.h"
#include "ui.h"

static const char *TAG = "wifi_web";
static char sta_ssid[33] = "MERCUSYS";
static char sta_password[65] = "1234567890123";
#define WIFI_WEB_ENABLE_RUNTIME 1
#define WIFI_WEB_MAX_RETRY 8
#define WIFI_WEB_INTERNET_CHECK_URL "http://connectivitycheck.gstatic.com/generate_204"
#define WIFI_WEB_INTERNET_CHECK_INTERVAL_MS 60000
#define WIFI_WEB_INTERNET_RETRY_INTERVAL_MS 60000

static wifi_web_status_t status = {
    .status = "Non avviato",
};
static httpd_handle_t server;
static esp_netif_t *sta_netif;
static int retry_count;
static char api_body[6144];
static char query_buf[160];

static void start_webserver(void);
static esp_err_t api_status_get_handler(httpd_req_t *req);
static esp_err_t api_shelly_status_get_handler(httpd_req_t *req);
static esp_err_t api_trv_status_get_handler(httpd_req_t *req);
static bool query_get_int(const char *query, const char *key, int *value);
static bool query_get_text(const char *query, const char *key,
                           char *value, size_t value_size);

static bool api_append(size_t *length, const char *format, ...)
{
    if (length == NULL || *length >= sizeof(api_body)) {
        return false;
    }
    va_list args;
    va_start(args, format);
    int written = vsnprintf(api_body + *length, sizeof(api_body) - *length,
                            format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= sizeof(api_body) - *length) {
        api_body[sizeof(api_body) - 1] = '\0';
        *length = sizeof(api_body);
        return false;
    }
    *length += (size_t)written;
    return true;
}

static bool api_append_json_string(size_t *length, const char *value)
{
    if (!api_append(length, "\"")) return false;
    const unsigned char *cursor = (const unsigned char *)(value != NULL ? value : "");
    while (*cursor != '\0') {
        if (*cursor == '"' || *cursor == '\\') {
            if (!api_append(length, "\\%c", *cursor)) return false;
        } else if (*cursor < 0x20) {
            if (!api_append(length, "\\u%04x", *cursor)) return false;
        } else {
            if (!api_append(length, "%c", *cursor)) return false;
        }
        cursor++;
    }
    return api_append(length, "\"");
}

static void wifi_internet_check_task(void *arg)
{
    (void)arg;

    while (true) {
        if (!status.sta_connected) {
            status.internet_connected = false;
            vTaskDelay(pdMS_TO_TICKS(WIFI_WEB_INTERNET_RETRY_INTERVAL_MS));
            continue;
        }

        const esp_http_client_config_t config = {
            .url = WIFI_WEB_INTERNET_CHECK_URL,
            .method = HTTP_METHOD_GET,
            .timeout_ms = 3000,
            .disable_auto_redirect = true,
        };
        esp_http_client_handle_t client = esp_http_client_init(&config);
        esp_err_t err = client != NULL ? esp_http_client_perform(client) : ESP_ERR_NO_MEM;
        int status_code = client != NULL ? esp_http_client_get_status_code(client) : 0;
        if (client != NULL) {
            esp_http_client_cleanup(client);
        }

        bool connected = status.sta_connected && err == ESP_OK && status_code == 204;
        if (connected != status.internet_connected) {
            ESP_LOGI(TAG, "Internet %s", connected ? "raggiungibile" : "non raggiungibile");
        }
        status.internet_connected = connected;

        vTaskDelay(pdMS_TO_TICKS(connected ? WIFI_WEB_INTERNET_CHECK_INTERVAL_MS :
                                           WIFI_WEB_INTERNET_RETRY_INTERVAL_MS));
    }
}

static void wifi_web_fill_sta_config(wifi_config_t *config)
{
    memset(config, 0, sizeof(*config));
    snprintf((char *)config->sta.ssid, sizeof(config->sta.ssid), "%s", sta_ssid);
    snprintf((char *)config->sta.password, sizeof(config->sta.password), "%s", sta_password);
    config->sta.threshold.authmode = sta_password[0] != '\0' ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_data;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        snprintf(status.status, sizeof(status.status), "Connessione WiFi");
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        status.sta_connected = false;
        status.internet_connected = false;
        status.web_active = false;
        snprintf(status.ip, sizeof(status.ip), "-");

        if (retry_count < WIFI_WEB_MAX_RETRY) {
            retry_count++;
            snprintf(status.status, sizeof(status.status), "Riprovo WiFi %d", retry_count);
            esp_wifi_connect();
        } else {
            snprintf(status.status, sizeof(status.status), "WiFi non connesso");
            ESP_LOGW(TAG, "Unable to connect to WiFi network %s", sta_ssid);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        retry_count = 0;
        status.wifi_ready = true;
        status.sta_connected = true;
        snprintf(status.ip, sizeof(status.ip), IPSTR, IP2STR(&event->ip_info.ip));
        snprintf(status.status, sizeof(status.status), "WiFi connesso");
        ESP_LOGI(TAG, "Connected to %s, IP %s", sta_ssid, status.ip);
        (void)rtc_time_start_network_sync();
        start_webserver();
    }
}

static void web_send_head(httpd_req_t *req, const char *title, const char *active)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr_chunk(req,
                             "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
                             "<title>");
    httpd_resp_sendstr_chunk(req, title);
    httpd_resp_sendstr_chunk(req,
                             "</title><style>"
                             "*{box-sizing:border-box}body{font-family:Arial,sans-serif;margin:0;background:#f3f4f6;color:#171717}"
                             "header{position:sticky;top:0;z-index:5;background:#fff;border-bottom:1px solid #d5d7db;padding:12px}"
                             ".brand{display:block;max-width:620px;margin:0 auto 10px;font-size:22px;font-weight:700}"
                             "nav{max-width:620px;margin:auto;display:grid;grid-template-columns:repeat(5,1fr);gap:6px}"
                             "nav a{padding:12px 4px;text-align:center;text-decoration:none;color:#222;border:1px solid #c8cbd0;border-radius:6px;font-size:14px;font-weight:700}"
                             "nav a.active{background:#455a64;color:#fff;border-color:#455a64}"
                             "main{max-width:620px;margin:auto;padding:12px}h1{font-size:24px;margin:8px 0 12px}h2{font-size:20px;margin:0 0 10px}"
                             ".card{background:#fff;border:1px solid #d5d7db;border-radius:7px;padding:14px;margin:10px 0}"
                             ".row{display:flex;justify-content:space-between;align-items:center;gap:12px;margin:8px 0}"
                             ".value{font-weight:700}.ok{color:#2e7d32}.ko{color:#c62828}.muted{color:#6b7280;font-size:14px}"
                             ".grid2,.grid3{display:grid;gap:8px;margin-top:12px}.grid2{grid-template-columns:repeat(2,1fr)}.grid3{grid-template-columns:repeat(3,1fr)}"
                             "button{min-height:48px;border:1px solid #b8bcc2;border-radius:6px;background:#eef0f3;font-size:16px;font-weight:700;color:#111}"
                             "button.blue{background:#1565c0;color:#fff}button.green{background:#2e7d32;color:#fff}button.red{background:#c62828;color:#fff}button.dark{background:#455a64;color:#fff}"
                             "button:disabled{opacity:.45}.range{width:100%;margin:12px 0 4px;accent-color:#1565c0}"
                             ".global{background:#fff;border:1px solid #d5d7db;padding:12px;margin:10px 0;border-radius:7px}"
                             "</style></head><body><header><span class='brand'>Canalizzato Bogliasco</span><nav>");

    snprintf(api_body, sizeof(api_body),
             "<a href='/' class='%s'>CLIMA</a><a href='/termostatiche' class='%s'>TERMOSTATICHE</a><a href='/tapparelle' class='%s'>TAPPARELLE</a><a href='/luci' class='%s'>LUCI</a><a href='/ota' class='%s'>OTA</a>",
             strcmp(active, "clima") == 0 ? "active" : "",
             strcmp(active, "termostatiche") == 0 ? "active" : "",
             strcmp(active, "tapparelle") == 0 ? "active" : "",
             strcmp(active, "luci") == 0 ? "active" : "",
             strcmp(active, "ota") == 0 ? "active" : "");
    httpd_resp_sendstr_chunk(req, api_body);
    httpd_resp_sendstr_chunk(req, "</nav></header>");
}

static esp_err_t root_get_handler(httpd_req_t *req)
{
    web_send_head(req, "Clima", "clima");
    httpd_resp_sendstr_chunk(req,
                             "<main><h1>Clima</h1><section class='card' id='system'>Caricamento...</section><section id='zones'></section>"
                             "<div class='muted' id='live'>--</div></main><script>"
                             "const b=(t,c,f)=>`<button class='${c}' onclick=\"${f}\">${t}</button>`;"
                             "async function cmd(q){await fetch('/api/control?'+q,{cache:'no-store'});refresh()}"
                             "function zone(z,i){return `<article class='card'><h2>${z.name}</h2><div class='row'><span>Temperatura</span><span class='value'>${z.temperature.toFixed(1)} C</span></div>"
                             "<div class='row'><span>Setpoint</span><span class='value'>${z.setpoint.toFixed(1)} C</span></div><div class='row'><span>Modo</span><span class='value'>${z.mode}</span></div>"
                             "<div class='row'><span>Serranda</span><span class='value ${z.damper=='Aperta'?'ok':'ko'}'>${z.damper}</span></div>"
                             "<div class='grid2'>${b('- 0.5 C','',`cmd('zone=${i}&set=-1')`)}${b('+ 0.5 C','',`cmd('zone=${i}&set=1')`)}</div>"
                             "<div class='grid3'>${b('AUTO','dark',`cmd('zone=${i}&mode=0')`)}${b('APRI','green',`cmd('zone=${i}&mode=1')`)}${b('CHIUDI','red',`cmd('zone=${i}&mode=2')`)}</div></article>`}"
                             "async function refresh(){try{const d=await (await fetch('/api/status',{cache:'no-store'})).json();"
                             "system.innerHTML=`<h2>Impianto</h2><div class='row'><span>Modo</span><span class='value'>${d.system}</span></div><div class='row'><span>Macchina</span><span class='value ${d.machine?'ok':'ko'}'>${d.machine?'ON':'OFF'}</span></div>"
                             "<div class='grid3'>${b('Estate','blue',\"cmd('system=0')\")}${b('Inverno','dark',\"cmd('system=1')\")}${b('OFF','red',\"cmd('system=2')\")}</div>`;"
                             "zones.innerHTML=d.zones.map(zone).join('');live.textContent='Aggiornato '+new Date().toLocaleTimeString()}catch(e){live.textContent='Collegamento non disponibile'}}"
                             "setInterval(refresh,3000);refresh()</script></body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t covers_get_handler(httpd_req_t *req)
{
    web_send_head(req, "Tapparelle", "tapparelle");
    httpd_resp_sendstr_chunk(req,
                             "<main><h1>Tapparelle</h1><div class='global grid2'><button class='green' onclick=\"allCover('open')\">APRI TUTTO</button><button class='red' onclick=\"allCover('close')\">CHIUDI TUTTO</button></div><section id='list'></section>"
                             "<div class='muted' id='live'>--</div></main><script>"
                             "async function cover(i,c){await fetch(`/api/shelly/control?type=cover&dev=${i}&cmd=${c}`,{cache:'no-store'});refresh()}"
                             "async function allCover(c){await fetch(`/api/shelly/control?type=cover&dev=-1&cmd=${c}`,{cache:'no-store'});refresh()}"
                             "function card(x,i){const off=!x.configured;return `<article class='card'><h2>${x.name}</h2><div class='row'><span>Configurazione</span><span class='value ${off?'ko':'ok'}'>${off?'IP non configurato':x.ip}</span></div>"
                             "<div class='grid3'><button class='green' ${off?'disabled':''} onclick=\"cover(${i},'open')\">APRI</button><button class='dark' ${off?'disabled':''} onclick=\"cover(${i},'stop')\">STOP</button><button class='red' ${off?'disabled':''} onclick=\"cover(${i},'close')\">CHIUDI</button></div></article>`}"
                             "async function refresh(){try{const d=await (await fetch('/api/shelly/status',{cache:'no-store'})).json();list.innerHTML=d.covers.map(card).join('');live.textContent='Aggiornato '+new Date().toLocaleTimeString()}catch(e){live.textContent='Collegamento non disponibile'}}"
                             "setInterval(refresh,4000);refresh()</script></body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t lights_get_handler(httpd_req_t *req)
{
    web_send_head(req, "Luci", "luci");
    httpd_resp_sendstr_chunk(req,
                             "<main><h1>Luci</h1><section id='dimmers'></section><section id='switches'></section><div class='muted' id='live'>--</div></main><script>"
                             "async function call(type,i,c,v){let q=`type=${type}&dev=${i}&cmd=${c}`;if(v!==undefined)q+=`&value=${v}`;await fetch('/api/shelly/control?'+q,{cache:'no-store'});refresh()}"
                             "function dimmer(x,i){const off=!x.configured;return `<article class='card'><h2>${x.name}</h2><div class='row'><span>Stato</span><span class='value ${x.on?'ok':'ko'}'>${x.on?'ON':'OFF'}</span></div>"
                             "<div class='row'><span>Luminosita</span><span class='value'>${x.brightness}%</span></div><input class='range' type='range' min='1' max='100' value='${x.brightness}' ${off?'disabled':''} onchange=\"call('dimmer',${i},'brightness',this.value)\">"
                             "<div class='grid2'><button class='blue' ${off?'disabled':''} onclick=\"call('dimmer',${i},'toggle')\">ON / OFF</button><span class='muted'>${off?'IP non configurato':x.ip}</span></div></article>`}"
                             "function sw(x,i){const off=!x.configured;return `<article class='card'><h2>${x.name}</h2><div class='row'><span>Stato</span><span class='value ${x.on?'ok':'ko'}'>${x.on?'ON':'OFF'}</span></div>"
                             "<button class='${x.on?'red':'green'}' style='width:100%' ${off?'disabled':''} onclick=\"call('switch',${i},'toggle')\">${x.on?'SPEGNI':'ACCENDI'}</button><div class='muted' style='margin-top:8px'>${off?'IP non configurato':x.ip}</div></article>`}"
                             "async function refresh(){try{const d=await (await fetch('/api/shelly/status',{cache:'no-store'})).json();dimmers.innerHTML=d.dimmers.map(dimmer).join('');switches.innerHTML=d.switches.map(sw).join('');live.textContent='Aggiornato '+new Date().toLocaleTimeString()}catch(e){live.textContent='Collegamento non disponibile'}}"
                             "setInterval(refresh,4000);refresh()</script></body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t thermostatic_get_handler(httpd_req_t *req)
{
    web_send_head(req, "Termostatiche", "termostatiche");
    httpd_resp_sendstr_chunk(req,
                             "<main><h1>Termostatiche</h1><div class='global grid2'><button class='green' onclick=\"globalCmd('all_on')\">ACCENDI TUTTE</button><button class='red' onclick=\"globalCmd('all_off')\">SPEGNI TUTTE</button></div><section id='list'></section><h2>Dispositivi rilevati dall'hub</h2><section id='devices'></section><div class='muted' id='live'>--</div></main><script>"
                             "async function cmd(i,c){await fetch(`/api/trv/control?zone=${i}&cmd=${c}`,{cache:'no-store'});refresh()}"
                             "async function globalCmd(c){await fetch(`/api/trv/control?cmd=${c}`,{cache:'no-store'});refresh()}"
                             "function card(z,i){const unavailable=!z.configured||!z.online;const noSet=!z.setpointValid;const disabled=unavailable||noSet;"
                             "const temp=z.temperatureValid?z.temperature.toFixed(1)+' C':'--.- C';const set=z.setpointValid?z.setpoint.toFixed(1)+' C':'--.- C';"
                             "const state=!z.configured?'NON CONFIGURATA':(!z.online?'OFFLINE':(!z.powerKnown?'STATO SCONOSCIUTO':(z.on?'ACCESA':'SPENTA')));"
                             "const mode=z.mode==1?'AUTO':(z.mode==4?'MANUALE':(z.mode==0?'OFF':'--'));"
                             "return `<article class='card'><h2>${z.name}</h2><div class='row'><span>Temperatura</span><span class='value'>${temp}</span></div>"
                             "<div class='row'><span>Setpoint</span><span class='value'>${set}</span></div><div class='row'><span>Stato</span><span class='value ${z.on?'ok':'ko'}'>${state}</span></div>"
                             "<div class='row'><span>Modo</span><span class='value'>${mode}</span></div><div class='grid2'>"
                             "<button ${disabled?'disabled':''} onclick=\"cmd(${i},'down')\">- 0.5 C</button><button ${disabled?'disabled':''} onclick=\"cmd(${i},'up')\">+ 0.5 C</button></div>"
                             "<button class='${z.on?'red':'green'}' style='width:100%;margin-top:8px' ${unavailable?'disabled':''} onclick=\"cmd(${i},'${z.on?'off':'on'}')\">${z.on?'SPEGNI':'ACCENDI'}</button></article>`}"
                             "function device(x){const kind=x.sensor&&x.trv?'Sensore / TRV':(x.trv?'TRV':'Sensore');const title=x.name||x.ieee;return `<article class='card'><h2>${title}</h2><div class='row'><span>Tipo</span><span class='value'>${kind}</span></div><div class='row'><span>Modello</span><span>${x.model||'--'}</span></div><div class='row'><span>Indirizzo</span><span class='value ${x.resolved?'ok':'ko'}'>${x.resolved?x.short:'in attesa'}</span></div></article>`}"
                             "async function refresh(){try{const d=await (await fetch('/api/trv/status',{cache:'no-store'})).json();list.innerHTML=d.zones.map(card).join('');devices.innerHTML=d.devices.length?d.devices.map(device).join(''):`<article class='card muted'>Nessun dispositivo Zigbee rilevato</article>`;live.textContent=(d.mqtt?'MQTT broker connesso - ':'MQTT broker non connesso - ')+(d.bridgeOnline?'Hub attivo':'Hub senza telemetria')+' ('+d.hubTopic+') - Aggiornato '+new Date().toLocaleTimeString()}catch(e){live.textContent='Collegamento non disponibile'}}"
                             "setInterval(refresh,3000);refresh()</script></body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

static const char *wifi_web_trv_zone_name(size_t zone_index)
{
    climate_zone_t *zone = climate_zone_at(zone_index);
    if (zone != NULL) {
        return zone->name;
    }
    return zone_index == SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT ? "Bagno" : "Zona";
}

static esp_err_t api_trv_status_get_handler(httpd_req_t *req)
{
    size_t len = 0;
    char hub_topic[SONOFF_ZIGBEE_NAME_LENGTH] = "--";
    (void)sonoff_zigbee_get_hub_topic(hub_topic, sizeof(hub_topic));
    api_append(&len, "{\"mqtt\":%s,\"bridgeOnline\":%s,\"hubTopic\":",
               sonoff_zigbee_is_mqtt_connected() ? "true" : "false",
               sonoff_zigbee_is_bridge_online() ? "true" : "false");
    api_append_json_string(&len, hub_topic);
    api_append(&len, ",\"allOn\":%s,\"zones\":[",
               ui_trv_global_power_is_on() ? "true" : "false");

    for (size_t i = 0; i < sonoff_zigbee_zone_count() && len < sizeof(api_body); i++) {
        sonoff_zigbee_zone_state_t state = {0};
        bool have_state = sonoff_zigbee_get_zone_state(i, &state) == ESP_OK;
        bool internal_sensor = i >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT;
        bool temperature_valid = have_state && (internal_sensor
            ? state.trv_local_temperature_valid : state.ambient_temperature_valid);
        float temperature = internal_sensor
            ? state.trv_local_temperature_c : state.ambient_temperature_c;
        bool configured = have_state && state.trv_ieee_address != 0;
        bool power_known = have_state &&
            (state.trv_system_mode_valid || state.trv_power_valid);
        bool on = have_state && (state.trv_system_mode_valid
            ? state.trv_system_mode != SONOFF_TRV_SYSTEM_MODE_OFF
            : state.trv_power_valid && state.trv_power);

        int reported_mode = -1;
        if (have_state && state.trv_system_mode_valid) {
            reported_mode = (on && trv_schedule_is_auto(i))
                ? (int)SONOFF_TRV_SYSTEM_MODE_AUTO
                : (int)state.trv_system_mode;
        }
        api_append(&len,
                        "%s{\"name\":\"%s\",\"configured\":%s,\"online\":%s,"
                        "\"temperatureValid\":%s,\"temperature\":%.1f,"
                        "\"setpointValid\":%s,\"setpoint\":%.1f,"
                        "\"mode\":%d,\"powerKnown\":%s,\"on\":%s}",
                        i == 0 ? "" : ",", wifi_web_trv_zone_name(i),
                        configured ? "true" : "false",
                        have_state && state.trv_online ? "true" : "false",
                        temperature_valid ? "true" : "false", (double)temperature,
                        have_state && state.trv_setpoint_valid ? "true" : "false",
                        (double)state.trv_setpoint_c,
                        reported_mode,
                        power_known ? "true" : "false",
                        on ? "true" : "false");
    }
    api_append(&len, "],\"devices\":[");
    bool first = true;
    for (int type = SONOFF_ZIGBEE_DEVICE_SENSOR;
         type <= SONOFF_ZIGBEE_DEVICE_TRV && len < sizeof(api_body); type <<= 1) {
        size_t count = sonoff_zigbee_device_count((sonoff_zigbee_device_type_t)type);
        for (size_t i = 0; i < count && len < sizeof(api_body); i++) {
            sonoff_zigbee_device_info_t device = {0};
            if (sonoff_zigbee_get_device((sonoff_zigbee_device_type_t)type, i,
                                         &device) != ESP_OK) {
                continue;
            }
            /* Un dispositivo eventualmente classificato con entrambi i tipi
             * viene serializzato una volta sola. */
            if (type == SONOFF_ZIGBEE_DEVICE_TRV &&
                (device.type_mask & SONOFF_ZIGBEE_DEVICE_SENSOR) != 0) {
                continue;
            }
            api_append(&len, "%s{\"ieee\":\"0x%016" PRIX64 "\",\"name\":",
                       first ? "" : ",", device.ieee_address);
            api_append_json_string(&len, device.name);
            api_append(&len, ",\"model\":");
            api_append_json_string(&len, device.model);
            api_append(&len,
                       ",\"sensor\":%s,\"trv\":%s,\"resolved\":%s,"
                       "\"short\":\"0x%04X\"}",
                       (device.type_mask & SONOFF_ZIGBEE_DEVICE_SENSOR) ? "true" : "false",
                       (device.type_mask & SONOFF_ZIGBEE_DEVICE_TRV) ? "true" : "false",
                       device.short_address_valid ? "true" : "false",
                       device.short_address);
            first = false;
        }
    }
    api_append(&len, "]}");

    if (len >= sizeof(api_body)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "Risposta TRV troppo grande");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, api_body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_trv_control_get_handler(httpd_req_t *req)
{
    int zone_index = -1;
    char command[12] = {0};
    esp_err_t err = ESP_ERR_INVALID_ARG;

    if (httpd_req_get_url_query_str(req, query_buf, sizeof(query_buf)) == ESP_OK &&
        query_get_text(query_buf, "cmd", command, sizeof(command))) {
        if (strcmp(command, "all_off") == 0) {
            err = ui_trv_global_set_power(false) ? ESP_OK : ESP_FAIL;
        } else if (strcmp(command, "all_on") == 0) {
            err = ui_trv_global_set_power(true) ? ESP_OK : ESP_FAIL;
        } else if (query_get_int(query_buf, "zone", &zone_index) && zone_index >= 0 &&
                   zone_index < (int)sonoff_zigbee_zone_count()) {
            sonoff_zigbee_zone_state_t state = {0};
            err = sonoff_zigbee_get_zone_state((size_t)zone_index, &state);
            if (err == ESP_OK && state.trv_ieee_address == 0) {
                err = ESP_ERR_INVALID_STATE;
            } else if (err == ESP_OK && strcmp(command, "off") == 0) {
                err = sonoff_zigbee_set_trv_system_mode(
                    (size_t)zone_index, SONOFF_TRV_SYSTEM_MODE_OFF);
            } else if (err == ESP_OK && strcmp(command, "on") == 0) {
                err = sonoff_zigbee_set_trv_system_mode(
                    (size_t)zone_index, SONOFF_TRV_SYSTEM_MODE_MANUAL);
            } else if (err == ESP_OK &&
                       (strcmp(command, "down") == 0 || strcmp(command, "up") == 0)) {
                if (!state.trv_online || !state.trv_setpoint_valid) {
                    err = ESP_ERR_INVALID_STATE;
                } else {
                float delta = strcmp(command, "up") == 0 ? 0.5f : -0.5f;
                err = sonoff_zigbee_set_trv_setpoint(
                    (size_t)zone_index, state.trv_setpoint_c + delta);
                }
            }
        }
    }

    ESP_LOGI(TAG, "Comando web TRV zona=%d comando=%s risultato=%s",
             zone_index + 1, command[0] != '\0' ? command : "non valido",
             esp_err_to_name(err));
    snprintf(api_body, sizeof(api_body), "{\"ok\":%s,\"error\":\"%s\"}",
             err == ESP_OK ? "true" : "false", esp_err_to_name(err));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, api_body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_status_get_handler(httpd_req_t *req)
{
    char *body = api_body;
    int len = snprintf(body, sizeof(api_body),
                       "{\"system\":\"%s\",\"machine\":%s,\"ip\":\"%s\",\"zones\":[",
                       climate_system_mode_text(climate_get_system_mode()),
                       climate_machine_required() ? "true" : "false", status.ip);

    for (size_t i = 0; i < climate_zone_count() && len < (int)sizeof(api_body); i++) {
        climate_zone_t *zone = climate_zone_at(i);
        if (zone == NULL) {
            continue;
        }

        len += snprintf(body + len, sizeof(api_body) - len,
                        "%s{\"name\":\"%s\",\"temperature\":%.1f,\"setpoint\":%.1f,"
                        "\"mode\":\"%s\",\"damper\":\"%s\"}",
                        i == 0 ? "" : ",", zone->name, zone->temperature, zone->setpoint,
                        climate_zone_state_text(zone->mode), climate_damper_state_text(zone->damper));
    }

    snprintf(body + len, sizeof(api_body) - len, "]}");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

static bool query_get_int(const char *query, const char *key, int *value)
{
    char value_text[16];
    if (httpd_query_key_value(query, key, value_text, sizeof(value_text)) != ESP_OK) {
        return false;
    }

    *value = atoi(value_text);
    return true;
}

static bool query_get_text(const char *query, const char *key, char *value, size_t value_size)
{
    return httpd_query_key_value(query, key, value, value_size) == ESP_OK;
}

static esp_err_t api_shelly_status_get_handler(httpd_req_t *req)
{
    int len = snprintf(api_body, sizeof(api_body), "{\"covers\":[");

    for (size_t i = 0; i < shelly_cover_count() && len < (int)sizeof(api_body); i++) {
        const shelly_cover_status_t *cover = shelly_cover_at(i);
        len += snprintf(api_body + len, sizeof(api_body) - len,
                        "%s{\"name\":\"%s\",\"ip\":\"%s\",\"configured\":%s}",
                        i == 0 ? "" : ",",
                        cover->name,
                        cover->ip,
                        cover->configured ? "true" : "false");
    }

    len += snprintf(api_body + len, sizeof(api_body) - len, "],\"dimmers\":[");
    for (size_t i = 0; i < shelly_dimmer_count() && len < (int)sizeof(api_body); i++) {
        const shelly_dimmer_status_t *dimmer = shelly_dimmer_at(i);
        len += snprintf(api_body + len, sizeof(api_body) - len,
                        "%s{\"name\":\"%s\",\"ip\":\"%s\",\"configured\":%s,\"on\":%s,\"brightness\":%d}",
                        i == 0 ? "" : ",",
                        dimmer->name,
                        dimmer->ip,
                        dimmer->configured ? "true" : "false",
                        dimmer->on ? "true" : "false",
                        dimmer->brightness);
    }

    len += snprintf(api_body + len, sizeof(api_body) - len, "],\"switches\":[");
    for (size_t i = 0; i < shelly_switch_count() && len < (int)sizeof(api_body); i++) {
        const shelly_switch_status_t *sw = shelly_switch_at(i);
        len += snprintf(api_body + len, sizeof(api_body) - len,
                        "%s{\"name\":\"%s\",\"ip\":\"%s\",\"configured\":%s,\"on\":%s}",
                        i == 0 ? "" : ",",
                        sw->name,
                        sw->ip,
                        sw->configured ? "true" : "false",
                        sw->on ? "true" : "false");
    }
    snprintf(api_body + len, sizeof(api_body) - len, "]}");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, api_body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_shelly_control_get_handler(httpd_req_t *req)
{
    char type[16] = {0};
    char cmd[16] = {0};
    int dev = 0;
    int value = 0;
    bool ok = false;

    if (httpd_req_get_url_query_str(req, query_buf, sizeof(query_buf)) == ESP_OK &&
        query_get_text(query_buf, "type", type, sizeof(type)) &&
        query_get_text(query_buf, "cmd", cmd, sizeof(cmd))) {
        query_get_int(query_buf, "dev", &dev);

        if (strcmp(type, "cover") == 0) {
            if (dev < 0) {
                for (size_t i = 0; i < shelly_cover_count(); i++) {
                    if (shelly_cover_at(i)->configured) {
                        ok = shelly_cover_control(i, cmd) || ok;
                    }
                }
            } else {
                ok = shelly_cover_control((size_t)dev, cmd);
            }
        } else if (strcmp(type, "dimmer") == 0) {
            if (strcmp(cmd, "brightness") == 0 && query_get_int(query_buf, "value", &value)) {
                ok = shelly_dimmer_set_brightness((size_t)dev, value);
            } else {
                ok = shelly_dimmer_control((size_t)dev, cmd);
            }
        } else if (strcmp(type, "switch") == 0 && strcmp(cmd, "toggle") == 0) {
            ok = shelly_switch_toggle((size_t)dev);
        }
    }

    snprintf(api_body, sizeof(api_body), "{\"ok\":%s}", ok ? "true" : "false");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, api_body, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_control_get_handler(httpd_req_t *req)
{
    bool changed = false;

    if (httpd_req_get_url_query_str(req, query_buf, sizeof(query_buf)) == ESP_OK) {
        int value = 0;
        if (query_get_int(query_buf, "system", &value) && value >= SYSTEM_COOLING && value <= SYSTEM_OFF) {
            climate_set_system_mode((system_mode_t)value);
            changed = true;
        }

        int zone_index = 0;
        if (query_get_int(query_buf, "zone", &zone_index)) {
            climate_zone_t *zone = climate_zone_at((size_t)zone_index);
            if (zone != NULL && query_get_int(query_buf, "mode", &value) && value >= ZONE_AUTO && value <= ZONE_CLOSED) {
                climate_set_zone_mode(zone, (zone_mode_t)value);
                changed = true;
            }
            if (zone != NULL && query_get_int(query_buf, "set", &value) && (value == -1 || value == 1)) {
                climate_adjust_setpoint(zone, value * 0.5f);
                changed = true;
            }
        }
    }

    if (changed) {
        storage_save_climate();
    }

    return api_status_get_handler(req);
}

static void ota_restart_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(800));
    esp_restart();
}

static esp_err_t ota_get_handler(httpd_req_t *req)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_app_desc_t *app = esp_app_get_description();

    web_send_head(req, "Aggiornamento OTA", "ota");
    snprintf(api_body, sizeof(api_body),
             "<main><h1>Aggiornamento OTA</h1>"
             "<section class='card'><h2>Firmware attuale</h2>"
             "<div class='row'><span>Versione</span><span class='value'>%s</span></div>"
             "<div class='row'><span>Compilazione</span><span class='value'>%s %s</span></div>"
             "<div class='row'><span>Partizione</span><span class='value'>%s</span></div>"
             "</section>"
             "<section class='card'><h2>Carica nuovo file .bin</h2>"
             "<input id='f' type='file' accept='.bin' style='width:100%%;margin:8px 0 12px'>"
             "<button id='btn' class='blue' style='width:100%%' onclick='upload()'>CARICA FIRMWARE</button>"
             "<div class='row' style='margin-top:12px'><span>Stato</span><span id='st' class='value'>In attesa</span></div>"
             "<progress id='pg' value='0' max='100' style='width:100%%;height:18px'></progress>"
             "</section></main><script>"
             "function upload(){"
             "const file=f.files[0];if(!file){st.textContent='Seleziona un file .bin';return}"
             "btn.disabled=true;pg.value=0;st.textContent='Caricamento 0%%';"
             "const x=new XMLHttpRequest();x.open('POST','/api/ota',true);"
             "x.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded*100/e.total);pg.value=p;st.textContent='Caricamento '+p+'%%'}};"
             "x.onload=()=>{try{const r=JSON.parse(x.responseText);if(x.status===200&&r.ok){pg.value=100;st.textContent='Completato! Riavvio in corso...';setTimeout(()=>location.reload(),6000)}else{st.textContent='Errore: '+(r.error||x.status);btn.disabled=false}}catch(e){st.textContent='Errore risposta';btn.disabled=false}};"
             "x.onerror=()=>{st.textContent='Errore di rete';btn.disabled=false};"
             "x.send(file)}"
             "</script></body></html>",
             app != NULL ? app->version : "--",
             app != NULL ? app->date : "--",
             app != NULL ? app->time : "--",
             running != NULL ? running->label : "--");
    httpd_resp_sendstr_chunk(req, api_body);
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t api_ota_post_handler(httpd_req_t *req)
{
    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);
    if (update_partition == NULL) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Partizione OTA assente\"}");
    }
    if (req->content_len <= 0 || (size_t)req->content_len > update_partition->size) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Dimensione file non valida\"}");
    }

    char *buf = malloc(4096);
    if (buf == NULL) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Memoria insufficiente\"}");
    }

    esp_ota_handle_t ota_handle = 0;
    esp_err_t err = esp_ota_begin(update_partition, (size_t)req->content_len, &ota_handle);
    if (err != ESP_OK) {
        free(buf);
        snprintf(api_body, sizeof(api_body),
                 "{\"ok\":false,\"error\":\"ota_begin %s\"}", esp_err_to_name(err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, api_body);
    }

    int remaining = req->content_len;
    while (remaining > 0) {
        int to_read = remaining > 4096 ? 4096 : remaining;
        int received = httpd_req_recv(req, buf, to_read);
        if (received == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (received <= 0) {
            esp_ota_abort(ota_handle);
            free(buf);
            httpd_resp_set_status(req, "400 Bad Request");
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Ricezione interrotta\"}");
        }
        err = esp_ota_write(ota_handle, buf, (size_t)received);
        if (err != ESP_OK) {
            esp_ota_abort(ota_handle);
            free(buf);
            snprintf(api_body, sizeof(api_body),
                     "{\"ok\":false,\"error\":\"ota_write %s\"}", esp_err_to_name(err));
            httpd_resp_set_status(req, "500 Internal Server Error");
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_sendstr(req, api_body);
        }
        remaining -= received;
    }
    free(buf);

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        snprintf(api_body, sizeof(api_body),
                 "{\"ok\":false,\"error\":\"ota_end %s\"}", esp_err_to_name(err));
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, api_body);
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK) {
        snprintf(api_body, sizeof(api_body),
                 "{\"ok\":false,\"error\":\"set_boot %s\"}", esp_err_to_name(err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, api_body);
    }

    ESP_LOGI(TAG, "OTA completato su %s, riavvio programmato", update_partition->label);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    xTaskCreate(ota_restart_task, "ota_restart", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static void start_webserver(void)
{
    if (server != NULL) {
        status.web_active = true;
        return;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.max_uri_handlers = 16;
    config.max_open_sockets = 4;
    config.stack_size = 8192;
    config.recv_wait_timeout = 15;
    config.lru_purge_enable = true;

    if (httpd_start(&server, &config) != ESP_OK) {
        status.web_active = false;
        snprintf(status.status, sizeof(status.status), "Webserver errore");
        ESP_LOGW(TAG, "Unable to start webserver");
        return;
    }

    httpd_uri_t root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_get_handler,
    };
    httpd_register_uri_handler(server, &root);

    httpd_uri_t covers_page = {
        .uri = "/tapparelle",
        .method = HTTP_GET,
        .handler = covers_get_handler,
    };
    httpd_register_uri_handler(server, &covers_page);

    httpd_uri_t lights_page = {
        .uri = "/luci",
        .method = HTTP_GET,
        .handler = lights_get_handler,
    };
    httpd_register_uri_handler(server, &lights_page);

    httpd_uri_t thermostatic_page = {
        .uri = "/termostatiche",
        .method = HTTP_GET,
        .handler = thermostatic_get_handler,
    };
    httpd_register_uri_handler(server, &thermostatic_page);

    httpd_uri_t api_status = {
        .uri = "/api/status",
        .method = HTTP_GET,
        .handler = api_status_get_handler,
    };
    httpd_register_uri_handler(server, &api_status);

    httpd_uri_t api_control = {
        .uri = "/api/control",
        .method = HTTP_GET,
        .handler = api_control_get_handler,
    };
    httpd_register_uri_handler(server, &api_control);

    httpd_uri_t api_shelly_control = {
        .uri = "/api/shelly/control",
        .method = HTTP_GET,
        .handler = api_shelly_control_get_handler,
    };
    httpd_register_uri_handler(server, &api_shelly_control);

    httpd_uri_t api_shelly_status = {
        .uri = "/api/shelly/status",
        .method = HTTP_GET,
        .handler = api_shelly_status_get_handler,
    };
    httpd_register_uri_handler(server, &api_shelly_status);

    httpd_uri_t api_trv_status = {
        .uri = "/api/trv/status",
        .method = HTTP_GET,
        .handler = api_trv_status_get_handler,
    };
    httpd_register_uri_handler(server, &api_trv_status);

    httpd_uri_t api_trv_control = {
        .uri = "/api/trv/control",
        .method = HTTP_GET,
        .handler = api_trv_control_get_handler,
    };
    httpd_register_uri_handler(server, &api_trv_control);

    httpd_uri_t ota_page = {
        .uri = "/ota",
        .method = HTTP_GET,
        .handler = ota_get_handler,
    };
    httpd_register_uri_handler(server, &ota_page);

    httpd_uri_t api_ota = {
        .uri = "/api/ota",
        .method = HTTP_POST,
        .handler = api_ota_post_handler,
    };
    httpd_register_uri_handler(server, &api_ota);

    status.web_active = true;
    ESP_LOGI(TAG, "Webserver ready");
}

void wifi_web_init(void)
{
    storage_load_string("wifi_ssid", sta_ssid, sizeof(sta_ssid));
    storage_load_string("wifi_pass", sta_password, sizeof(sta_password));

    snprintf(status.ap_ssid, sizeof(status.ap_ssid), "-");
    snprintf(status.sta_ssid, sizeof(status.sta_ssid), "%s", sta_ssid);
    snprintf(status.ip, sizeof(status.ip), "-");

#if !WIFI_WEB_ENABLE_RUNTIME
    status.wifi_ready = false;
    status.ap_active = false;
    status.sta_connected = false;
    status.web_active = false;
    snprintf(status.status, sizeof(status.status), "WiFi disabilitato");
    ESP_LOGW(TAG, "WiFi/Web runtime disabled to keep the display stable");
    return;
#endif

    snprintf(status.status, sizeof(status.status), "Avvio WiFi");

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        snprintf(status.status, sizeof(status.status), "Netif errore");
        ESP_LOGW(TAG, "esp_netif_init failed: %s", esp_err_to_name(err));
        return;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        snprintf(status.status, sizeof(status.status), "Event loop errore");
        ESP_LOGW(TAG, "event loop failed: %s", esp_err_to_name(err));
        return;
    }

    sta_netif = esp_netif_create_default_wifi_sta();
    if (sta_netif == NULL) {
        snprintf(status.status, sizeof(status.status), "STA netif errore");
        ESP_LOGW(TAG, "Unable to create STA netif");
        return;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        snprintf(status.status, sizeof(status.status), "WiFi init %s", esp_err_to_name(err));
        ESP_LOGW(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
        return;
    }

    err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    if (err == ESP_OK) {
        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);
    }
    if (err != ESP_OK) {
        snprintf(status.status, sizeof(status.status), "Eventi %s", esp_err_to_name(err));
        ESP_LOGW(TAG, "event handler failed: %s", esp_err_to_name(err));
        return;
    }

    wifi_config_t sta_config;
    wifi_web_fill_sta_config(&sta_config);

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) {
        err = esp_wifi_set_config(WIFI_IF_STA, &sta_config);
    }
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }

    if (err != ESP_OK) {
        snprintf(status.status, sizeof(status.status), "STA %s", esp_err_to_name(err));
        ESP_LOGW(TAG, "STA start failed: %s", esp_err_to_name(err));
        return;
    }

    status.wifi_ready = true;
    status.ap_active = false;
    snprintf(status.status, sizeof(status.status), "WiFi avviato");

    if (xTaskCreate(wifi_internet_check_task, "internet_check", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGW(TAG, "Impossibile avviare il controllo Internet");
    }

    ESP_LOGI(TAG, "WiFi/Web module started: STA %s", status.sta_ssid);
}

const wifi_web_status_t *wifi_web_get_status(void)
{
    return &status;
}

const char *wifi_web_get_ssid(void)
{
    return sta_ssid;
}

const char *wifi_web_get_password(void)
{
    return sta_password;
}

bool wifi_web_set_credentials(const char *ssid, const char *password)
{
    if (ssid == NULL || password == NULL || ssid[0] == '\0' || strlen(ssid) > 32 || strlen(password) > 64) {
        return false;
    }
    if (password[0] != '\0' && strlen(password) < 8) {
        return false;
    }

    snprintf(sta_ssid, sizeof(sta_ssid), "%s", ssid);
    snprintf(sta_password, sizeof(sta_password), "%s", password);

    bool saved = storage_save_string("wifi_ssid", sta_ssid) &&
                 storage_save_string("wifi_pass", sta_password);
    if (!saved) {
        return false;
    }

    snprintf(status.sta_ssid, sizeof(status.sta_ssid), "%s", sta_ssid);
    snprintf(status.status, sizeof(status.status), "Cambio rete WiFi");

    if (status.wifi_ready) {
        wifi_config_t sta_config;
        wifi_web_fill_sta_config(&sta_config);
        retry_count = 0;
        esp_wifi_disconnect();
        if (esp_wifi_set_config(WIFI_IF_STA, &sta_config) != ESP_OK || esp_wifi_connect() != ESP_OK) {
            snprintf(status.status, sizeof(status.status), "Config WiFi errore");
            return false;
        }
    }

    ESP_LOGI(TAG, "WiFi credentials saved for SSID %s", sta_ssid);
    return true;
}
