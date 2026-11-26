#include "rtc_time.h"

#include <stdlib.h>
#include <string.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_vbat.h"

#include "storage.h"

/* Ultima domenica di marzo alle 02:00, ultima di ottobre alle 03:00. */
#define ITALY_TIMEZONE "CET-1CEST,M3.5.0/2,M10.5.0/3"
#define RTC_TIME_MIN_YEAR 2024
#define RTC_TIME_MAX_YEAR 2099
#define RTC_TIME_NVS_KEY "rtc_epoch"
#define RTC_TIME_PERSIST_INTERVAL_SEC 300

static const char *TAG = "rtc_time";
static bool s_time_valid;
static bool s_network_sync_started;
static bool s_network_synced;
static time_t s_last_persisted_epoch;

static bool rtc_time_components_valid(const struct tm *value)
{
    if (value == NULL) {
        return false;
    }
    int year = value->tm_year + 1900;
    return year >= RTC_TIME_MIN_YEAR && year <= RTC_TIME_MAX_YEAR &&
           value->tm_mon >= 0 && value->tm_mon <= 11 &&
           value->tm_mday >= 1 && value->tm_mday <= 31 &&
           value->tm_hour >= 0 && value->tm_hour <= 23 &&
           value->tm_min >= 0 && value->tm_min <= 59 &&
           value->tm_sec >= 0 && value->tm_sec <= 60;
}

static void rtc_time_persist(time_t epoch)
{
    int64_t stored = (int64_t)epoch;
    if (storage_save_blob(RTC_TIME_NVS_KEY, &stored, sizeof(stored))) {
        s_last_persisted_epoch = epoch;
    }
}

void rtc_time_init(void)
{
    setenv("TZ", ITALY_TIMEZONE, 1);
    tzset();

    struct timeval now;
    struct tm local_now;
    s_time_valid = gettimeofday(&now, NULL) == 0 &&
                   localtime_r(&now.tv_sec, &local_now) != NULL &&
                   rtc_time_components_valid(&local_now);

    if (s_time_valid) {
        /*
         * Con RTC timer + high resolution timer ESP-IDF ricava gia il tempo
         * dal dominio RTC. Riscrivere lo stesso istante riallinea i timer e
         * conserva nei registri RTC l'offset dell'epoca UTC.
         */
        if (settimeofday(&now, NULL) != 0) {
            ESP_LOGW(TAG, "Impossibile riallineare il tempo di sistema");
        }
        s_last_persisted_epoch = now.tv_sec;
        ESP_LOGI(TAG, "Ora RTC valida: %04d-%02d-%02d %02d:%02d:%02d %s",
                 local_now.tm_year + 1900, local_now.tm_mon + 1,
                 local_now.tm_mday, local_now.tm_hour, local_now.tm_min,
                 local_now.tm_sec, local_now.tm_isdst > 0 ? "CEST" : "CET");
    } else {
        int64_t stored = 0;
        time_t restored_sec = 0;
        if (storage_load_blob(RTC_TIME_NVS_KEY, &stored, sizeof(stored))) {
            restored_sec = (time_t)stored;
        }
        if (restored_sec > 0 &&
            localtime_r(&restored_sec, &local_now) != NULL &&
            rtc_time_components_valid(&local_now)) {
            const struct timeval restored = {
                .tv_sec = restored_sec,
                .tv_usec = 0,
            };
            if (settimeofday(&restored, NULL) == 0) {
                s_time_valid = true;
                s_last_persisted_epoch = restored_sec;
                ESP_LOGW(TAG,
                         "Ora ripristinata da NVS (RTC/VBAT persa): %04d-%02d-%02d %02d:%02d:%02d %s",
                         local_now.tm_year + 1900, local_now.tm_mon + 1,
                         local_now.tm_mday, local_now.tm_hour, local_now.tm_min,
                         local_now.tm_sec, local_now.tm_isdst > 0 ? "CEST" : "CET");
            }
        }
        if (!s_time_valid) {
            ESP_LOGW(TAG, "Ora RTC non valida: impostazione richiesta dalla GUI");
        }
    }

    if (rtc_time_battery_is_low()) {
        ESP_LOGW(TAG, "Batteria RTC/VBAT scarica");
    }
}

static void rtc_time_network_sync_cb(struct timeval *value)
{
    if (value == NULL) {
        return;
    }

    struct tm local_now;
    if (localtime_r(&value->tv_sec, &local_now) == NULL ||
        !rtc_time_components_valid(&local_now)) {
        ESP_LOGW(TAG, "Ora ricevuta dal server NTP non valida");
        return;
    }

    /* SNTP ha gia aggiornato il system time (e quindi il dominio RTC). */
    s_time_valid = true;
    s_network_synced = true;
    rtc_time_persist(value->tv_sec);
    ESP_LOGI(TAG, "Ora sincronizzata da Internet: %04d-%02d-%02d %02d:%02d:%02d %s",
             local_now.tm_year + 1900, local_now.tm_mon + 1, local_now.tm_mday,
             local_now.tm_hour, local_now.tm_min, local_now.tm_sec,
             local_now.tm_isdst > 0 ? "CEST" : "CET");
}

esp_err_t rtc_time_start_network_sync(void)
{
    if (s_network_sync_started) {
        return ESP_OK;
    }

    esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    config.sync_cb = rtc_time_network_sync_cb;
    esp_err_t err = esp_netif_sntp_init(&config);
    if (err == ESP_OK) {
        s_network_sync_started = true;
        ESP_LOGI(TAG, "Sincronizzazione automatica NTP avviata");
    } else {
        ESP_LOGW(TAG, "Avvio sincronizzazione NTP fallito: %s", esp_err_to_name(err));
    }
    return err;
}

bool rtc_time_is_network_synced(void)
{
    return s_network_synced;
}

bool rtc_time_is_valid(void)
{
    return s_time_valid;
}

bool rtc_time_battery_is_low(void)
{
    return esp_vbat_get_battery_state() == ESP_VBAT_STATE_LOWBATTERY;
}

bool rtc_time_get_local(struct tm *local_time)
{
    if (!s_time_valid || local_time == NULL) {
        return false;
    }

    time_t now = time(NULL);
    if (localtime_r(&now, local_time) == NULL ||
        !rtc_time_components_valid(local_time)) {
        s_time_valid = false;
        return false;
    }
    if (s_last_persisted_epoch == 0 ||
        now - s_last_persisted_epoch >= RTC_TIME_PERSIST_INTERVAL_SEC) {
        rtc_time_persist(now);
    }
    return true;
}

esp_err_t rtc_time_set_local(int year, int month, int day,
                             int hour, int minute, int second)
{
    if (year < RTC_TIME_MIN_YEAR || year > RTC_TIME_MAX_YEAR ||
        month < 1 || month > 12 || day < 1 || day > 31 ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59 ||
        second < 0 || second > 59) {
        return ESP_ERR_INVALID_ARG;
    }

    struct tm requested = {
        .tm_year = year - 1900,
        .tm_mon = month - 1,
        .tm_mday = day,
        .tm_hour = hour,
        .tm_min = minute,
        .tm_sec = second,
        .tm_isdst = -1,
    };
    time_t utc_epoch = mktime(&requested);
    if (utc_epoch == (time_t)-1) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Rifiuta date impossibili e l'ora inesistente nel salto CET -> CEST. */
    struct tm normalized;
    if (localtime_r(&utc_epoch, &normalized) == NULL ||
        normalized.tm_year != year - 1900 || normalized.tm_mon != month - 1 ||
        normalized.tm_mday != day || normalized.tm_hour != hour ||
        normalized.tm_min != minute || normalized.tm_sec != second) {
        return ESP_ERR_INVALID_ARG;
    }

    const struct timeval value = {
        .tv_sec = utc_epoch,
        .tv_usec = 0,
    };
    if (settimeofday(&value, NULL) != 0) {
        return ESP_FAIL;
    }

    s_time_valid = true;
    s_network_synced = false;
    rtc_time_persist(utc_epoch);
    ESP_LOGI(TAG, "Ora impostata: %04d-%02d-%02d %02d:%02d:%02d %s",
             year, month, day, hour, minute, second,
             normalized.tm_isdst > 0 ? "CEST" : "CET");
    return ESP_OK;
}

const char *rtc_time_weekday_name(int weekday)
{
    static const char *names[] = {
        "Domenica", "Lunedi", "Martedi", "Mercoledi",
        "Giovedi", "Venerdi", "Sabato",
    };
    if (weekday < 0 || weekday >= (int)(sizeof(names) / sizeof(names[0]))) {
        return "--";
    }
    return names[weekday];
}
