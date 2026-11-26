#pragma once

#include <stdbool.h>
#include <time.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Inizializza la gestione dell'orologio interno dell'ESP32-P4.
 *
 * Il tempo di sistema e il dominio RTC conservano UTC. La conversione in
 * ora italiana CET/CEST avviene esclusivamente tramite la timezone POSIX.
 */
void rtc_time_init(void);

/**
 * Avvia la sincronizzazione automatica NTP quando la rete dispone di un IP.
 * Il server fornisce UTC; CET/CEST continua a essere applicato solo in fase
 * di conversione all'ora locale.
 */
esp_err_t rtc_time_start_network_sync(void);

/** Restituisce true dopo almeno una sincronizzazione NTP riuscita. */
bool rtc_time_is_network_synced(void);

/** Restituisce true se l'orologio contiene una data plausibile. */
bool rtc_time_is_valid(void);

/** Restituisce true se ESP-IDF segnala la batteria VBAT scarica. */
bool rtc_time_battery_is_low(void);

/** Legge il tempo di sistema e lo converte nell'ora locale italiana. */
bool rtc_time_get_local(struct tm *local_time);

/**
 * Imposta data e ora locali italiane in formato 24 ore.
 * Il valore viene convertito in UTC e scritto nel tempo di sistema/RTC.
 */
esp_err_t rtc_time_set_local(int year, int month, int day,
                             int hour, int minute, int second);

/** Nome italiano del giorno (tm_wday: domenica = 0). */
const char *rtc_time_weekday_name(int weekday);

#ifdef __cplusplus
}
#endif
