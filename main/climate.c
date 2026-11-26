#include "climate.h"

#include "esp_log.h"

static const char *TAG = "climate";

/*
 * Isteresi del controllo temperatura.
 *
 * Serve per evitare che la serranda apra/chiuda continuamente quando la
 * temperatura oscilla di pochi decimi intorno al setpoint.
 *
 * Esempio in Estate:
 * - setpoint 24.0 C
 * - la stanza chiede freddo solo sopra 24.3 C
 * - quando sta gia chiedendo freddo, resta attiva fino a 24.0 C
 */
static const float CONTROL_HYSTERESIS_C = 0.3f;

/*
 * Modo impianto globale:
 * - SYSTEM_COOLING: estate/freddo
 * - SYSTEM_HEATING: inverno/caldo
 * - SYSTEM_OFF: impianto spento, serrande chiuse
 */
static system_mode_t system_mode = SYSTEM_COOLING;

/*
 * Elenco delle zone controllate.
 *
 * L'ordine e importante per tutto il progetto:
 * 0 = Camera
 * 1 = Sala
 * 2 = Open-space
 *
 * La configurazione SONOFF associa a ciascuna zona sensore, TRV e serranda.
 */
static climate_zone_t zones[] = {
    {.name = "Camera", .temperature = 22.4f, .setpoint = 23.0f, .mode = ZONE_AUTO},
    {.name = "Sala", .temperature = 23.1f, .setpoint = 23.5f, .mode = ZONE_AUTO},
    {.name = "Open-space", .temperature = 22.8f, .setpoint = 23.0f, .mode = ZONE_AUTO},
};

/* Richiesta immediata delle zone, usata per regolare il setpoint LG. */
static bool machine_active;
static size_t machine_hold_zone;
static bool last_damper_hold_enabled = true;

void climate_init(void)
{
    machine_active = false;
    machine_hold_zone = 0;

    // Applica subito la logica iniziale alle zone.
    climate_update_control();
    ESP_LOGI(TAG, "Climate model initialized");
}

size_t climate_zone_count(void)
{
    // Calcola quante zone ci sono nell'array zones.
    return sizeof(zones) / sizeof(zones[0]);
}

climate_zone_t *climate_zone_at(size_t index)
{
    // Restituisce il puntatore alla zona richiesta, oppure NULL se non esiste.
    if (index >= climate_zone_count()) {
        return NULL;
    }

    return &zones[index];
}

const char *climate_zone_state_text(zone_mode_t mode)
{
    switch (mode) {
    case ZONE_OPEN:
    case ZONE_CLOSED:
        return "MANUALE";
    case ZONE_AUTO:
    default:
        return "AUTO";
    }
}

const char *climate_damper_state_text(damper_state_t state)
{
    return state == DAMPER_OPEN ? "Aperta" : "Chiusa";
}

const char *climate_system_mode_text(system_mode_t mode)
{
    switch (mode) {
    case SYSTEM_HEATING:
        return "Inverno";
    case SYSTEM_OFF:
        return "OFF";
    case SYSTEM_DRY:
        return "Deumidificazione";
    case SYSTEM_FAN:
        return "Ventilazione";
    case SYSTEM_AUTO:
        return "Auto";
    case SYSTEM_COOLING:
    default:
        return "Estate";
    }
}

void climate_adjust_setpoint(climate_zone_t *zone, float delta)
{
    if (zone == NULL) {
        return;
    }

    /*
     * Modifica il setpoint della stanza.
     * I limiti 16-30 C evitano valori impossibili o inseriti per errore.
     */
    zone->setpoint += delta;
    if (zone->setpoint < 16.0f) {
        zone->setpoint = 16.0f;
    } else if (zone->setpoint > 30.0f) {
        zone->setpoint = 30.0f;
    }

    climate_update_control();
}

void climate_set_zone_mode(climate_zone_t *zone, zone_mode_t mode)
{
    if (zone == NULL) {
        return;
    }

    /*
     * Modo stanza:
     * - AUTO: decide la logica temperatura
     * - OPEN: serranda forzata aperta
     * - CLOSED: serranda forzata chiusa
     */
    zone->mode = mode;
    climate_update_control();
    ESP_LOGI(TAG, "%s -> %s", zone->name, climate_zone_state_text(zone->mode));
}

void climate_set_zone_temperature(size_t index, float temperature)
{
    // Chiamata dalla sorgente ambiente SONOFF Zigbee configurata per la zona.
    climate_zone_t *zone = climate_zone_at(index);
    if (zone == NULL) {
        return;
    }

    zone->temperature = temperature;
    climate_update_control();
}

void climate_set_system_mode(system_mode_t mode)
{
    // Cambia il modo globale dell'impianto e ricalcola tutte le serrande.
    system_mode = mode;
    climate_update_control();
    ESP_LOGI(TAG, "System mode -> %s", climate_system_mode_text(system_mode));
}

system_mode_t climate_get_system_mode(void)
{
    return system_mode;
}

void climate_update_control(void)
{
    /*
     * Cuore della logica clima.
     *
     * Per ogni zona:
     * 1. Decide se quella stanza richiede aria calda/fredda (demand).
     * 2. Decide se la serranda deve stare aperta o chiusa (damper).
     *
     * In modo automatico la serranda segue demand.
     * In manuale la serranda segue il comando utente.
     * In OFF viene sempre chiusa.
     */
    bool desired_open[sizeof(zones) / sizeof(zones[0])] = {false};
    size_t desired_open_count = 0;
    size_t preferred_hold_zone = machine_hold_zone;
    bool preferred_hold_selected = false;

    for (size_t i = 0; i < climate_zone_count(); i++) {
        climate_zone_t *zone = &zones[i];

        if (system_mode == SYSTEM_OFF) {
            zone->demand = false;
        } else if (system_mode == SYSTEM_COOLING) {
            if (zone->demand) {
                zone->demand = zone->temperature > zone->setpoint;
            } else {
                zone->demand = zone->temperature > zone->setpoint + CONTROL_HYSTERESIS_C;
            }
        } else if (system_mode == SYSTEM_HEATING) {
            if (zone->demand) {
                zone->demand = zone->temperature < zone->setpoint;
            } else {
                zone->demand = zone->temperature < zone->setpoint - CONTROL_HYSTERESIS_C;
            }
        } else {
            /*
             * Deumidificazione, ventilazione e automatico non hanno una
             * direzione termica deducibile dal sensore ambiente. In questi modi le
             * zone automatiche restano disponibili al flusso d'aria; i
             * comandi manuali APERTA/CHIUSA continuano ad avere priorita.
             */
            zone->demand = zone->mode == ZONE_AUTO;
        }

        if (system_mode != SYSTEM_OFF) {
            if (zone->mode == ZONE_OPEN) {
                desired_open[i] = true;
            } else if (zone->mode == ZONE_AUTO && zone->demand) {
                desired_open[i] = true;
            }
        }

        if (desired_open[i]) {
            desired_open_count++;

            if (!preferred_hold_selected || zone->damper == DAMPER_OPEN) {
                preferred_hold_zone = i;
                preferred_hold_selected = true;
            }
        }
    }

    /* Il bus LG gestisce direttamente la richiesta, senza i vecchi ritardi R7. */
    machine_active = desired_open_count > 0;
    if (machine_active) {
        machine_hold_zone = preferred_hold_zone;
    }

    /* Applica prima le richieste normali delle zone. */
    for (size_t i = 0; i < climate_zone_count(); i++) {
        zones[i].damper = desired_open[i] ? DAMPER_OPEN : DAMPER_CLOSED;
    }

    /*
     * Il ventilatore della macchina LG non si arresta completamente ma
     * continua a girare al minimo. Finche l'impianto non e esplicitamente
     * in OFF deve quindi rimanere sempre una via d'aria: quando non ci sono
     * richieste conserviamo aperta l'ultima serranda utilizzata.
     */
    bool hold_last_damper = last_damper_hold_enabled &&
                            desired_open_count == 0 &&
                            system_mode != SYSTEM_OFF;
    if (hold_last_damper && machine_hold_zone < climate_zone_count()) {
        zones[machine_hold_zone].damper = DAMPER_OPEN;
    }
}

bool climate_machine_required(void)
{
    /* Restituisce immediatamente se almeno una zona richiede trattamento. */
    climate_update_control();
    return machine_active;
}

void climate_set_last_damper_hold(bool enabled)
{
    if (last_damper_hold_enabled == enabled) {
        return;
    }

    last_damper_hold_enabled = enabled;
    climate_update_control();
    ESP_LOGI(TAG, "Last damper hold -> %s", enabled ? "ENABLED" : "DISABLED");
}
