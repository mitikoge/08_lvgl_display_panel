#include "ui.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "lvgl.h"
#include "esp_log.h"

#include "climate.h"
#include "display_power.h"
#include "lg_bus.h"
#include "modbus_relay.h"
#include "rtc_time.h"
#include "shelly.h"
#include "sonoff_zigbee.h"
#include "storage.h"
#include "trv_schedule.h"
#include "trv_schedule_transport.h"
#include "wifi_web.h"

LV_IMAGE_DECLARE(treimpianti_logo);

typedef enum {
    PAGE_HOME,
    PAGE_CLIMA,
    PAGE_TAPPARELLE,
    PAGE_LUCI,
    PAGE_WIFI_WEB,
    PAGE_SETUP,
} page_t;

typedef enum {
    CLIMATE_MACHINE,
    CLIMATE_DAMPERS,
    CLIMATE_THERMOSTATICS,
} climate_section_t;

typedef enum {
    INSTALLER_SENSORS,
    INSTALLER_SHELLY,
    INSTALLER_WIFI,
    INSTALLER_DISPLAY,
    INSTALLER_RELAY,
    INSTALLER_DATETIME,
} installer_section_t;

typedef enum {
    ZONE_SETUP_SENSOR,
    ZONE_SETUP_TRV,
    ZONE_SETUP_DAMPER,
} zone_setup_field_t;

typedef struct {
    size_t zone_index;
    zone_setup_field_t field;
} zone_setup_action_t;

typedef struct {
    size_t zone_index;
    int8_t half_degree_steps;
} trv_setpoint_action_t;

typedef struct {
    size_t zone_index;
} trv_schedule_zone_action_t;

typedef struct {
    size_t day_index;
} trv_schedule_day_action_t;

typedef struct {
    size_t band_index;
} trv_schedule_band_action_t;

typedef struct {
    lv_obj_t *ambient_label;
    lv_obj_t *sensor_battery_label;
    lv_obj_t *setpoint_label;
    lv_obj_t *trv_battery_label;
    lv_obj_t *minus_button;
    lv_obj_t *plus_button;
    lv_obj_t *schedule_button;
    lv_obj_t *schedule_icon_parts[4];
} trv_zone_view_t;

typedef struct {
    shelly_device_type_t type;
    size_t index;
} shelly_config_action_t;

typedef struct {
    climate_zone_t *zone;
    lv_obj_t *temp_label;
    lv_obj_t *set_label;
    lv_obj_t *state_label;
    lv_obj_t *damper_label;
    lv_obj_t *countdown_bar;
    lv_obj_t *minus_button;
    lv_obj_t *plus_button;
    lv_obj_t *auto_button;
    lv_obj_t *toggle_button;
    lv_obj_t *transition_led;
    bool transition_led_blinking;
} zone_view_t;

typedef struct {
    size_t index;
    const char *command;
} shelly_cover_action_t;

typedef struct {
    size_t index;
    lv_obj_t *slider;
    lv_obj_t *value_label;
    lv_obj_t *toggle;
} shelly_dimmer_slider_t;

static lv_obj_t *content;
static lv_obj_t *machine_label;
static lv_obj_t *system_mode_label;
static lv_obj_t *thermostat_room_temp_label;
static lv_obj_t *thermostat_power_label;
static lv_obj_t *thermostat_power_led;
static lv_obj_t *thermostat_power_button;
static lv_obj_t *thermostat_setpoint_label;
static lv_obj_t *thermostat_current_mode_label;
static lv_obj_t *thermostat_lg_command_label;
static lv_obj_t *thermostat_control_button;
static lv_obj_t *thermostat_mode_buttons[5];
static lv_obj_t *thermostat_fan_levels[5];
static lv_obj_t *thermostat_fan_value_label;
static lv_obj_t *thermostat_lin_status_label;
static lv_obj_t *clima_nav;
static lv_obj_t *tapp_nav;
static lv_obj_t *luci_nav;
static lv_obj_t *wifi_web_nav;
static lv_obj_t *setup_nav;
static lv_obj_t *home_nav;
static lv_obj_t *installer_scan_button;
static lv_obj_t *trv_global_shutdown_button;
static lv_obj_t *trv_global_shutdown_icon_parts[8];
static lv_obj_t *home_time_label;
static lv_obj_t *home_date_label;
static lv_obj_t *home_weekday_label;
static lv_obj_t *home_status_label;
static lv_obj_t *home_internet_label;
static page_t active_page = PAGE_HOME;
static page_t last_page = PAGE_CLIMA;
static climate_section_t climate_section = CLIMATE_MACHINE;
static zone_view_t zone_views[3];
static trv_zone_view_t trv_zone_views[SONOFF_ZIGBEE_ZONE_COUNT];
static trv_setpoint_action_t trv_setpoint_actions[SONOFF_ZIGBEE_ZONE_COUNT][2];
static trv_schedule_zone_action_t trv_schedule_zone_actions[TRV_SCHEDULE_ZONE_COUNT];
static trv_schedule_day_action_t trv_schedule_day_actions[TRV_SCHEDULE_DAY_COUNT];
static trv_schedule_band_action_t trv_schedule_band_actions[TRV_SCHEDULE_MAX_BANDS];
static bool trv_schedule_page_open;
static size_t trv_schedule_zone_index;
static size_t trv_schedule_day_index;
static bool trv_schedule_clipboard_valid;
static trv_schedule_day_t trv_schedule_clipboard;
static lv_obj_t *trv_schedule_popup;
static lv_obj_t *trv_schedule_start_roller;
static lv_obj_t *trv_schedule_end_roller;
static lv_obj_t *trv_schedule_temperature_roller;
static lv_obj_t *trv_schedule_popup_status;
static lv_obj_t *trv_schedule_manual_button;
static lv_obj_t *trv_schedule_auto_button;
static size_t trv_schedule_edit_band;
static lv_obj_t *relay_state_labels[MODBUS_RELAY_COUNT];
static lv_obj_t *wifi_status_label;
static lv_obj_t *wifi_ip_label;
static lv_obj_t *wifi_ap_label;
static lv_obj_t *wifi_web_label;
static shelly_cover_action_t shelly_cover_actions[5][3];
static lv_obj_t *shelly_cover_status_labels[5];
static shelly_dimmer_slider_t shelly_dimmer_sliders[2];
static lv_obj_t *shelly_switch_buttons[3];
static zone_setup_action_t zone_setup_actions[SONOFF_ZIGBEE_ZONE_COUNT][3];
static sonoff_zigbee_zone_config_t installer_zone_configs[SONOFF_ZIGBEE_ZONE_COUNT];
static bool installer_zone_setup_ready;
static bool installer_zone_dirty;
static bool trv_global_shutdown_active;
static shelly_config_action_t shelly_config_actions[5];
static installer_section_t installer_section = INSTALLER_SENSORS;
static bool installer_shelly_covers = true;
static bool installer_unlocked;
static char installer_pin[6];
static size_t installer_pin_length;
static lv_obj_t *installer_pin_label;
static lv_obj_t *installer_status_label;
static shelly_device_type_t pending_shelly_type;
static size_t pending_shelly_index;
static char installer_ip[16];
static lv_obj_t *installer_ip_label;
static lv_obj_t *brightness_value_label;
static lv_obj_t *wifi_ssid_textarea;
static lv_obj_t *wifi_password_textarea;
static lv_obj_t *wifi_keyboard;
static lv_obj_t *datetime_date_label;
static lv_obj_t *datetime_time_label;
static lv_obj_t *datetime_weekday_label;
static lv_obj_t *datetime_status_label;
static lv_obj_t *datetime_day_roller;
static lv_obj_t *datetime_month_roller;
static lv_obj_t *datetime_year_roller;
static lv_obj_t *datetime_hour_roller;
static lv_obj_t *datetime_minute_roller;
static const char *TAG = "ui";

static const int32_t CONTENT_WIDTH = 1024;
static const int32_t CONTENT_CENTER_OFFSET_X = -18;
static const uint32_t HOME_AUTO_RETURN_TIMEOUT_MS = 10U * 60U * 1000U;
static const char *const TRV_GLOBAL_SETPOINT_KEYS[SONOFF_ZIGBEE_ZONE_COUNT] = {
    "trv_off_cam",
    "trv_off_sala",
    "trv_off_open",
    "trv_off_bagno",
};
static const char *const TRV_GLOBAL_MODE_KEYS[SONOFF_ZIGBEE_ZONE_COUNT] = {
    "trv_mode_cam",
    "trv_mode_sala",
    "trv_mode_open",
    "trv_mode_bagno",
};
static const char *const TRV_GLOBAL_ACTIVE_KEY = "trv_all_off";

static const char *thermostatic_zone_name(size_t zone_index)
{
    climate_zone_t *zone = climate_zone_at(zone_index);
    if (zone != NULL) {
        return zone->name;
    }
    return zone_index == SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT ? "Bagno" : "Zona";
}

static void show_installer_login(void);
static void show_installer_page(void);
static void installer_prepare_zone_assignments(void);
static void show_shelly_ip_editor(shelly_device_type_t type, size_t index);
static void show_clima_page(void);
static void show_tapparelle_page(void);
static void show_luci_page(void);
static void show_wifi_web_page(void);
static void show_trv_schedule_page(void);
static void show_active_page(void);
static void datetime_update_current_labels(void);
static void home_update_clock(void);

static int32_t centered_x(int32_t width)
{
    return ((CONTENT_WIDTH - width) / 2) + CONTENT_CENTER_OFFSET_X;
}

static lv_obj_t *make_label(lv_obj_t *parent, const char *text, int32_t font_size, uint32_t color)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    if (font_size >= 26) {
        lv_obj_set_style_text_font(label, &lv_font_montserrat_26, 0);
    } else if (font_size <= 16) {
        lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
    } else {
        lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    }
    return label;
}

static void transition_led_opa_anim_cb(void *obj, int32_t value)
{
    lv_obj_set_style_bg_opa((lv_obj_t *)obj, (lv_opa_t)value, 0);
}

static void style_button(lv_obj_t *btn, uint32_t bg, uint32_t fg)
{
    lv_obj_set_style_bg_color(btn, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x222222), 0);
    lv_obj_set_style_border_width(btn, 2, 0);
    lv_obj_set_style_radius(btn, 6, 0);
    lv_obj_set_style_text_color(btn, lv_color_hex(fg), 0);
}

static lv_obj_t *make_button(lv_obj_t *parent, const char *text, int32_t w, int32_t h)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_size(btn, w, h);
    style_button(btn, 0xE7E9ED, 0x111111);

    lv_obj_t *label = lv_label_create(btn);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_center(label);
    return btn;
}

static lv_obj_t *make_small_button(lv_obj_t *parent, const char *text, int32_t w, int32_t h)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_size(btn, w, h);
    style_button(btn, 0xE7E9ED, 0x111111);

    lv_obj_t *label = lv_label_create(btn);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_center(label);
    return btn;
}

static void format_shelly_cover_status(size_t index, char *text, size_t text_size)
{
    const shelly_cover_status_t *cover = shelly_cover_at(index);
    if (cover == NULL || !cover->configured) {
        snprintf(text, text_size, "Non configurata");
    } else if (cover->position_valid) {
        snprintf(text, text_size, "%s %d%%", shelly_cover_state_text(cover->state), cover->position);
    } else {
        snprintf(text, text_size, "%s", shelly_cover_state_text(cover->state));
    }
}

static system_mode_t climate_mode_from_lg(lg_mode_t mode)
{
    switch (mode) {
    case LG_MODE_HEAT:
        return SYSTEM_HEATING;
    case LG_MODE_DRY:
        return SYSTEM_DRY;
    case LG_MODE_FAN:
        return SYSTEM_FAN;
    case LG_MODE_AUTO:
        return SYSTEM_AUTO;
    case LG_MODE_COOL:
    default:
        return SYSTEM_COOLING;
    }
}

static void update_battery_indicator(lv_obj_t *label, bool battery_valid,
                                     uint8_t battery_percent)
{
    if (label == NULL) {
        return;
    }
    /*
     * I dispositivi Zigbee a batteria possono restare silenziosi a lungo.
     * Il timeout di disponibilita non rende obsoleta l'ultima percentuale
     * ricevuta: mantienila visibile finche il dispositivo non ne pubblica
     * una nuova. Prima della prima lettura mostra soltanto lo stato ignoto.
     */
    if (!battery_valid) {
        lv_label_set_text(label, LV_SYMBOL_BATTERY_EMPTY);
        lv_obj_set_style_text_color(label, lv_color_hex(0x9EA7B0), 0);
        return;
    }

    const char *symbol = LV_SYMBOL_BATTERY_EMPTY;
    uint32_t color = 0xC62828;
    if (battery_percent >= 76) {
        symbol = LV_SYMBOL_BATTERY_FULL;
        color = 0x2E7D32;
    } else if (battery_percent >= 51) {
        symbol = LV_SYMBOL_BATTERY_3;
        color = 0x2E7D32;
    } else if (battery_percent >= 26) {
        symbol = LV_SYMBOL_BATTERY_2;
        color = 0xEF6C00;
    } else if (battery_percent >= 1) {
        symbol = LV_SYMBOL_BATTERY_1;
        color = 0xC62828;
    }
    lv_label_set_text(label, symbol);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
}

static void update_trv_schedule_button_style(const trv_zone_view_t *view,
                                             bool is_auto)
{
    if (view == NULL || view->schedule_button == NULL) {
        return;
    }

    uint32_t bg = is_auto ? 0x2E7D32 : 0xE7E9ED;
    uint32_t fg = is_auto ? 0xFFFFFF : 0x2C3E50;
    style_button(view->schedule_button, bg, fg);
    if (view->schedule_icon_parts[0] != NULL) {
        lv_obj_set_style_border_color(view->schedule_icon_parts[0],
                                      lv_color_hex(fg), 0);
    }
    for (size_t part = 1; part < 4; part++) {
        if (view->schedule_icon_parts[part] != NULL) {
            lv_obj_set_style_bg_color(view->schedule_icon_parts[part],
                                      lv_color_hex(fg), 0);
        }
    }
}

static void update_trv_schedule_mode_controls(void)
{
    if (trv_schedule_manual_button == NULL || trv_schedule_auto_button == NULL) {
        return;
    }

    trv_schedule_mode_t current_mode = TRV_SCHEDULE_MODE_MANUAL;
    bool known = false;
    bool enabled = false;
    bool have_state = trv_schedule_get_mode(trv_schedule_zone_index, &current_mode,
                                            &known, &enabled) == ESP_OK;
    lv_obj_t *buttons[] = {trv_schedule_manual_button, trv_schedule_auto_button};
    trv_schedule_mode_t modes[] = {TRV_SCHEDULE_MODE_MANUAL, TRV_SCHEDULE_MODE_AUTO};
    for (size_t i = 0; i < 2; i++) {
        if (!enabled) {
            lv_obj_add_state(buttons[i], LV_STATE_DISABLED);
            style_button(buttons[i], 0xD9DDE2, 0x777777);
        } else {
            lv_obj_remove_state(buttons[i], LV_STATE_DISABLED);
            bool active = have_state && known && current_mode == modes[i];
            style_button(buttons[i], active ? 0x2E7D32 : 0xE7E9ED,
                         active ? 0xFFFFFF : 0x111111);
        }
    }
}

void ui_refresh(void)
{
    char text[48];

    if (active_page != PAGE_HOME &&
        display_power_get_inactive_time() >= HOME_AUTO_RETURN_TIMEOUT_MS) {
        last_page = active_page;
        active_page = PAGE_HOME;
        show_active_page();
        return;
    }

    /*
     * Questa funzione aggiorna solo gli oggetti LVGL.
     * La comunicazione RS485 viene gestita dal ciclo principale prima di
     * acquisire il lock del display, cosi il touch non resta bloccato mentre
     * la UART aspetta la risposta della scheda rele.
     */
    climate_update_control();

    size_t countdown_zone = 0;
    uint32_t countdown_remaining_ms = 0;
    uint32_t countdown_total_ms = 0;
    bool countdown_active = lg_bus_get_manual_shutdown_countdown(
        &countdown_zone, &countdown_remaining_ms, &countdown_total_ms);
    bool manual_lg = !lg_bus_climate_control_enabled();

    for (size_t i = 0; i < climate_zone_count() && i < sizeof(zone_views) / sizeof(zone_views[0]); i++) {
        zone_view_t *view = &zone_views[i];
        if (view->zone == NULL) {
            continue;
        }

        snprintf(text, sizeof(text), "%.1f C", view->zone->temperature);
        lv_label_set_text(view->temp_label, text);

        snprintf(text, sizeof(text), "Set %.1f C", view->zone->setpoint);
        lv_label_set_text(view->set_label, text);

        snprintf(text, sizeof(text), "Modo: %s", climate_zone_state_text(view->zone->mode));
        lv_label_set_text(view->state_label, text);

        size_t open_relay = i * 2;
        size_t close_relay = open_relay + 1;
        bool opening = modbus_relay_get_state(open_relay);
        bool closing = modbus_relay_get_state(close_relay);
        bool transition_pending = modbus_relay_damper_transition_pending(i);
        if (transition_pending) {
            opening = view->zone->damper == DAMPER_OPEN;
            closing = view->zone->damper == DAMPER_CLOSED;
        }

        if (opening) {
            snprintf(text, sizeof(text), "Serranda: IN APERTURA");
        } else if (closing) {
            snprintf(text, sizeof(text), "Serranda: IN CHIUSURA");
        } else {
            snprintf(text, sizeof(text), "Serranda: %s",
                     climate_damper_state_text(view->zone->damper));
        }
        lv_label_set_text(view->damper_label, text);
        lv_obj_set_style_text_color(view->damper_label,
                                    lv_color_hex((opening || closing) ? 0xEF6C00 :
                                                 view->zone->damper == DAMPER_OPEN ?
                                                 0x2E7D32 : 0xC62828),
                                    0);

        if (view->toggle_button != NULL) {
            bool action_is_close = view->zone->damper == DAMPER_OPEN;
            lv_obj_t *label = lv_obj_get_child(view->toggle_button, 0);
            if (label != NULL) {
                lv_label_set_text(label, action_is_close ? "CHIUDI" : "APRI");
            }
            style_button(view->toggle_button,
                         action_is_close ? 0xC62828 : 0x2E7D32,
                         0xFFFFFF);
        }

        if (view->transition_led != NULL) {
            bool moving = opening || closing;
            if (moving) {
                lv_obj_set_style_bg_color(view->transition_led,
                                          lv_color_hex(opening ? 0x2E7D32 : 0xC62828), 0);
                lv_obj_clear_flag(view->transition_led, LV_OBJ_FLAG_HIDDEN);
                if (!view->transition_led_blinking) {
                    lv_anim_t blink;
                    lv_anim_init(&blink);
                    lv_anim_set_var(&blink, view->transition_led);
                    lv_anim_set_exec_cb(&blink, transition_led_opa_anim_cb);
                    lv_anim_set_values(&blink, LV_OPA_20, LV_OPA_COVER);
                    lv_anim_set_duration(&blink, 350);
                    lv_anim_set_playback_duration(&blink, 350);
                    lv_anim_set_repeat_count(&blink, LV_ANIM_REPEAT_INFINITE);
                    lv_anim_start(&blink);
                    view->transition_led_blinking = true;
                }
            } else {
                if (view->transition_led_blinking) {
                    lv_anim_delete(view->transition_led, transition_led_opa_anim_cb);
                    view->transition_led_blinking = false;
                }
                lv_obj_add_flag(view->transition_led, LV_OBJ_FLAG_HIDDEN);
            }
        }

        if (view->countdown_bar != NULL) {
            if (countdown_active && countdown_zone == i) {
                uint32_t remaining_s = (countdown_remaining_ms + 999U) / 1000U;
                uint32_t total_s = (countdown_total_ms + 999U) / 1000U;
                lv_bar_set_range(view->countdown_bar, 0, (int32_t)total_s);
                lv_bar_set_value(view->countdown_bar, (int32_t)remaining_s, LV_ANIM_ON);
                lv_obj_clear_flag(view->countdown_bar, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(view->countdown_bar, LV_OBJ_FLAG_HIDDEN);
            }
        }

        lv_obj_t *automatic_controls[] = {
            view->minus_button,
            view->plus_button,
            view->auto_button,
        };
        for (size_t control = 0;
             control < sizeof(automatic_controls) / sizeof(automatic_controls[0]);
             control++) {
            if (automatic_controls[control] == NULL) {
                continue;
            }
            if (manual_lg) {
                lv_obj_add_flag(automatic_controls[control], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_clear_flag(automatic_controls[control], LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        trv_zone_view_t *view = &trv_zone_views[i];
        if (view->ambient_label == NULL || view->setpoint_label == NULL) {
            continue;
        }

        sonoff_zigbee_zone_state_t state = {0};
        bool have_state = sonoff_zigbee_get_zone_state(i, &state) == ESP_OK;
        bool internal_sensor_zone = i >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT;
        bool temperature_valid = internal_sensor_zone
            ? have_state && state.trv_local_temperature_valid
            : have_state && state.ambient_temperature_valid;
        float displayed_temperature = internal_sensor_zone
            ? state.trv_local_temperature_c : state.ambient_temperature_c;
        if (temperature_valid) {
            snprintf(text, sizeof(text), "%.1f C", (double)displayed_temperature);
            lv_label_set_text(view->ambient_label, text);
            lv_obj_set_style_text_color(view->ambient_label,
                                        lv_color_hex((internal_sensor_zone
                                            ? state.trv_online : state.sensor_online)
                                            ? 0x1F5E9E : 0x65717D), 0);
        } else {
            lv_label_set_text(view->ambient_label, "--.- C");
            lv_obj_set_style_text_color(view->ambient_label, lv_color_hex(0x9EA7B0), 0);
        }
        if (internal_sensor_zone) {
            lv_label_set_text(view->sensor_battery_label, "INT.");
            lv_obj_set_style_text_color(view->sensor_battery_label,
                                        lv_color_hex(0x65717D), 0);
        } else {
            update_battery_indicator(view->sensor_battery_label,
                                     have_state && state.sensor_battery_valid,
                                     have_state ? state.sensor_battery_percent : 0);
        }

        bool setpoint_available = have_state && state.trv_setpoint_valid;
        bool trv_off = have_state && (state.trv_system_mode_valid
            ? state.trv_system_mode == SONOFF_TRV_SYSTEM_MODE_OFF
            : state.trv_power_valid && !state.trv_power);
        if (trv_off) {
            lv_label_set_text(view->setpoint_label, "OFF");
            lv_obj_set_style_text_color(view->setpoint_label,
                                        lv_color_hex(0xC62828), 0);
        } else if (setpoint_available) {
            snprintf(text, sizeof(text), "%.1f C", (double)state.trv_setpoint_c);
            lv_label_set_text(view->setpoint_label, text);
            lv_obj_set_style_text_color(view->setpoint_label,
                                        lv_color_hex(state.trv_online ? 0x111111 : 0x9EA7B0), 0);
        } else {
            lv_label_set_text(view->setpoint_label, "--.- C");
            lv_obj_set_style_text_color(view->setpoint_label, lv_color_hex(0x9EA7B0), 0);
        }
        update_battery_indicator(view->trv_battery_label,
                                 have_state && state.trv_battery_valid,
                                 have_state ? state.trv_battery_percent : 0);

        bool controls_enabled = setpoint_available && state.trv_online &&
                                state.trv_ieee_address != 0;
        lv_obj_t *controls[] = {view->minus_button, view->plus_button};
        for (size_t control = 0; control < 2; control++) {
            if (controls_enabled) {
                lv_obj_remove_state(controls[control], LV_STATE_DISABLED);
                style_button(controls[control], 0x455A64, 0xFFFFFF);
            } else {
                lv_obj_add_state(controls[control], LV_STATE_DISABLED);
                style_button(controls[control], 0xD9DDE2, 0x777777);
            }
        }
        bool schedule_auto = trv_schedule_is_auto(i);
        update_trv_schedule_button_style(view, schedule_auto);
    }

    update_trv_schedule_mode_controls();

    bool machine_on = climate_machine_required();
    lg_bus_status_t lg_status;
    bool lg_ready = lg_bus_get_status(&lg_status) == ESP_OK;

    /* Anche un cambio effettuato dal comando LG viene riportato alle zone. */
    if (lg_ready && lg_status.online) {
        system_mode_t confirmed_mode = climate_mode_from_lg(lg_status.mode);
        if (confirmed_mode != climate_get_system_mode()) {
            climate_set_system_mode(confirmed_mode);
        }
    }

    if (thermostat_room_temp_label != NULL) {
        if (lg_ready && lg_status.room_temperature_valid) {
            snprintf(text, sizeof(text), "%.1f C",
                     (double)lg_status.room_temperature);
            lv_label_set_text(thermostat_room_temp_label, text);
        } else {
            lv_label_set_text(thermostat_room_temp_label, "--.- C");
        }
    }

    if (thermostat_power_label != NULL && thermostat_power_led != NULL) {
        bool lg_power_on = lg_ready && lg_status.power_on;
        static uint32_t last_lg_rx_shown_ms;
        bool new_lg_frame = lg_ready && lg_status.last_rx_ms != 0 &&
                            lg_status.last_rx_ms != last_lg_rx_shown_ms;

        if (new_lg_frame) {
            last_lg_rx_shown_ms = lg_status.last_rx_ms;
            ESP_LOGI(TAG,
                     "LG UI update: power=%s mode=%s fan=%s set=%u rx=%lu ms",
                     lg_status.power_on ? "ON" : "OFF",
                     lg_bus_mode_text(lg_status.mode),
                     lg_bus_fan_text(lg_status.fan),
                     (unsigned)lg_status.set_temperature,
                     (unsigned long)lg_status.last_rx_ms);
        }

        lv_label_set_text(thermostat_power_label, lg_power_on ? "ACCESA" : "SPENTA");
        lv_obj_set_style_text_color(thermostat_power_label,
                                    lv_color_hex(lg_power_on ? 0x2E7D32 : 0xC62828), 0);
        lv_obj_set_style_bg_color(thermostat_power_led,
                                  lv_color_hex(lg_power_on ? 0x2E7D32 : 0x9EA7B0), 0);
        lv_obj_set_style_bg_opa(thermostat_power_led, LV_OPA_COVER, 0);

        if (thermostat_power_button != NULL) {
            style_button(thermostat_power_button,
                         lg_power_on ? 0x2E7D32 : 0x455A64, 0xFFFFFF);
        }

        bool automatic_control = lg_bus_climate_control_enabled();
        if (thermostat_setpoint_label != NULL) {
            if (automatic_control && climate_zone_count() > 0) {
                float total = 0.0f;
                for (size_t i = 0; i < climate_zone_count(); i++) {
                    climate_zone_t *zone = climate_zone_at(i);
                    if (zone != NULL) {
                        total += zone->setpoint;
                    }
                }
                snprintf(text, sizeof(text), "%.0f C",
                         (double)(total / (float)climate_zone_count()));
            } else if (lg_ready) {
                snprintf(text, sizeof(text), "%u.0 C", (unsigned)lg_status.set_temperature);
            } else {
                snprintf(text, sizeof(text), "--.- C");
            }
            lv_label_set_text(thermostat_setpoint_label, text);
        }

        if (thermostat_lg_command_label != NULL) {
            if (lg_ready) {
                snprintf(text, sizeof(text), "COMANDO LG: %u C",
                         (unsigned)lg_status.set_temperature);
            } else {
                snprintf(text, sizeof(text), "COMANDO LG: --");
            }
            lv_label_set_text(thermostat_lg_command_label, text);
        }

        if (thermostat_control_button != NULL) {
            lv_obj_t *label = lv_obj_get_child(thermostat_control_button, 0);
            if (label != NULL) {
                lv_label_set_text(label, automatic_control ? "AUTO ZONE" : "MANUALE LG");
            }
            style_button(thermostat_control_button,
                         automatic_control ? 0x2E7D32 : 0xEF6C00, 0xFFFFFF);
        }

        if (thermostat_current_mode_label != NULL) {
            snprintf(text, sizeof(text), "MODO: %s",
                     lg_ready ? lg_bus_mode_text(lg_status.mode) :
                                climate_system_mode_text(climate_get_system_mode()));
            lv_label_set_text(thermostat_current_mode_label, text);
        }

        static const uint32_t mode_colors[5] = {
            0x1565C0, 0x00897B, 0x0277BD, 0x546E7A, 0xEF6C00,
        };
        if (lg_ready) {
            for (size_t i = 0; i < 5; i++) {
                if (thermostat_mode_buttons[i] != NULL) {
                    bool active = i == (size_t)lg_status.mode;
                    style_button(thermostat_mode_buttons[i],
                                 active ? mode_colors[i] : 0xEEF1F4,
                                 active ? 0xFFFFFF : 0x455A64);
                }
            }

            size_t active_levels = (size_t)lg_status.fan + 1;
            for (size_t i = 0; i < 5; i++) {
                if (thermostat_fan_levels[i] != NULL) {
                    lv_obj_set_style_bg_color(thermostat_fan_levels[i],
                                              lv_color_hex(i < active_levels ? 0x1F5E9E : 0xD5DAE0), 0);
                }
            }

            if (thermostat_fan_value_label != NULL) {
                snprintf(text, sizeof(text), "%s - LIVELLO %u",
                         lg_bus_fan_text(lg_status.fan),
                         (unsigned)active_levels);
                lv_label_set_text(thermostat_fan_value_label, text);
            }
        }

        if (thermostat_lin_status_label != NULL) {
            bool online = lg_ready && lg_status.online;
            lv_label_set_text(thermostat_lin_status_label,
                              online ? "LIN: ONLINE" : "LIN: OFFLINE");
            lv_obj_set_style_text_color(thermostat_lin_status_label,
                                        lv_color_hex(online ? 0x2E7D32 : 0xC62828), 0);
        }

        if (new_lg_frame) {
            lv_obj_invalidate(content);
        }
    }

    if (machine_label != NULL) {
        lv_label_set_text(machine_label, machine_on ? "Macchina: ON" : "Macchina: OFF");
    }

    if (system_mode_label != NULL) {
        snprintf(text, sizeof(text), "Modo impianto: %s", climate_system_mode_text(climate_get_system_mode()));
        lv_label_set_text(system_mode_label, text);
        lv_obj_set_style_text_color(system_mode_label,
                                    lv_color_hex(climate_get_system_mode() == SYSTEM_OFF ? 0xC62828 : 0x1565C0),
                                    0);
    }

    for (size_t i = 0; i < MODBUS_RELAY_COUNT; i++) {
        if (relay_state_labels[i] == NULL) {
            continue;
        }

        bool active = modbus_relay_get_state(i);
        lv_label_set_text(relay_state_labels[i], active ? "ON" : "OFF");
        lv_obj_set_style_text_color(relay_state_labels[i], lv_color_hex(active ? 0x2E7D32 : 0xC62828), 0);
    }

    for (size_t i = 0; i < sizeof(shelly_dimmer_sliders) / sizeof(shelly_dimmer_sliders[0]); i++) {
        shelly_dimmer_slider_t *view = &shelly_dimmer_sliders[i];
        const shelly_dimmer_status_t *dimmer = shelly_dimmer_at(i);
        if (view->slider == NULL || view->value_label == NULL || view->toggle == NULL || dimmer == NULL) {
            continue;
        }

        if (!lv_obj_has_state(view->slider, LV_STATE_PRESSED)) {
            lv_slider_set_value(view->slider, dimmer->brightness, LV_ANIM_OFF);
            snprintf(text, sizeof(text), "%d%%", dimmer->brightness);
            lv_label_set_text(view->value_label, text);
        }

        lv_obj_t *toggle_label = lv_obj_get_child(view->toggle, 0);
        if (toggle_label != NULL) {
            lv_label_set_text(toggle_label, dimmer->on ? "ON" : "OFF");
        }
        style_button(view->toggle, dimmer->on ? 0x2E7D32 : 0x455A64, 0xFFFFFF);
    }

    for (size_t i = 0; i < sizeof(shelly_switch_buttons) / sizeof(shelly_switch_buttons[0]); i++) {
        lv_obj_t *button = shelly_switch_buttons[i];
        const shelly_switch_status_t *sw = shelly_switch_at(i);
        if (button == NULL || sw == NULL) {
            continue;
        }
        lv_obj_t *label = lv_obj_get_child(button, 0);
        if (label != NULL) {
            lv_label_set_text(label, sw->on ? "ON" : "OFF");
        }
        style_button(button, sw->on ? 0x2E7D32 : 0x455A64, 0xFFFFFF);
    }

    for (size_t i = 0; i < sizeof(shelly_cover_status_labels) / sizeof(shelly_cover_status_labels[0]); i++) {
        if (shelly_cover_status_labels[i] == NULL) {
            continue;
        }
        const shelly_cover_status_t *cover = shelly_cover_at(i);
        char cover_text[32];
        format_shelly_cover_status(i, cover_text, sizeof(cover_text));
        lv_label_set_text(shelly_cover_status_labels[i], cover_text);

        uint32_t color = 0x455A64;
        if (cover == NULL || !cover->configured || cover->state == SHELLY_COVER_UNKNOWN) {
            color = 0x777777;
        } else if (cover->state == SHELLY_COVER_OPENING) {
            color = 0x2E7D32;
        } else if (cover->state == SHELLY_COVER_CLOSING) {
            color = 0xC62828;
        }
        lv_obj_set_style_text_color(shelly_cover_status_labels[i], lv_color_hex(color), 0);
    }

    if (wifi_status_label != NULL) {
        const wifi_web_status_t *wifi = wifi_web_get_status();
        snprintf(text, sizeof(text), "Stato: %s", wifi->status);
        lv_label_set_text(wifi_status_label, text);

        snprintf(text, sizeof(text), "IP: %s", wifi->ip);
        lv_label_set_text(wifi_ip_label, text);

        snprintf(text, sizeof(text), "AP: %s", wifi->ap_ssid);
        lv_label_set_text(wifi_ap_label, text);

        snprintf(text, sizeof(text), "Web: %s", wifi->web_active ? wifi->ip : "non attivo");
        lv_label_set_text(wifi_web_label, text);
    }

    datetime_update_current_labels();
    home_update_clock();
}

static void setpoint_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    climate_zone_t *zone = lv_event_get_user_data(e);
    int delta = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));

    climate_adjust_setpoint(zone, delta * 0.5f);
    storage_save_climate();
    ui_refresh();
}

static void zone_mode_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    climate_zone_t *zone = lv_event_get_user_data(e);
    zone_mode_t mode = (zone_mode_t)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));

    climate_set_zone_mode(zone, mode);
    storage_save_climate();
    ui_refresh();
}

static void zone_toggle_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    climate_zone_t *zone = lv_event_get_user_data(e);
    if (zone == NULL) {
        return;
    }

    /* Il pulsante comanda sempre l'opposto della posizione visualizzata. */
    zone_mode_t mode = zone->damper == DAMPER_OPEN ? ZONE_CLOSED : ZONE_OPEN;

    climate_set_zone_mode(zone, mode);
    storage_save_climate();
    ui_refresh();
}

static void thermostat_power_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    lg_bus_status_t status;
    esp_err_t err = lg_bus_get_status(&status);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Impossibile leggere lo stato LG: %s", esp_err_to_name(err));
        return;
    }

    bool requested_power = !status.power_on;
    err = lg_bus_set_power(requested_power);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Comando Power LG non accodato: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "Comando Power LG richiesto: %s",
             requested_power ? "ON" : "OFF");
    ui_refresh();
}

static void thermostat_temperature_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    int delta = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));

    if (lg_bus_climate_control_enabled()) {
        for (size_t i = 0; i < climate_zone_count(); i++) {
            climate_adjust_setpoint(climate_zone_at(i), (float)delta);
        }
        storage_save_climate();
        ESP_LOGI(TAG, "Setpoint zone modificati di %+d C", delta);
        ui_refresh();
        return;
    }

    lg_bus_status_t status;
    esp_err_t err = lg_bus_get_status(&status);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Impossibile leggere lo stato LG: %s", esp_err_to_name(err));
        return;
    }
    if (!lg_bus_temperature_allowed(status.mode)) {
        ESP_LOGW(TAG, "Temperatura non disponibile in modalita %s",
                 lg_bus_mode_text(status.mode));
        return;
    }

    int temperature = (int)status.set_temperature + delta;
    if (temperature < 18) {
        temperature = 18;
    } else if (temperature > 30) {
        temperature = 30;
    }

    err = lg_bus_set_temperature((uint8_t)temperature);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Comando temperatura LG non accodato: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "Temperatura LG richiesta: %d C", temperature);
    ui_refresh();
}

static void thermostat_control_event_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }

    bool enable_auto = !lg_bus_climate_control_enabled();
    lg_bus_set_climate_control_enabled(enable_auto);
    storage_save_i32("lg_auto", enable_auto ? 1 : 0);
    if (enable_auto) {
        lg_bus_update_from_climate();
    }
    ui_refresh();
}

static void thermostat_mode_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    lg_mode_t mode = (lg_mode_t)(intptr_t)
        lv_obj_get_user_data(lv_event_get_target(e));
    esp_err_t err = lg_bus_set_mode(mode);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Comando modalita LG non accodato: %s", esp_err_to_name(err));
        return;
    }
    climate_set_system_mode(climate_mode_from_lg(mode));
    storage_save_climate();
    ESP_LOGI(TAG, "Modalita LG richiesta: %s", lg_bus_mode_text(mode));
    ui_refresh();
}

static void thermostat_fan_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    lg_bus_status_t status;
    esp_err_t err = lg_bus_get_status(&status);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Impossibile leggere lo stato LG: %s", esp_err_to_name(err));
        return;
    }

    int delta = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
    int fan = (int)status.fan + delta;
    if (fan < LG_FAN_LOW) {
        fan = LG_FAN_LOW;
    } else if (fan > LG_FAN_AUTO) {
        fan = LG_FAN_AUTO;
    }

    err = lg_bus_set_fan((lg_fan_t)fan);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Comando ventola LG non accodato: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "Ventola LG richiesta: %s", lg_bus_fan_text((lg_fan_t)fan));
    ui_refresh();
}

static void add_zone_row(lv_obj_t *parent, climate_zone_t *zone, zone_view_t *view, int32_t y)
{
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_set_size(row, 980, 125);
    lv_obj_set_pos(row, centered_x(980), y);
    lv_obj_set_style_bg_color(row, lv_color_hex(0xF7F8FA), 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row, lv_color_hex(0xD0D4DA), 0);
    lv_obj_set_style_border_width(row, 2, 0);
    lv_obj_set_style_radius(row, 6, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

    view->zone = zone;

    lv_obj_t *name = make_label(row, zone->name, 26, 0x111111);
    lv_obj_set_pos(name, 22, 18);

    view->temp_label = make_label(row, "--.- C", 26, 0x1F5E9E);
    lv_obj_set_pos(view->temp_label, 250, 18);

    view->set_label = make_label(row, "Set --.- C", 20, 0x333333);
    lv_obj_set_pos(view->set_label, 250, 68);

    view->state_label = make_label(row, "Modo: Auto", 20, 0x333333);
    lv_obj_set_pos(view->state_label, 22, 70);

    view->damper_label = make_label(row, "Serranda: --", 20, 0x333333);
    lv_obj_set_pos(view->damper_label, 410, 70);

    view->countdown_bar = lv_bar_create(row);
    lv_obj_set_size(view->countdown_bar, 285, 18);
    lv_obj_set_pos(view->countdown_bar, 660, 75);
    lv_obj_set_style_radius(view->countdown_bar, 9, LV_PART_MAIN);
    lv_obj_set_style_radius(view->countdown_bar, 9, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(view->countdown_bar, lv_color_hex(0xE0E0E0), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(view->countdown_bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(view->countdown_bar, lv_color_hex(0xEF6C00), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(view->countdown_bar, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_add_flag(view->countdown_bar, LV_OBJ_FLAG_HIDDEN);

    view->minus_button = make_button(row, "-", 70, 58);
    lv_obj_set_pos(view->minus_button, 410, 10);
    lv_obj_set_user_data(view->minus_button, (void *)(intptr_t)-1);
    lv_obj_add_event_cb(view->minus_button, setpoint_event_cb, LV_EVENT_CLICKED, zone);

    view->plus_button = make_button(row, "+", 70, 58);
    lv_obj_set_pos(view->plus_button, 488, 10);
    lv_obj_set_user_data(view->plus_button, (void *)(intptr_t)1);
    lv_obj_add_event_cb(view->plus_button, setpoint_event_cb, LV_EVENT_CLICKED, zone);

    view->auto_button = make_button(row, "AUTO", 105, 58);
    lv_obj_set_pos(view->auto_button, 580, 10);
    style_button(view->auto_button, 0x455A64, 0xFFFFFF);
    lv_obj_set_user_data(view->auto_button, (void *)(intptr_t)ZONE_AUTO);
    lv_obj_add_event_cb(view->auto_button, zone_mode_event_cb, LV_EVENT_CLICKED, zone);

    view->transition_led = lv_obj_create(row);
    lv_obj_set_size(view->transition_led, 22, 22);
    lv_obj_set_pos(view->transition_led, 700, 28);
    lv_obj_set_style_radius(view->transition_led, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(view->transition_led, 0, 0);
    lv_obj_clear_flag(view->transition_led, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(view->transition_led, LV_OBJ_FLAG_HIDDEN);

    view->toggle_button = make_button(row, "APRI", 210, 58);
    lv_obj_set_pos(view->toggle_button, 735, 10);
    style_button(view->toggle_button, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(view->toggle_button, zone_toggle_event_cb,
                        LV_EVENT_CLICKED, zone);
}

static void clear_content(void)
{
    lv_obj_clean(content);
    lv_obj_set_style_bg_color(content, lv_color_hex(0xF2F4F7), 0);
    lv_obj_set_style_bg_opa(content, LV_OPA_COVER, 0);
    lv_obj_clear_flag(content, LV_OBJ_FLAG_SCROLLABLE);
    trv_schedule_manual_button = NULL;
    trv_schedule_auto_button = NULL;
    trv_global_shutdown_button = NULL;
    for (size_t i = 0; i < sizeof(trv_global_shutdown_icon_parts) /
                            sizeof(trv_global_shutdown_icon_parts[0]); i++) {
        trv_global_shutdown_icon_parts[i] = NULL;
    }

    for (size_t i = 0; i < sizeof(zone_views) / sizeof(zone_views[0]); i++) {
        zone_views[i] = (zone_view_t){0};
    }
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        trv_zone_views[i] = (trv_zone_view_t){0};
    }
    for (size_t i = 0; i < MODBUS_RELAY_COUNT; i++) {
        relay_state_labels[i] = NULL;
    }
    machine_label = NULL;
    system_mode_label = NULL;
    thermostat_room_temp_label = NULL;
    thermostat_power_label = NULL;
    thermostat_power_led = NULL;
    thermostat_power_button = NULL;
    thermostat_setpoint_label = NULL;
    thermostat_current_mode_label = NULL;
    thermostat_lg_command_label = NULL;
    thermostat_control_button = NULL;
    thermostat_fan_value_label = NULL;
    thermostat_lin_status_label = NULL;
    for (size_t i = 0; i < 5; i++) {
        thermostat_mode_buttons[i] = NULL;
        thermostat_fan_levels[i] = NULL;
    }
    wifi_status_label = NULL;
    wifi_ip_label = NULL;
    wifi_ap_label = NULL;
    wifi_web_label = NULL;
    installer_pin_label = NULL;
    installer_status_label = NULL;
    installer_ip_label = NULL;
    brightness_value_label = NULL;
    wifi_ssid_textarea = NULL;
    wifi_password_textarea = NULL;
    wifi_keyboard = NULL;
    datetime_date_label = NULL;
    datetime_time_label = NULL;
    datetime_weekday_label = NULL;
    datetime_status_label = NULL;
    datetime_day_roller = NULL;
    datetime_month_roller = NULL;
    datetime_year_roller = NULL;
    datetime_hour_roller = NULL;
    datetime_minute_roller = NULL;
    home_time_label = NULL;
    home_date_label = NULL;
    home_weekday_label = NULL;
    home_status_label = NULL;
    home_internet_label = NULL;
    for (size_t i = 0; i < sizeof(shelly_dimmer_sliders) / sizeof(shelly_dimmer_sliders[0]); i++) {
        shelly_dimmer_sliders[i] = (shelly_dimmer_slider_t){0};
    }
    for (size_t i = 0; i < sizeof(shelly_switch_buttons) / sizeof(shelly_switch_buttons[0]); i++) {
        shelly_switch_buttons[i] = NULL;
    }
    for (size_t i = 0; i < sizeof(shelly_cover_status_labels) / sizeof(shelly_cover_status_labels[0]); i++) {
        shelly_cover_status_labels[i] = NULL;
    }
}

static void show_climate_dampers(void)
{
    add_zone_row(content, climate_zone_at(0), &zone_views[0], 64);
    add_zone_row(content, climate_zone_at(1), &zone_views[1], 194);
    add_zone_row(content, climate_zone_at(2), &zone_views[2], 324);

    system_mode_label = make_label(content, "Modo impianto: --", 20, 0x111111);
    lv_obj_align(system_mode_label, LV_ALIGN_BOTTOM_LEFT, 16, -4);

    machine_label = make_label(content, "Macchina: --", 20, 0x111111);
    lv_obj_align(machine_label, LV_ALIGN_BOTTOM_RIGHT, -52, -4);
}

static void trv_setpoint_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    const trv_setpoint_action_t *action = lv_event_get_user_data(e);
    if (action == NULL || action->zone_index >= SONOFF_ZIGBEE_ZONE_COUNT) {
        return;
    }

    sonoff_zigbee_zone_state_t state;
    if (sonoff_zigbee_get_zone_state(action->zone_index, &state) != ESP_OK ||
        !state.trv_online || !state.trv_setpoint_valid) {
        ESP_LOGW(TAG, "Setpoint TRV zona %u non disponibile",
                 (unsigned)(action->zone_index + 1));
        return;
    }

    float requested = state.trv_setpoint_c + action->half_degree_steps * 0.5f;
    esp_err_t err = sonoff_zigbee_set_trv_setpoint(action->zone_index, requested);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Comando setpoint TRV zona %u fallito: %s",
                 (unsigned)(action->zone_index + 1), esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "Setpoint TRV zona %u richiesto: %.1f C",
             (unsigned)(action->zone_index + 1), (double)requested);
    ui_refresh();
}

static void trv_schedule_close_popup(void)
{
    if (trv_schedule_popup != NULL) {
        lv_obj_delete(trv_schedule_popup);
    }
    trv_schedule_popup = NULL;
    trv_schedule_start_roller = NULL;
    trv_schedule_end_roller = NULL;
    trv_schedule_temperature_roller = NULL;
    trv_schedule_popup_status = NULL;
}

static void trv_schedule_popup_cancel_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }
    trv_schedule_close_popup();
}

static void trv_schedule_popup_ok_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }

    trv_schedule_day_t day;
    if (trv_schedule_get_day(trv_schedule_zone_index, trv_schedule_day_index, &day) != ESP_OK ||
        trv_schedule_edit_band >= day.count) {
        trv_schedule_close_popup();
        return;
    }

    day.bands[trv_schedule_edit_band] = (trv_schedule_band_t){
        .start_minute = (uint16_t)(lv_roller_get_selected(trv_schedule_start_roller) * 10U),
        .end_minute = (uint16_t)(lv_roller_get_selected(trv_schedule_end_roller) * 10U),
        .temperature_half_degrees =
            (int16_t)(10 + lv_roller_get_selected(trv_schedule_temperature_roller)),
    };

    esp_err_t err = trv_schedule_set_day(trv_schedule_zone_index,
                                         trv_schedule_day_index, &day);
    if (err != ESP_OK) {
        lv_label_set_text(trv_schedule_popup_status,
                          "Orari non validi o sovrapposti");
        lv_obj_set_style_text_color(trv_schedule_popup_status,
                                    lv_color_hex(0xC62828), 0);
        return;
    }

    trv_schedule_close_popup();
    show_trv_schedule_page();
}

static void trv_schedule_popup_delete_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }

    trv_schedule_day_t day;
    if (trv_schedule_get_day(trv_schedule_zone_index, trv_schedule_day_index, &day) == ESP_OK &&
        trv_schedule_edit_band < day.count) {
        for (size_t i = trv_schedule_edit_band; i + 1 < day.count; i++) {
            day.bands[i] = day.bands[i + 1];
        }
        day.count--;
        trv_schedule_set_day(trv_schedule_zone_index, trv_schedule_day_index, &day);
    }
    trv_schedule_close_popup();
    show_trv_schedule_page();
}

static void trv_schedule_build_roller_options(char *time_options, size_t time_size,
                                              char *temperature_options,
                                              size_t temperature_size)
{
    size_t used = 0;
    for (unsigned minute = 0; minute < 24 * 60; minute += 10) {
        int written = snprintf(time_options + used, time_size - used,
                               "%02u:%02u%s", minute / 60, minute % 60,
                               minute + 10 < 24 * 60 ? "\n" : "");
        if (written < 0 || (size_t)written >= time_size - used) {
            break;
        }
        used += (size_t)written;
    }

    used = 0;
    for (int half = 10; half <= 70; half++) {
        int written = snprintf(temperature_options + used, temperature_size - used,
                               "%d.%d C%s", half / 2, (half % 2) * 5,
                               half < 70 ? "\n" : "");
        if (written < 0 || (size_t)written >= temperature_size - used) {
            break;
        }
        used += (size_t)written;
    }
}

static void trv_schedule_open_band_editor(size_t band_index)
{
    static char time_options[1800];
    static char temperature_options[420];
    static bool options_ready;

    trv_schedule_day_t day;
    if (trv_schedule_get_day(trv_schedule_zone_index, trv_schedule_day_index, &day) != ESP_OK ||
        band_index >= day.count) {
        return;
    }
    if (!options_ready) {
        trv_schedule_build_roller_options(time_options, sizeof(time_options),
                                          temperature_options,
                                          sizeof(temperature_options));
        options_ready = true;
    }

    trv_schedule_edit_band = band_index;
    trv_schedule_popup = lv_obj_create(lv_layer_top());
    lv_obj_set_size(trv_schedule_popup, 860, 430);
    lv_obj_center(trv_schedule_popup);
    lv_obj_set_style_bg_color(trv_schedule_popup, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(trv_schedule_popup, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(trv_schedule_popup, lv_color_hex(0x455A64), 0);
    lv_obj_set_style_border_width(trv_schedule_popup, 3, 0);
    lv_obj_set_style_radius(trv_schedule_popup, 8, 0);
    lv_obj_set_style_pad_all(trv_schedule_popup, 0, 0);
    lv_obj_clear_flag(trv_schedule_popup, LV_OBJ_FLAG_SCROLLABLE);

    static const char *titles[] = {"ORA INIZIO", "ORA FINE", "TEMPERATURA"};
    const int32_t columns[] = {42, 315, 588};
    for (size_t i = 0; i < 3; i++) {
        lv_obj_t *title = make_label(trv_schedule_popup, titles[i], 16, 0x65717D);
        lv_obj_set_pos(title, columns[i] + 42, 20);
    }

    trv_schedule_start_roller = lv_roller_create(trv_schedule_popup);
    trv_schedule_end_roller = lv_roller_create(trv_schedule_popup);
    trv_schedule_temperature_roller = lv_roller_create(trv_schedule_popup);
    lv_obj_t *rollers[] = {trv_schedule_start_roller, trv_schedule_end_roller,
                           trv_schedule_temperature_roller};
    for (size_t i = 0; i < 3; i++) {
        lv_obj_set_size(rollers[i], 230, 225);
        lv_obj_set_pos(rollers[i], columns[i], 50);
        lv_roller_set_visible_row_count(rollers[i], 5);
        lv_obj_set_style_text_font(rollers[i], &lv_font_montserrat_20, 0);
        lv_obj_set_style_bg_color(rollers[i], lv_color_hex(0xEEF1F4), 0);
        lv_obj_set_style_bg_color(rollers[i], lv_color_hex(0x455A64), LV_PART_SELECTED);
        lv_obj_set_style_text_color(rollers[i], lv_color_hex(0xFFFFFF), LV_PART_SELECTED);
    }
    lv_roller_set_options(trv_schedule_start_roller, time_options, LV_ROLLER_MODE_NORMAL);
    lv_roller_set_options(trv_schedule_end_roller, time_options, LV_ROLLER_MODE_NORMAL);
    lv_roller_set_options(trv_schedule_temperature_roller, temperature_options,
                          LV_ROLLER_MODE_NORMAL);

    const trv_schedule_band_t *band = &day.bands[band_index];
    lv_roller_set_selected(trv_schedule_start_roller, band->start_minute / 10, LV_ANIM_OFF);
    lv_roller_set_selected(trv_schedule_end_roller, band->end_minute / 10, LV_ANIM_OFF);
    lv_roller_set_selected(trv_schedule_temperature_roller,
                           (uint32_t)(band->temperature_half_degrees - 10), LV_ANIM_OFF);

    trv_schedule_popup_status = make_label(trv_schedule_popup, "", 16, 0xC62828);
    lv_obj_align(trv_schedule_popup_status, LV_ALIGN_BOTTOM_MID, 0, -70);

    lv_obj_t *cancel = make_small_button(trv_schedule_popup, "ANNULLA", 180, 52);
    lv_obj_set_pos(cancel, 90, 355);
    lv_obj_add_event_cb(cancel, trv_schedule_popup_cancel_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *delete_button = make_small_button(trv_schedule_popup,
                                                LV_SYMBOL_TRASH "  ELIMINA", 180, 52);
    lv_obj_set_pos(delete_button, 340, 355);
    style_button(delete_button, 0xC62828, 0xFFFFFF);
    lv_obj_add_event_cb(delete_button, trv_schedule_popup_delete_cb,
                        LV_EVENT_CLICKED, NULL);

    lv_obj_t *ok = make_small_button(trv_schedule_popup, LV_SYMBOL_OK "  OK", 180, 52);
    lv_obj_set_pos(ok, 590, 355);
    style_button(ok, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(ok, trv_schedule_popup_ok_cb, LV_EVENT_CLICKED, NULL);
}

static void trv_schedule_band_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }
    const trv_schedule_band_action_t *action = lv_event_get_user_data(e);
    if (action != NULL) {
        trv_schedule_open_band_editor(action->band_index);
    }
}

static void trv_schedule_add_band_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }

    trv_schedule_day_t day;
    if (trv_schedule_get_day(trv_schedule_zone_index, trv_schedule_day_index, &day) != ESP_OK ||
        day.count >= TRV_SCHEDULE_MAX_BANDS) {
        return;
    }

    uint16_t start = day.count > 0 ? day.bands[day.count - 1].end_minute : 0;
    uint16_t end = (uint16_t)(start + 60);
    bool found = end < 24 * 60;
    if (!found) {
        for (start = 0; start + 60 < 24 * 60; start += 10) {
            end = (uint16_t)(start + 60);
            found = true;
            for (size_t i = 0; i < day.count; i++) {
                if (start < day.bands[i].end_minute && day.bands[i].start_minute < end) {
                    found = false;
                    break;
                }
            }
            if (found) {
                break;
            }
        }
    }
    if (!found) {
        return;
    }

    day.bands[day.count] = (trv_schedule_band_t){
        .start_minute = start,
        .end_minute = end,
        .temperature_half_degrees = day.count > 0
            ? day.bands[day.count - 1].temperature_half_degrees : 40,
    };
    size_t added_index = day.count;
    day.count++;
    if (trv_schedule_set_day(trv_schedule_zone_index, trv_schedule_day_index, &day) == ESP_OK) {
        trv_schedule_day_t sorted;
        trv_schedule_get_day(trv_schedule_zone_index, trv_schedule_day_index, &sorted);
        for (size_t i = 0; i < sorted.count; i++) {
            if (sorted.bands[i].start_minute == start && sorted.bands[i].end_minute == end) {
                added_index = i;
                break;
            }
        }
        show_trv_schedule_page();
        trv_schedule_open_band_editor(added_index);
    }
}

static void trv_schedule_copy_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }
    if (trv_schedule_get_day(trv_schedule_zone_index, trv_schedule_day_index,
                             &trv_schedule_clipboard) == ESP_OK) {
        trv_schedule_clipboard_valid = true;
        style_button(lv_event_get_target(e), 0x2E7D32, 0xFFFFFF);
        ESP_LOGI(TAG, "Programmazione zona %u giorno %u copiata",
                 (unsigned)(trv_schedule_zone_index + 1),
                 (unsigned)(trv_schedule_day_index + 1));
    }
}

static void trv_schedule_paste_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event() || !trv_schedule_clipboard_valid) {
        return;
    }
    if (trv_schedule_set_day(trv_schedule_zone_index, trv_schedule_day_index,
                             &trv_schedule_clipboard) == ESP_OK) {
        ESP_LOGI(TAG, "Programmazione incollata in zona %u giorno %u",
                 (unsigned)(trv_schedule_zone_index + 1),
                 (unsigned)(trv_schedule_day_index + 1));
        show_trv_schedule_page();
    }
}

static void trv_schedule_save_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }
    esp_err_t err = trv_schedule_save_day(trv_schedule_zone_index,
                                          trv_schedule_day_index);

    if (err == ESP_OK) {
        style_button(lv_event_get_target(e), 0x2E7D32, 0xFFFFFF);
        ESP_LOGI(TAG, "Programmazione zona %u giorno %u salvata e accodata alla TRV",
                 (unsigned)(trv_schedule_zone_index + 1),
                 (unsigned)(trv_schedule_day_index + 1));
    } else {
        style_button(lv_event_get_target(e), 0xC62828, 0xFFFFFF);
        ESP_LOGE(TAG, "Programmazione zona %u giorno %u non salvata/inviata: %s",
                 (unsigned)(trv_schedule_zone_index + 1),
                 (unsigned)(trv_schedule_day_index + 1), esp_err_to_name(err));
    }
}

static void trv_schedule_mode_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }
    trv_schedule_mode_t mode =
        (trv_schedule_mode_t)(intptr_t)lv_event_get_user_data(e);
    esp_err_t err = mode == TRV_SCHEDULE_MODE_AUTO
        ? trv_schedule_set_auto(trv_schedule_zone_index)
        : trv_schedule_set_manual(trv_schedule_zone_index);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SystemMode zona %u non accodato: %s",
                 (unsigned)(trv_schedule_zone_index + 1), esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "SystemMode zona %u richiesto: %s",
                 (unsigned)(trv_schedule_zone_index + 1),
                 mode == TRV_SCHEDULE_MODE_AUTO ? "AUTO" : "MANUALE");
        update_trv_schedule_mode_controls();
    }
}

static void trv_schedule_day_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }
    const trv_schedule_day_action_t *action = lv_event_get_user_data(e);
    if (action != NULL && action->day_index < TRV_SCHEDULE_DAY_COUNT) {
        trv_schedule_day_index = action->day_index;
        show_trv_schedule_page();
    }
}

static void trv_schedule_back_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }
    trv_schedule_page_open = false;
    show_clima_page();
}

static void show_trv_schedule_page(void)
{
    static const char *day_names[] = {"LUN", "MAR", "MER", "GIO", "VEN", "SAB", "DOM"};

    clear_content();
    lv_obj_t *back = make_small_button(content, LV_SYMBOL_LEFT "  INDIETRO", 170, 46);
    lv_obj_set_pos(back, 18, 4);
    lv_obj_add_event_cb(back, trv_schedule_back_cb, LV_EVENT_CLICKED, NULL);

    char title_text[64];
    snprintf(title_text, sizeof(title_text), "PROGRAMMAZIONE  %s",
             thermostatic_zone_name(trv_schedule_zone_index));
    lv_obj_t *title = make_label(content, title_text, 26, 0x111111);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 12);

    trv_schedule_manual_button = make_small_button(content, "MANUAL", 108, 46);
    lv_obj_set_pos(trv_schedule_manual_button, 774, 4);
    lv_obj_add_event_cb(trv_schedule_manual_button, trv_schedule_mode_event_cb,
                        LV_EVENT_CLICKED,
                        (void *)(intptr_t)TRV_SCHEDULE_MODE_MANUAL);
    trv_schedule_auto_button = make_small_button(content, "AUTO", 108, 46);
    lv_obj_set_pos(trv_schedule_auto_button, 892, 4);
    lv_obj_add_event_cb(trv_schedule_auto_button, trv_schedule_mode_event_cb,
                        LV_EVENT_CLICKED,
                        (void *)(intptr_t)TRV_SCHEDULE_MODE_AUTO);
    update_trv_schedule_mode_controls();

    for (size_t day = 0; day < TRV_SCHEDULE_DAY_COUNT; day++) {
        lv_obj_t *button = make_small_button(content, day_names[day], 122, 42);
        lv_obj_set_pos(button, 60 + (int32_t)day * 128, 56);
        style_button(button, day == trv_schedule_day_index ? 0x455A64 : 0xE7E9ED,
                     day == trv_schedule_day_index ? 0xFFFFFF : 0x111111);
        trv_schedule_day_actions[day].day_index = day;
        lv_obj_add_event_cb(button, trv_schedule_day_event_cb, LV_EVENT_CLICKED,
                            &trv_schedule_day_actions[day]);
    }

    trv_schedule_day_t selected_day;
    if (trv_schedule_get_day(trv_schedule_zone_index, trv_schedule_day_index,
                             &selected_day) != ESP_OK) {
        selected_day = (trv_schedule_day_t){0};
    }
    for (size_t band_index = 0; band_index < selected_day.count; band_index++) {
        const trv_schedule_band_t *band = &selected_day.bands[band_index];
        char row_text[96];
        snprintf(row_text, sizeof(row_text), "%02u:%02u   " LV_SYMBOL_RIGHT
                 "   %02u:%02u          %d.%d C",
                 band->start_minute / 60, band->start_minute % 60,
                 band->end_minute / 60, band->end_minute % 60,
                 band->temperature_half_degrees / 2,
                 (band->temperature_half_degrees % 2) * 5);
        lv_obj_t *row = make_small_button(content, row_text, 780, 46);
        lv_obj_set_pos(row, 122, 106 + (int32_t)band_index * 51);
        lv_obj_set_style_text_align(row, LV_TEXT_ALIGN_CENTER, 0);
        trv_schedule_band_actions[band_index].band_index = band_index;
        lv_obj_add_event_cb(row, trv_schedule_band_event_cb, LV_EVENT_CLICKED,
                            &trv_schedule_band_actions[band_index]);
    }

    lv_obj_t *add = make_small_button(content, LV_SYMBOL_PLUS "  AGGIUNGI FASCIA", 250, 48);
    lv_obj_set_pos(add, 34, 430);
    style_button(add, selected_day.count < TRV_SCHEDULE_MAX_BANDS ? 0x455A64 : 0xD9DDE2,
                 selected_day.count < TRV_SCHEDULE_MAX_BANDS ? 0xFFFFFF : 0x777777);
    if (selected_day.count < TRV_SCHEDULE_MAX_BANDS) {
        lv_obj_add_event_cb(add, trv_schedule_add_band_cb, LV_EVENT_CLICKED, NULL);
    } else {
        lv_obj_add_state(add, LV_STATE_DISABLED);
    }

    lv_obj_t *copy = make_small_button(content, LV_SYMBOL_COPY "  COPIA", 190, 48);
    lv_obj_set_pos(copy, 300, 430);
    lv_obj_add_event_cb(copy, trv_schedule_copy_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *paste = make_small_button(content, LV_SYMBOL_PASTE "  INCOLLA", 210, 48);
    lv_obj_set_pos(paste, 506, 430);
    if (trv_schedule_clipboard_valid) {
        lv_obj_add_event_cb(paste, trv_schedule_paste_cb, LV_EVENT_CLICKED, NULL);
    } else {
        lv_obj_add_state(paste, LV_STATE_DISABLED);
        style_button(paste, 0xD9DDE2, 0x777777);
    }

    lv_obj_t *save = make_small_button(content, LV_SYMBOL_SAVE "  SALVA", 240, 48);
    lv_obj_set_pos(save, 732, 430);
    style_button(save, 0x455A64, 0xFFFFFF);
    lv_obj_add_event_cb(save, trv_schedule_save_cb, LV_EVENT_CLICKED, NULL);
}

static void trv_schedule_zone_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }
    const trv_schedule_zone_action_t *action = lv_event_get_user_data(e);
    if (action != NULL && action->zone_index < TRV_SCHEDULE_ZONE_COUNT) {
        trv_schedule_zone_index = action->zone_index;
        struct tm local_time;
        if (rtc_time_is_valid() && rtc_time_get_local(&local_time)) {
            trv_schedule_day_index =
                local_time.tm_wday == 0 ? 6 : (size_t)(local_time.tm_wday - 1);
        } else {
            trv_schedule_day_index = 0;
        }
        trv_schedule_page_open = true;
        show_trv_schedule_page();
    }
}

static void update_trv_global_shutdown_icon(void)
{
    if (trv_global_shutdown_button == NULL) {
        return;
    }

    uint32_t color = trv_global_shutdown_active ? 0xC62828 : 0x2E7D32;
    for (size_t i = 0; i < sizeof(trv_global_shutdown_icon_parts) /
                            sizeof(trv_global_shutdown_icon_parts[0]); i++) {
        if (trv_global_shutdown_icon_parts[i] != NULL) {
            lv_obj_set_style_bg_color(trv_global_shutdown_icon_parts[i],
                                      lv_color_hex(color), 0);
        }
    }
    lv_obj_set_style_border_color(trv_global_shutdown_button,
                                  lv_color_hex(color), 0);
}

static bool trv_global_restore_mode_valid(sonoff_trv_system_mode_t mode)
{
    return mode == SONOFF_TRV_SYSTEM_MODE_AUTO ||
           mode == SONOFF_TRV_SYSTEM_MODE_MANUAL;
}

bool ui_trv_global_power_is_on(void)
{
    return !trv_global_shutdown_active;
}

bool ui_trv_global_set_power(bool power_on)
{
    bool requested_shutdown = !power_on;
    if (requested_shutdown == trv_global_shutdown_active) {
        return true;
    }

    if (requested_shutdown) {
        size_t ready_count = 0;
        bool ready[SONOFF_ZIGBEE_ZONE_COUNT] = {false};
        float setpoints[SONOFF_ZIGBEE_ZONE_COUNT] = {0};
        sonoff_trv_system_mode_t modes[SONOFF_ZIGBEE_ZONE_COUNT] = {0};

        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            sonoff_zigbee_zone_state_t state = {0};
            if (sonoff_zigbee_get_zone_state(i, &state) != ESP_OK ||
                state.trv_ieee_address == 0 || !state.trv_online) {
                continue;
            }
            ready[i] = true;
            ready_count++;
            if (state.trv_setpoint_valid && isfinite(state.trv_setpoint_c)) {
                setpoints[i] = state.trv_setpoint_c;
                int32_t centidegrees = (int32_t)lroundf(setpoints[i] * 100.0f);
                (void)storage_save_i32(TRV_GLOBAL_SETPOINT_KEYS[i], centidegrees);
            }
            modes[i] = (state.trv_system_mode_valid &&
                        trv_global_restore_mode_valid(state.trv_system_mode))
                           ? state.trv_system_mode
                           : SONOFF_TRV_SYSTEM_MODE_MANUAL;
            (void)storage_save_i32(TRV_GLOBAL_MODE_KEYS[i], (int32_t)modes[i]);
        }

        if (ready_count == 0) {
            ESP_LOGW(TAG, "Spegnimento globale TRV annullato: nessuna TRV online");
            return false;
        }
        if (!storage_save_i32(TRV_GLOBAL_ACTIVE_KEY, 1)) {
            ESP_LOGW(TAG, "Spegnimento globale TRV annullato: flag NVS non salvato");
            return false;
        }

        trv_global_shutdown_active = true;
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            if (ready[i]) {
                esp_err_t err = sonoff_zigbee_set_trv_system_mode(
                    i, SONOFF_TRV_SYSTEM_MODE_OFF);
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "Spegnimento globale TRV fallito su %s: %s",
                             thermostatic_zone_name(i), esp_err_to_name(err));
                }
            }
        }
        ESP_LOGI(TAG, "Spegnimento globale TRV attivato su %u valvole online",
                 (unsigned)ready_count);
    } else {
        size_t restored_count = 0;
        for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
            sonoff_zigbee_zone_state_t state = {0};
            if (sonoff_zigbee_get_zone_state(i, &state) != ESP_OK ||
                state.trv_ieee_address == 0 || !state.trv_online) {
                continue;
            }
            int32_t centidegrees;
            if (storage_load_i32(TRV_GLOBAL_SETPOINT_KEYS[i], &centidegrees) &&
                centidegrees >= 0 && centidegrees <= INT16_MAX) {
                (void)sonoff_zigbee_set_trv_setpoint(i, centidegrees / 100.0f);
            }
            int32_t stored_mode;
            sonoff_trv_system_mode_t mode = SONOFF_TRV_SYSTEM_MODE_MANUAL;
            if (storage_load_i32(TRV_GLOBAL_MODE_KEYS[i], &stored_mode) &&
                trv_global_restore_mode_valid((sonoff_trv_system_mode_t)stored_mode)) {
                mode = (sonoff_trv_system_mode_t)stored_mode;
            } else if (state.trv_system_mode_valid &&
                       trv_global_restore_mode_valid(state.trv_system_mode)) {
                mode = state.trv_system_mode;
            }
            if (sonoff_zigbee_set_trv_system_mode(i, mode) == ESP_OK) {
                restored_count++;
            }
        }
        if (!storage_save_i32(TRV_GLOBAL_ACTIVE_KEY, 0)) {
            ESP_LOGW(TAG,
                     "Ripristino globale TRV: disattivazione flag NVS fallita");
            return false;
        }
        trv_global_shutdown_active = false;
        ESP_LOGI(TAG, "Ripristino globale TRV completato su %u valvole online",
                 (unsigned)restored_count);
    }

    return true;
}

static void trv_global_shutdown_event_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }

    (void)ui_trv_global_set_power(trv_global_shutdown_active);
    update_trv_global_shutdown_icon();
    ui_refresh();
}

static void add_trv_global_shutdown_button(void)
{
    trv_global_shutdown_button = lv_button_create(content);
    lv_obj_set_size(trv_global_shutdown_button, 76, 48);
    lv_obj_set_pos(trv_global_shutdown_button, 900, 4);
    lv_obj_set_style_bg_color(trv_global_shutdown_button, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(trv_global_shutdown_button, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(trv_global_shutdown_button, 2, 0);
    lv_obj_set_style_radius(trv_global_shutdown_button, 8, 0);
    lv_obj_set_style_shadow_width(trv_global_shutdown_button, 0, 0);
    lv_obj_set_style_pad_all(trv_global_shutdown_button, 0, 0);
    lv_obj_add_event_cb(trv_global_shutdown_button, trv_global_shutdown_event_cb,
                        LV_EVENT_CLICKED, NULL);

    for (size_t i = 0; i < 5; i++) {
        lv_obj_t *bar = lv_obj_create(trv_global_shutdown_button);
        lv_obj_set_size(bar, 7, 28);
        lv_obj_set_pos(bar, 13 + (int32_t)i * 10, 10);
        lv_obj_set_style_border_width(bar, 0, 0);
        lv_obj_set_style_radius(bar, 3, 0);
        lv_obj_set_style_pad_all(bar, 0, 0);
        lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
        trv_global_shutdown_icon_parts[i] = bar;
    }
    for (size_t i = 0; i < 2; i++) {
        lv_obj_t *rail = lv_obj_create(trv_global_shutdown_button);
        lv_obj_set_size(rail, 49, 4);
        lv_obj_set_pos(rail, 11, i == 0 ? 8 : 36);
        lv_obj_set_style_border_width(rail, 0, 0);
        lv_obj_set_style_radius(rail, 2, 0);
        lv_obj_set_style_pad_all(rail, 0, 0);
        lv_obj_clear_flag(rail, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
        trv_global_shutdown_icon_parts[5 + i] = rail;
    }
    lv_obj_t *valve = lv_obj_create(trv_global_shutdown_button);
    lv_obj_set_size(valve, 8, 8);
    lv_obj_set_pos(valve, 60, 12);
    lv_obj_set_style_border_width(valve, 0, 0);
    lv_obj_set_style_radius(valve, 2, 0);
    lv_obj_set_style_pad_all(valve, 0, 0);
    lv_obj_clear_flag(valve, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    trv_global_shutdown_icon_parts[7] = valve;

    update_trv_global_shutdown_icon();
}

static lv_obj_t *make_clock_icon_button(lv_obj_t *parent, int32_t w, int32_t h,
                                      lv_obj_t *icon_parts[4])
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_size(btn, w, h);
    style_button(btn, 0xE7E9ED, 0x111111);
    lv_obj_set_style_pad_all(btn, 0, 0);

    lv_obj_t *dial = lv_obj_create(btn);
    lv_obj_set_size(dial, 34, 34);
    lv_obj_center(dial);
    lv_obj_set_style_bg_opa(dial, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_color(dial, lv_color_hex(0x2C3E50), 0);
    lv_obj_set_style_border_width(dial, 3, 0);
    lv_obj_set_style_radius(dial, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_pad_all(dial, 0, 0);
    lv_obj_clear_flag(dial, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *v_hand = lv_obj_create(dial);
    lv_obj_set_size(v_hand, 3, 11);
    lv_obj_align(v_hand, LV_ALIGN_CENTER, 0, -4);
    lv_obj_set_style_bg_color(v_hand, lv_color_hex(0x2C3E50), 0);
    lv_obj_set_style_bg_opa(v_hand, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(v_hand, 0, 0);
    lv_obj_set_style_radius(v_hand, 1, 0);
    lv_obj_set_style_pad_all(v_hand, 0, 0);
    lv_obj_clear_flag(v_hand, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *h_hand = lv_obj_create(dial);
    lv_obj_set_size(h_hand, 9, 3);
    lv_obj_align(h_hand, LV_ALIGN_CENTER, 3, 0);
    lv_obj_set_style_bg_color(h_hand, lv_color_hex(0x2C3E50), 0);
    lv_obj_set_style_bg_opa(h_hand, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(h_hand, 0, 0);
    lv_obj_set_style_radius(h_hand, 1, 0);
    lv_obj_set_style_pad_all(h_hand, 0, 0);
    lv_obj_clear_flag(h_hand, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *center_dot = lv_obj_create(dial);
    lv_obj_set_size(center_dot, 5, 5);
    lv_obj_center(center_dot);
    lv_obj_set_style_bg_color(center_dot, lv_color_hex(0x2C3E50), 0);
    lv_obj_set_style_bg_opa(center_dot, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(center_dot, 0, 0);
    lv_obj_set_style_radius(center_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_pad_all(center_dot, 0, 0);
    lv_obj_clear_flag(center_dot, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    if (icon_parts != NULL) {
        icon_parts[0] = dial;
        icon_parts[1] = v_hand;
        icon_parts[2] = h_hand;
        icon_parts[3] = center_dot;
    }

    return btn;
}

static void show_climate_thermostatics(void)
{
    add_trv_global_shutdown_button();
    lv_obj_t *ambient_header = make_label(content, "TEMPERATURA", 16, 0x65717D);
    lv_obj_set_pos(ambient_header, 226, 60);
    lv_obj_t *setpoint_header = make_label(content, "SETPOINT TRV", 16, 0x65717D);
    lv_obj_set_pos(setpoint_header, 469, 60);

    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        lv_obj_t *row = lv_obj_create(content);
        lv_obj_set_size(row, 940, 86);
        lv_obj_set_pos(row, centered_x(940), 82 + (int32_t)i * 94);
        lv_obj_set_style_bg_color(row, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(row, lv_color_hex(0xD5DAE0), 0);
        lv_obj_set_style_border_width(row, 2, 0);
        lv_obj_set_style_radius(row, 6, 0);
        lv_obj_set_style_pad_all(row, 0, 0);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

        lv_obj_t *name = make_label(row, thermostatic_zone_name(i), 24, 0x111111);
        lv_obj_set_pos(name, 24, 29);

        trv_zone_view_t *view = &trv_zone_views[i];
        view->ambient_label = make_label(row, "--.- C", 24, 0x1F5E9E);
        lv_obj_set_pos(view->ambient_label, 225, 29);
        view->sensor_battery_label = make_label(row, LV_SYMBOL_BATTERY_EMPTY, 24, 0x9EA7B0);
        lv_obj_set_pos(view->sensor_battery_label, 340, 28);
        view->setpoint_label = make_label(row, "--.- C", 24, 0x111111);
        lv_obj_set_pos(view->setpoint_label, 465, 29);
        view->trv_battery_label = make_label(row, LV_SYMBOL_BATTERY_EMPTY, 24, 0x9EA7B0);
        lv_obj_set_pos(view->trv_battery_label, 575, 28);

        view->minus_button = make_button(row, LV_SYMBOL_MINUS, 78, 54);
        lv_obj_set_pos(view->minus_button, 642, 16);
        style_button(view->minus_button, 0x455A64, 0xFFFFFF);
        trv_setpoint_actions[i][0] = (trv_setpoint_action_t){i, -1};
        lv_obj_add_event_cb(view->minus_button, trv_setpoint_event_cb,
                            LV_EVENT_CLICKED, &trv_setpoint_actions[i][0]);

        view->plus_button = make_button(row, LV_SYMBOL_PLUS, 78, 54);
        lv_obj_set_pos(view->plus_button, 732, 16);
        style_button(view->plus_button, 0x455A64, 0xFFFFFF);
        trv_setpoint_actions[i][1] = (trv_setpoint_action_t){i, 1};
        lv_obj_add_event_cb(view->plus_button, trv_setpoint_event_cb,
                            LV_EVENT_CLICKED, &trv_setpoint_actions[i][1]);

        if (i < TRV_SCHEDULE_ZONE_COUNT) {
            view->schedule_button =
                make_clock_icon_button(row, 78, 54, view->schedule_icon_parts);
            lv_obj_set_pos(view->schedule_button, 838, 16);
            trv_schedule_zone_actions[i].zone_index = i;
            lv_obj_add_event_cb(view->schedule_button, trv_schedule_zone_event_cb,
                                LV_EVENT_CLICKED, &trv_schedule_zone_actions[i]);
        }
    }
}

static lv_obj_t *make_thermostat_panel(int32_t x, int32_t width)
{
    lv_obj_t *panel = lv_obj_create(content);
    lv_obj_set_size(panel, width, 420);
    lv_obj_set_pos(panel, x, 64);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0xD5DAE0), 0);
    lv_obj_set_style_border_width(panel, 2, 0);
    lv_obj_set_style_radius(panel, 6, 0);
    lv_obj_set_style_pad_all(panel, 0, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);
    return panel;
}

static lv_obj_t *make_thermostat_mode_button(lv_obj_t *parent,
                                              const char *icon,
                                              const char *name,
                                              int32_t x,
                                              bool active,
                                              uint32_t active_color)
{
    lv_obj_t *button = lv_button_create(parent);
    lv_obj_set_size(button, 98, 88);
    lv_obj_set_pos(button, x, 52);
    style_button(button, active ? active_color : 0xEEF1F4,
                 active ? 0xFFFFFF : 0x455A64);
    lv_obj_clear_flag(button, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *icon_label = lv_label_create(button);
    lv_label_set_text(icon_label, icon);
    lv_obj_set_style_text_font(icon_label, &lv_font_montserrat_26, 0);
    lv_obj_align(icon_label, LV_ALIGN_TOP_MID, 0, 8);

    lv_obj_t *name_label = lv_label_create(button);
    lv_label_set_text(name_label, name);
    lv_obj_set_style_text_font(name_label, &lv_font_montserrat_16, 0);
    lv_obj_align(name_label, LV_ALIGN_BOTTOM_MID, 0, -9);
    return button;
}

static void show_climate_machine(void)
{
    lv_obj_t *temperature_panel = make_thermostat_panel(centered_x(956), 350);
    lv_obj_t *controls_panel = make_thermostat_panel(centered_x(956) + 370, 586);

    lv_obj_t *status_title = make_label(temperature_panel, "STATO MACCHINA", 16, 0x65717D);
    lv_obj_set_pos(status_title, 24, 18);

    thermostat_power_led = lv_obj_create(temperature_panel);
    lv_obj_set_size(thermostat_power_led, 18, 18);
    lv_obj_set_pos(thermostat_power_led, 25, 56);
    lv_obj_set_style_radius(thermostat_power_led, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(thermostat_power_led, 0, 0);
    lv_obj_clear_flag(thermostat_power_led, LV_OBJ_FLAG_SCROLLABLE);

    thermostat_power_label = make_label(temperature_panel, "SPENTA", 20, 0xC62828);
    lv_obj_set_pos(thermostat_power_label, 54, 52);

    thermostat_power_button = make_button(temperature_panel, LV_SYMBOL_POWER, 72, 64);
    lv_obj_set_pos(thermostat_power_button, 252, 18);
    style_button(thermostat_power_button, 0x455A64, 0xFFFFFF);
    lv_obj_add_event_cb(thermostat_power_button, thermostat_power_event_cb,
                        LV_EVENT_CLICKED, NULL);

    lv_obj_t *room_title = make_label(temperature_panel, "TEMPERATURA AMBIENTE", 16, 0x65717D);
    lv_obj_set_pos(room_title, 24, 108);

    thermostat_room_temp_label = make_label(temperature_panel, "--.- C", 26, 0x1F5E9E);
    lv_obj_set_pos(thermostat_room_temp_label, 24, 137);

    thermostat_current_mode_label = make_label(temperature_panel, "MODO: --", 16, 0x455A64);
    lv_obj_set_pos(thermostat_current_mode_label, 174, 145);

    lv_obj_t *separator = lv_obj_create(temperature_panel);
    lv_obj_set_size(separator, 302, 2);
    lv_obj_set_pos(separator, 24, 190);
    lv_obj_set_style_bg_color(separator, lv_color_hex(0xE0E4E8), 0);
    lv_obj_set_style_bg_opa(separator, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(separator, 0, 0);
    lv_obj_clear_flag(separator, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *set_title = make_label(temperature_panel, "TEMPERATURA IMPOSTATA", 16, 0x65717D);
    lv_obj_set_pos(set_title, 24, 216);

    thermostat_setpoint_label = lv_label_create(temperature_panel);
    lv_label_set_text(thermostat_setpoint_label, "24.0 C");
    lv_obj_set_style_text_font(thermostat_setpoint_label, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(thermostat_setpoint_label, lv_color_hex(0x111111), 0);
    lv_obj_align(thermostat_setpoint_label, LV_ALIGN_TOP_MID, 0, 250);

    thermostat_lg_command_label = make_label(temperature_panel, "COMANDO LG: --", 14, 0x65717D);
    lv_obj_align(thermostat_lg_command_label, LV_ALIGN_TOP_MID, 0, 305);

    lv_obj_t *minus = make_button(temperature_panel, LV_SYMBOL_MINUS, 82, 64);
    lv_obj_set_pos(minus, 40, 332);
    lv_obj_set_user_data(minus, (void *)(intptr_t)-1);
    lv_obj_add_event_cb(minus, thermostat_temperature_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *plus = make_button(temperature_panel, LV_SYMBOL_PLUS, 82, 64);
    lv_obj_set_pos(plus, 228, 332);
    lv_obj_set_user_data(plus, (void *)(intptr_t)1);
    lv_obj_add_event_cb(plus, thermostat_temperature_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *mode_title = make_label(controls_panel, "MODALITA", 16, 0x65717D);
    lv_obj_set_pos(mode_title, 20, 18);

    thermostat_mode_buttons[LG_MODE_COOL] =
        make_thermostat_mode_button(controls_panel, LV_SYMBOL_DOWN, "ESTATE", 20,
                                    false, 0x1565C0);
    thermostat_mode_buttons[LG_MODE_HEAT] =
        make_thermostat_mode_button(controls_panel, LV_SYMBOL_UP, "INVERNO", 130,
                                    false, 0xEF6C00);
    thermostat_mode_buttons[LG_MODE_DRY] =
        make_thermostat_mode_button(controls_panel, "%", "DEUMID.", 240,
                                    false, 0x00897B);
    thermostat_mode_buttons[LG_MODE_FAN] =
        make_thermostat_mode_button(controls_panel, LV_SYMBOL_REFRESH, "VENTOLA", 350,
                                    false, 0x0277BD);
    thermostat_mode_buttons[LG_MODE_AUTO] =
        make_thermostat_mode_button(controls_panel, "A", "AUTO", 460,
                                    false, 0x546E7A);
    for (size_t i = 0; i < 5; i++) {
        lv_obj_add_flag(thermostat_mode_buttons[i], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_user_data(thermostat_mode_buttons[i], (void *)(intptr_t)i);
        lv_obj_add_event_cb(thermostat_mode_buttons[i], thermostat_mode_event_cb,
                            LV_EVENT_CLICKED, NULL);
    }

    lv_obj_t *fan_separator = lv_obj_create(controls_panel);
    lv_obj_set_size(fan_separator, 546, 2);
    lv_obj_set_pos(fan_separator, 20, 162);
    lv_obj_set_style_bg_color(fan_separator, lv_color_hex(0xE0E4E8), 0);
    lv_obj_set_style_bg_opa(fan_separator, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(fan_separator, 0, 0);
    lv_obj_clear_flag(fan_separator, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *fan_title = make_label(controls_panel, "VELOCITA VENTOLA", 16, 0x65717D);
    lv_obj_set_pos(fan_title, 20, 188);

    lv_obj_t *fan_minus = make_button(controls_panel, LV_SYMBOL_MINUS, 72, 68);
    lv_obj_set_pos(fan_minus, 24, 232);
    lv_obj_set_user_data(fan_minus, (void *)(intptr_t)-1);
    lv_obj_add_event_cb(fan_minus, thermostat_fan_event_cb, LV_EVENT_CLICKED, NULL);

    for (size_t i = 0; i < 5; i++) {
        thermostat_fan_levels[i] = lv_obj_create(controls_panel);
        lv_obj_set_size(thermostat_fan_levels[i], 50, 18 + (int32_t)i * 8);
        lv_obj_set_pos(thermostat_fan_levels[i], 126 + (int32_t)i * 60, 278 - (int32_t)i * 8);
        lv_obj_set_style_bg_color(thermostat_fan_levels[i], lv_color_hex(0xD5DAE0), 0);
        lv_obj_set_style_bg_opa(thermostat_fan_levels[i], LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(thermostat_fan_levels[i], 0, 0);
        lv_obj_set_style_radius(thermostat_fan_levels[i], 3, 0);
        lv_obj_clear_flag(thermostat_fan_levels[i], LV_OBJ_FLAG_SCROLLABLE);
    }

    lv_obj_t *fan_plus = make_button(controls_panel, LV_SYMBOL_PLUS, 72, 68);
    lv_obj_set_pos(fan_plus, 486, 232);
    lv_obj_set_user_data(fan_plus, (void *)(intptr_t)1);
    lv_obj_add_event_cb(fan_plus, thermostat_fan_event_cb, LV_EVENT_CLICKED, NULL);

    thermostat_fan_value_label = make_label(controls_panel, "--", 20, 0x1F5E9E);
    lv_obj_align(thermostat_fan_value_label, LV_ALIGN_TOP_MID, 0, 326);

    thermostat_lin_status_label = make_label(controls_panel, "LIN: OFFLINE", 16, 0xC62828);
    lv_obj_align(thermostat_lin_status_label, LV_ALIGN_BOTTOM_RIGHT, -20, -18);

    thermostat_control_button = make_button(controls_panel, "AUTO ZONE", 170, 44);
    lv_obj_set_pos(thermostat_control_button, 20, 366);
    style_button(thermostat_control_button, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(thermostat_control_button, thermostat_control_event_cb,
                        LV_EVENT_CLICKED, NULL);
}

static void show_clima_page(void);

static void climate_section_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    trv_schedule_page_open = false;
    climate_section = (climate_section_t)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
    show_clima_page();
}

static void add_climate_tabs(void)
{
    static const char *names[] = {"MACCHINA", "SERRANDE", "TERMOSTATICHE"};
    const int32_t tabs_width = 680;

    for (size_t i = 0; i < 3; i++) {
        lv_obj_t *button = make_small_button(content, names[i], 220, 48);
        lv_obj_set_pos(button, centered_x(tabs_width) + (int32_t)i * 230, 4);
        style_button(button,
                     climate_section == (climate_section_t)i ? 0x455A64 : 0xE7E9ED,
                     climate_section == (climate_section_t)i ? 0xFFFFFF : 0x111111);
        lv_obj_set_user_data(button, (void *)(intptr_t)i);
        lv_obj_add_event_cb(button, climate_section_event_cb, LV_EVENT_CLICKED, NULL);
    }
}

static void show_clima_page(void)
{
    if (trv_schedule_page_open) {
        show_trv_schedule_page();
        return;
    }

    clear_content();
    add_climate_tabs();

    if (climate_section == CLIMATE_DAMPERS) {
        show_climate_dampers();
    } else if (climate_section == CLIMATE_THERMOSTATICS) {
        show_climate_thermostatics();
    } else {
        show_climate_machine();
    }

    ui_refresh();
}

static void add_relay_row(lv_obj_t *parent, size_t index, int32_t x, int32_t y)
{
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_set_size(row, 450, 72);
    lv_obj_set_pos(row, x, y);
    lv_obj_set_style_bg_color(row, lv_color_hex(0xF7F8FA), 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row, lv_color_hex(0xD0D4DA), 0);
    lv_obj_set_style_border_width(row, 2, 0);
    lv_obj_set_style_radius(row, 6, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *name = make_label(row, modbus_relay_get_name(index), 20, 0x111111);
    lv_obj_set_pos(name, 18, 23);

    relay_state_labels[index] = make_label(row, "--", 26, 0x333333);
    lv_obj_align(relay_state_labels[index], LV_ALIGN_RIGHT_MID, -24, 0);
}

static void show_installer_relay(void)
{
    lv_obj_t *title = make_label(content, "Relay logici RS485", 26, 0x111111);
    lv_obj_set_pos(title, centered_x(956), 64);

    for (size_t i = 0; i < MODBUS_RELAY_COUNT; i++) {
        int32_t x = i < 4 ? centered_x(956) : centered_x(956) + 506;
        int32_t y = 110 + (int32_t)(i % 4) * 88;
        add_relay_row(content, i, x, y);
    }

    ui_refresh();
}

static lv_obj_t *add_shelly_panel(lv_obj_t *parent, const char *title, int32_t x, int32_t y, int32_t w, int32_t h)
{
    lv_obj_t *panel = lv_obj_create(parent);
    lv_obj_set_size(panel, w, h);
    lv_obj_set_pos(panel, x, y);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0xF7F8FA), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0xD0D4DA), 0);
    lv_obj_set_style_border_width(panel, 2, 0);
    lv_obj_set_style_radius(panel, 6, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);

    if (title != NULL && title[0] != '\0') {
        lv_obj_t *title_label = make_label(panel, title, 20, 0x111111);
        lv_obj_set_pos(title_label, 18, 14);
    }

    return panel;
}

static void shelly_dimmer_toggle_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    size_t index = (size_t)(uintptr_t)lv_event_get_user_data(e);
    shelly_dimmer_control(index, "toggle");
}

static void shelly_dimmer_slider_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    lv_obj_t *slider = lv_event_get_target(e);
    shelly_dimmer_slider_t *data = lv_event_get_user_data(e);
    if (data == NULL) {
        return;
    }

    int value = (int)lv_slider_get_value(slider);
    char text[8];
    snprintf(text, sizeof(text), "%d%%", value);
    lv_label_set_text(data->value_label, text);

    if (lv_event_get_code(e) == LV_EVENT_RELEASED) {
        shelly_dimmer_set_brightness(data->index, value);
    }
}

static void shelly_switch_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    size_t index = (size_t)(uintptr_t)lv_event_get_user_data(e);
    shelly_switch_toggle(index);
}

static void add_luci_dimmer_row(lv_obj_t *panel, size_t index, const char *name, int32_t y)
{
    const shelly_dimmer_status_t *dimmer = shelly_dimmer_at(index);
    int brightness = dimmer != NULL ? dimmer->brightness : 70;

    lv_obj_t *name_label = make_label(panel, name, 26, 0x111111);
    lv_obj_set_width(name_label, 150);
    lv_label_set_long_mode(name_label, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(name_label, 26, y + 10);
    
    lv_obj_t *toggle = make_small_button(panel, dimmer != NULL && dimmer->on ? "ON" : "OFF", 120, 44);
    lv_obj_set_pos(toggle, 700, y);
    style_button(toggle, dimmer != NULL && dimmer->on ? 0x2E7D32 : 0x455A64, 0xFFFFFF);
    lv_obj_add_event_cb(toggle, shelly_dimmer_toggle_event_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)index);

    lv_obj_t *slider = lv_slider_create(panel);
    lv_obj_set_size(slider, 290, 20);
    lv_obj_set_pos(slider, 270, y + 12);
    lv_slider_set_range(slider, 1, 100);
    lv_slider_set_value(slider, brightness, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(slider, lv_color_hex(0xD0D4DA), LV_PART_MAIN);
    lv_obj_set_style_bg_color(slider, lv_color_hex(0x1565C0), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(slider, lv_color_hex(0x1565C0), LV_PART_KNOB);

    char text[8];
    snprintf(text, sizeof(text), "%d%%", brightness);
    lv_obj_t *value_label = make_label(panel, text, 26, 0x1565C0);
    lv_obj_set_width(value_label, 70);
    lv_obj_set_pos(value_label, 600, y + 8);

    if (index < sizeof(shelly_dimmer_sliders) / sizeof(shelly_dimmer_sliders[0])) {
        shelly_dimmer_sliders[index] = (shelly_dimmer_slider_t){
            .index = index,
            .slider = slider,
            .value_label = value_label,
            .toggle = toggle,
        };
        lv_obj_add_event_cb(slider, shelly_dimmer_slider_event_cb, LV_EVENT_VALUE_CHANGED,
                            &shelly_dimmer_sliders[index]);
        lv_obj_add_event_cb(slider, shelly_dimmer_slider_event_cb, LV_EVENT_RELEASED,
                            &shelly_dimmer_sliders[index]);
    }

    lv_obj_t *separator = lv_obj_create(panel);
    lv_obj_set_size(separator, 650, 1);
    lv_obj_set_pos(separator, 26, y + 56);
    lv_obj_set_style_bg_color(separator, lv_color_hex(0xE0E3E7), 0);
    lv_obj_set_style_bg_opa(separator, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(separator, 0, 0);
    lv_obj_clear_flag(separator, LV_OBJ_FLAG_SCROLLABLE);
}

static void add_luci_switch_row(lv_obj_t *panel, size_t index, const char *name, int32_t y)
{
    const shelly_switch_status_t *sw = shelly_switch_at(index);
    lv_obj_t *name_label = make_label(panel, name, 26, 0x111111);
    lv_obj_set_width(name_label, 260);
    lv_label_set_long_mode(name_label, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(name_label, 26, y + 10);

    lv_obj_t *toggle = make_small_button(panel, sw != NULL && sw->on ? "ON" : "OFF", 120, 44);
    lv_obj_set_pos(toggle, 700, y);
    style_button(toggle, sw != NULL && sw->on ? 0x2E7D32 : 0x455A64, 0xFFFFFF);
    lv_obj_add_event_cb(toggle, shelly_switch_event_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)index);
    if (index < sizeof(shelly_switch_buttons) / sizeof(shelly_switch_buttons[0])) {
        shelly_switch_buttons[index] = toggle;
    }

    lv_obj_t *separator = lv_obj_create(panel);
    lv_obj_set_size(separator, 650, 1);
    lv_obj_set_pos(separator, 26, y + 56);
    lv_obj_set_style_bg_color(separator, lv_color_hex(0xE0E3E7), 0);
    lv_obj_set_style_bg_opa(separator, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(separator, 0, 0);
    lv_obj_clear_flag(separator, LV_OBJ_FLAG_SCROLLABLE);
}

static void shelly_cover_event_cb(lv_event_t *e)
{
    // Callback dei tre tasti di una singola tapparella: su, stop, giu.
    if (display_power_consume_wake_event()) {
        return;
    }

    shelly_cover_action_t *action = lv_event_get_user_data(e);
    if (action == NULL) {
        return;
    }

    shelly_cover_control(action->index, action->command);
}

static void shelly_cover_all_event_cb(lv_event_t *e)
{
    // Callback dei tasti globali APRI TUTTO / CHIUDI TUTTO.
    if (display_power_consume_wake_event()) {
        return;
    }

    const char *command = lv_event_get_user_data(e);
    if (command == NULL) {
        return;
    }

    // Invia lo stesso comando a tutte le tapparelle configurate in shelly.c.
    for (size_t i = 0; i < shelly_cover_count(); i++) {
        shelly_cover_control(i, command);
    }
}

static void add_shelly_cover_row(lv_obj_t *panel,
                                 size_t index,
                                 const char *name,
                                 const char *state,
                                 int32_t y,
                                 uint32_t color)
{
    /*
     * Riga singola tapparella.
     *
     * y e la quota verticale della riga dentro al pannello.
     * Cambiando y/row_gap in show_tapparelle_page() si spostano tutte le righe.
     */

    // Nome stanza: font 26, colore nero, larghezza massima 230 px.
    lv_obj_t *name_label = make_label(panel, name, 26, 0x111111);
    lv_obj_set_width(name_label, 230);
    // Se il nome e troppo lungo, LV_LABEL_LONG_DOT mette i puntini finali.
    lv_label_set_long_mode(name_label, LV_LABEL_LONG_DOT);
    // Posizione nome: x=28, y+13 per centrarlo verticalmente nella riga.
    lv_obj_set_pos(name_label, 28, y + 13);

    // Stato tapparella: stesso font del nome, colore passato dal parametro color.
    lv_obj_t *state_label = make_label(panel, state, 24, color);
    lv_obj_set_width(state_label, 190);
    lv_label_set_long_mode(state_label, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(state_label, LV_TEXT_ALIGN_LEFT, 0);
    // Posizione stato: x=290, allineato al nome.
    lv_obj_set_pos(state_label, 290, y + 13);
    if (index < sizeof(shelly_cover_status_labels) / sizeof(shelly_cover_status_labels[0])) {
        shelly_cover_status_labels[index] = state_label;
    }

    /*
     * Qui prepariamo i dati passati alle callback dei pulsanti.
     * Ogni pulsante riceve indice tapparella e comando testuale da inviare a shelly.c.
     */
    shelly_cover_actions[index][0] = (shelly_cover_action_t){.index = index, .command = "open"};
    shelly_cover_actions[index][1] = (shelly_cover_action_t){.index = index, .command = "stop"};
    shelly_cover_actions[index][2] = (shelly_cover_action_t){.index = index, .command = "close"};

    // Tasto SU: dimensione 78x54, verde.
    lv_obj_t *open = make_small_button(panel, LV_SYMBOL_UP, 78, 54);
    lv_obj_set_pos(open, 530, y);
    style_button(open, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(open, shelly_cover_event_cb, LV_EVENT_CLICKED, &shelly_cover_actions[index][0]);

    // Tasto STOP: dimensione 78x54, grigio/blu.
    lv_obj_t *stop = make_small_button(panel, LV_SYMBOL_PAUSE, 78, 54);
    lv_obj_set_pos(stop, 622, y);
    style_button(stop, 0x455A64, 0xFFFFFF);
    lv_obj_add_event_cb(stop, shelly_cover_event_cb, LV_EVENT_CLICKED, &shelly_cover_actions[index][1]);

    // Tasto GIU: dimensione 78x54, rosso.
    lv_obj_t *close = make_small_button(panel, LV_SYMBOL_DOWN, 78, 54);
    lv_obj_set_pos(close, 714, y);
    style_button(close, 0xC62828, 0xFFFFFF);
    lv_obj_add_event_cb(close, shelly_cover_event_cb, LV_EVENT_CLICKED, &shelly_cover_actions[index][2]);

    // Riga sottile di separazione tra una tapparella e la successiva.
    lv_obj_t *separator = lv_obj_create(panel);
    lv_obj_set_size(separator, 820, 1);
    lv_obj_set_pos(separator, 28, y + 64);
    lv_obj_set_style_bg_color(separator, lv_color_hex(0xE0E3E7), 0);
    lv_obj_set_style_bg_opa(separator, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(separator, 0, 0);
    lv_obj_clear_flag(separator, LV_OBJ_FLAG_SCROLLABLE);
}

static void show_tapparelle_page(void)
{
    clear_content();

    /*
     * Layout pagina tapparelle.
     *
     * panel_w: larghezza riquadro principale.
     * top_y: posizione verticale del riquadro dentro content.
     * first_row_y: y della prima riga tapparella.
     * row_gap: distanza verticale tra una riga e la successiva.
     */
    const int32_t panel_w = 900;
    const int32_t top_y = 0;
    const int32_t first_row_y = 96;
    const int32_t row_gap = 68;

    // Pannello principale. Titolo vuoto per recuperare spazio verticale.
    lv_obj_t *covers = add_shelly_panel(content, "", centered_x(panel_w), top_y, panel_w, 472);

    // Tasto globale APRI TUTTO: verde, largo 250 px.
    lv_obj_t *open_all = make_small_button(covers, LV_SYMBOL_UP "  APRI TUTTO", 250, 56);
    lv_obj_set_pos(open_all, 270, 22);
    style_button(open_all, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(open_all, shelly_cover_all_event_cb, LV_EVENT_CLICKED, "open");

    // Tasto globale CHIUDI TUTTO: rosso, largo 250 px.
    lv_obj_t *close_all = make_small_button(covers, LV_SYMBOL_DOWN "  CHIUDI TUTTO", 250, 56);
    lv_obj_set_pos(close_all, 540, 22);
    style_button(close_all, 0xC62828, 0xFFFFFF);
    lv_obj_add_event_cb(close_all, shelly_cover_all_event_cb, LV_EVENT_CLICKED, "close");

    // Righe tapparelle. Il secondo parametro e l'indice usato da shelly.c.
    char cover_text[5][32];
    for (size_t i = 0; i < 5; i++) {
        format_shelly_cover_status(i, cover_text[i], sizeof(cover_text[i]));
    }
    add_shelly_cover_row(covers, 0, "Sala", cover_text[0], first_row_y, 0x455A64);
    add_shelly_cover_row(covers, 1, "Camera", cover_text[1], first_row_y + row_gap, 0x455A64);
    add_shelly_cover_row(covers, 2, "Open-space", cover_text[2], first_row_y + row_gap * 2, 0x455A64);
    add_shelly_cover_row(covers, 3, "Bagno", cover_text[3], first_row_y + row_gap * 3, 0x455A64);
    add_shelly_cover_row(covers, 4, "Cucina", cover_text[4], first_row_y + row_gap * 4, 0x455A64);
}

static void show_luci_page(void)
{
    clear_content();

    const int32_t panel_w = 900;
    const int32_t top_y = 0;

    lv_obj_t *lights = add_shelly_panel(content, "", centered_x(panel_w), top_y, panel_w, 450); //408
    add_luci_dimmer_row(lights, 0, "Sala", 68);
    add_luci_dimmer_row(lights, 1, "Camera", 138);
    add_luci_switch_row(lights, 0, "Disimpegno", 218);
    add_luci_switch_row(lights, 1, "Ingresso", 278);
    add_luci_switch_row(lights, 2, "Aplick", 338);
}

static void show_wifi_web_page(void)
{
    clear_content();

    lv_obj_t *title = make_label(content, "WiFi / Web", 26, 0x111111);
    lv_obj_set_pos(title, centered_x(940), 38);

    lv_obj_t *panel = lv_obj_create(content);
    lv_obj_set_size(panel, 940, 290);
    lv_obj_set_pos(panel, centered_x(940), 110);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0xF7F8FA), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0xD0D4DA), 0);
    lv_obj_set_style_border_width(panel, 2, 0);
    lv_obj_set_style_radius(panel, 6, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);

    wifi_status_label = make_label(panel, "Stato: --", 26, 0x111111);
    lv_obj_set_pos(wifi_status_label, 26, 28);

    wifi_ip_label = make_label(panel, "IP: --", 26, 0x111111);
    lv_obj_set_pos(wifi_ip_label, 26, 88);

    wifi_ap_label = make_label(panel, "AP: --", 20, 0x333333);
    lv_obj_set_pos(wifi_ap_label, 26, 154);

    wifi_web_label = make_label(panel, "Web: --", 20, 0x333333);
    lv_obj_set_pos(wifi_web_label, 26, 210);

    ui_refresh();
}

static void installer_update_pin_label(void)
{
    char hidden[6] = {0};
    for (size_t i = 0; i < installer_pin_length && i < sizeof(hidden) - 1; i++) {
        hidden[i] = '*';
    }
    lv_label_set_text(installer_pin_label, hidden[0] != '\0' ? hidden : "-----");
}

static void installer_pin_key_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    const char *key = lv_event_get_user_data(e);
    if (strcmp(key, "DEL") == 0) {
        if (installer_pin_length > 0) {
            installer_pin[--installer_pin_length] = '\0';
        }
    } else if (strcmp(key, "OK") == 0) {
        if (strcmp(installer_pin, "12345") == 0) {
            installer_unlocked = true;
            installer_section = INSTALLER_SENSORS;
            installer_pin_length = 0;
            installer_pin[0] = '\0';
            show_installer_page();
            return;
        }

        installer_pin_length = 0;
        installer_pin[0] = '\0';
        lv_label_set_text(installer_status_label, "PIN ERRATO");
        lv_obj_set_style_text_color(installer_status_label, lv_color_hex(0xC62828), 0);
    } else if (installer_pin_length < sizeof(installer_pin) - 1) {
        installer_pin[installer_pin_length++] = key[0];
        installer_pin[installer_pin_length] = '\0';
    }

    installer_update_pin_label();
}

static void show_installer_login(void)
{
    clear_content();
    installer_pin_length = 0;
    installer_pin[0] = '\0';

    lv_obj_t *title = make_label(content, "IMPOSTAZIONI INSTALLATORE", 26, 0x111111);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 24);

    installer_pin_label = make_label(content, "-----", 26, 0x1565C0);
    lv_obj_set_width(installer_pin_label, 260);
    lv_obj_set_style_text_align(installer_pin_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(installer_pin_label, LV_ALIGN_TOP_MID, 0, 75);

    installer_status_label = make_label(content, "Inserire PIN", 20, 0x455A64);
    lv_obj_align(installer_status_label, LV_ALIGN_TOP_MID, 0, 115);

    static const char *keys[12] = {
        "1", "2", "3",
        "4", "5", "6",
        "7", "8", "9",
        "DEL", "0", "OK",
    };

    const int32_t start_x = 344;
    const int32_t start_y = 160;
    for (size_t i = 0; i < 12; i++) {
        lv_obj_t *button = make_small_button(content, keys[i], 96, 64);
        lv_obj_set_pos(button,
                       start_x + (int32_t)(i % 3) * 112,
                       start_y + (int32_t)(i / 3) * 72);
        if (strcmp(keys[i], "OK") == 0) {
            style_button(button, 0x2E7D32, 0xFFFFFF);
        } else if (strcmp(keys[i], "DEL") == 0) {
            style_button(button, 0xC62828, 0xFFFFFF);
        }
        lv_obj_add_event_cb(button, installer_pin_key_event_cb, LV_EVENT_CLICKED, (void *)keys[i]);
    }
}

static void installer_section_event_cb(lv_event_t *e)
{
    installer_section = (installer_section_t)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
    show_installer_page();
}

static void add_installer_tabs(void)
{
    static const char *names[] = {
        "ZONE", "SHELLY", "WIFI", "DISPLAY", "RELAY", "DATA/ORA"
    };
    const int32_t tabs_width = 920;

    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        lv_obj_t *button = make_small_button(content, names[i], 140, 48);
        lv_obj_set_pos(button, centered_x(tabs_width) + (int32_t)i * 156, 4);
        style_button(button,
                     installer_section == (installer_section_t)i ? 0x455A64 : 0xE7E9ED,
                     installer_section == (installer_section_t)i ? 0xFFFFFF : 0x111111);
        lv_obj_set_user_data(button, (void *)(intptr_t)i);
        lv_obj_add_event_cb(button, installer_section_event_cb, LV_EVENT_CLICKED, NULL);
    }
}

static void installer_prepare_zone_assignments(void)
{
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        if (sonoff_zigbee_get_zone_config(i, &installer_zone_configs[i]) != ESP_OK) {
            installer_zone_configs[i] = (sonoff_zigbee_zone_config_t){
                .damper_index = i < SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT
                    ? (uint8_t)i : SONOFF_ZIGBEE_DAMPER_NONE,
            };
        }
        if (i >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT) {
            installer_zone_configs[i].sensor_ieee_address = 0;
            installer_zone_configs[i].damper_index = SONOFF_ZIGBEE_DAMPER_NONE;
        }
    }
    installer_zone_dirty = false;
    installer_zone_setup_ready = true;
}

static void installer_format_zigbee_name(uint64_t ieee_address, char *text,
                                         size_t text_size)
{
    if (ieee_address == 0) {
        snprintf(text, text_size, "NESSUNO");
        return;
    }
    sonoff_zigbee_device_info_t device;
    if (sonoff_zigbee_get_device_by_ieee(ieee_address, &device) != ESP_OK) {
        /* L'IEEE e ancora configurato: manca solo la risposta ZbInfo runtime. */
        snprintf(text, text_size, "ASSOCIATO (offline)\nIEEE ...%04llX",
                 (unsigned long long)(ieee_address & 0xFFFFU));
    } else {
        const char *name = device.name[0] != '\0' ? device.name :
                           device.model[0] != '\0' ? device.model :
                           "Dispositivo Zigbee";
        if (device.short_address_valid) {
            snprintf(text, text_size, "%.22s\nID 0x%04X",
                     name, device.short_address);
        } else {
            snprintf(text, text_size, "%.22s\nIEEE ...%04llX", name,
                     (unsigned long long)(device.ieee_address & 0xFFFFU));
        }
    }
}

static bool installer_select_next_device(size_t zone_index,
                                         sonoff_zigbee_device_type_t type)
{
    size_t count = sonoff_zigbee_device_count(type);
    uint64_t current = type == SONOFF_ZIGBEE_DEVICE_SENSOR ?
        installer_zone_configs[zone_index].sensor_ieee_address :
        installer_zone_configs[zone_index].trv_ieee_address;

    /* La sequenza visibile e: Nessuno, dispositivi liberi, Nessuno.
     * L'associazione della zona corrente non e considerata occupata. */
    bool current_seen = current == 0;
    uint64_t selected_ieee = 0;
    for (size_t i = 0; i < count; i++) {
        sonoff_zigbee_device_info_t device;
        if (sonoff_zigbee_get_device(type, i, &device) != ESP_OK) {
            continue;
        }
        if (!current_seen) {
            if (device.ieee_address == current) {
                current_seen = true;
            }
            continue;
        }

        bool occupied = false;
        for (size_t other = 0; other < SONOFF_ZIGBEE_ZONE_COUNT; other++) {
            if (other == zone_index) {
                continue;
            }
            uint64_t other_ieee = type == SONOFF_ZIGBEE_DEVICE_SENSOR ?
                installer_zone_configs[other].sensor_ieee_address :
                installer_zone_configs[other].trv_ieee_address;
            if (other_ieee == device.ieee_address) {
                occupied = true;
                break;
            }
        }
        if (!occupied) {
            selected_ieee = device.ieee_address;
            break;
        }
    }

    /* Se l'associazione corrente non e piu nell'elenco (dispositivo offline),
     * il tocco successivo porta comunque a Nessuno senza perderla altrove. */
    if (!current_seen) {
        selected_ieee = 0;
    }
    if (type == SONOFF_ZIGBEE_DEVICE_SENSOR) {
        installer_zone_configs[zone_index].sensor_ieee_address = selected_ieee;
    } else {
        installer_zone_configs[zone_index].trv_ieee_address = selected_ieee;
    }
    return selected_ieee != current;
}

static bool installer_select_next_damper(size_t zone_index)
{
    uint8_t current = installer_zone_configs[zone_index].damper_index;
    unsigned start = current == SONOFF_ZIGBEE_DAMPER_NONE ? 0U :
                     (unsigned)current + 1U;

    for (unsigned candidate = start; candidate < SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT; candidate++) {
        bool occupied = false;
        for (size_t other = 0; other < SONOFF_ZIGBEE_ZONE_COUNT; other++) {
            if (other != zone_index &&
                installer_zone_configs[other].damper_index == candidate) {
                occupied = true;
                break;
            }
        }
        if (!occupied) {
            installer_zone_configs[zone_index].damper_index = (uint8_t)candidate;
            return current != candidate;
        }
    }

    installer_zone_configs[zone_index].damper_index = SONOFF_ZIGBEE_DAMPER_NONE;
    return current != SONOFF_ZIGBEE_DAMPER_NONE;
}

static bool installer_zone_assignments_valid(void)
{
    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        uint8_t damper = installer_zone_configs[i].damper_index;
        if (i >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT &&
            (installer_zone_configs[i].sensor_ieee_address != 0 ||
             damper != SONOFF_ZIGBEE_DAMPER_NONE)) {
            return false;
        }
        if (damper != SONOFF_ZIGBEE_DAMPER_NONE &&
            damper >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT) {
            return false;
        }
        for (size_t other = i + 1; other < SONOFF_ZIGBEE_ZONE_COUNT; other++) {
            if (installer_zone_configs[i].sensor_ieee_address != 0 &&
                installer_zone_configs[i].sensor_ieee_address ==
                    installer_zone_configs[other].sensor_ieee_address) {
                return false;
            }
            if (installer_zone_configs[i].trv_ieee_address != 0 &&
                installer_zone_configs[i].trv_ieee_address ==
                    installer_zone_configs[other].trv_ieee_address) {
                return false;
            }
            if (damper != SONOFF_ZIGBEE_DAMPER_NONE &&
                damper == installer_zone_configs[other].damper_index) {
                return false;
            }
        }
    }
    return true;
}

static void installer_zone_selection_event_cb(lv_event_t *e)
{
    zone_setup_action_t *action = lv_event_get_user_data(e);
    if (action == NULL || action->zone_index >= SONOFF_ZIGBEE_ZONE_COUNT) {
        return;
    }
    if (action->zone_index >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT &&
        action->field != ZONE_SETUP_TRV) {
        return;
    }
    bool changed = false;
    if (action->field == ZONE_SETUP_SENSOR) {
        changed = installer_select_next_device(action->zone_index,
                                               SONOFF_ZIGBEE_DEVICE_SENSOR);
    } else if (action->field == ZONE_SETUP_TRV) {
        changed = installer_select_next_device(action->zone_index,
                                               SONOFF_ZIGBEE_DEVICE_TRV);
    } else {
        changed = installer_select_next_damper(action->zone_index);
    }
    installer_zone_dirty = installer_zone_dirty || changed;
    show_installer_page();
}

static void installer_zigbee_refresh_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    if (active_page == PAGE_SETUP && installer_section == INSTALLER_SENSORS) {
        show_installer_page();
    }
}

static void installer_scan_sensors_event_cb(lv_event_t *e)
{
    (void)e;
    esp_err_t err = sonoff_zigbee_refresh_devices();
    if (installer_status_label != NULL) {
        lv_label_set_text(installer_status_label,
                          err == ESP_OK ? "Aggiornamento dispositivi richiesto..." :
                                          "Bridge SONOFF non disponibile");
        lv_obj_set_style_text_color(installer_status_label,
                                    lv_color_hex(err == ESP_OK ? 0x1565C0 : 0xC62828), 0);
    }
    if (err == ESP_OK) {
        lv_timer_t *timer = lv_timer_create(installer_zigbee_refresh_timer_cb, 1500, NULL);
        lv_timer_set_repeat_count(timer, 1);
    }
}

static void installer_back_event_cb(lv_event_t *e)
{
    (void)e;
    show_installer_page();
}

static void installer_save_sensor_assignments_event_cb(lv_event_t *e)
{
    (void)e;
    bool valid = installer_zone_assignments_valid();
    bool saved = valid &&
        sonoff_zigbee_configure_zones(installer_zone_configs,
                                      SONOFF_ZIGBEE_ZONE_COUNT) == ESP_OK;
    if (saved) {
        installer_zone_setup_ready = false;
        installer_prepare_zone_assignments();
    }
    show_installer_page();

    if (installer_status_label != NULL) {
        lv_label_set_text(installer_status_label,
                          saved ? "Configurazione zone salvata" :
                                  "Configurazione non valida o salvataggio fallito");
        lv_obj_set_style_text_color(installer_status_label,
                                    lv_color_hex(saved ? 0x2E7D32 : 0xC62828), 0);
    }
}

static void show_installer_sensors(void)
{
    if (!installer_zone_setup_ready) {
        installer_prepare_zone_assignments();
    }

    size_t sensor_count = sonoff_zigbee_device_count(SONOFF_ZIGBEE_DEVICE_SENSOR);
    size_t trv_count = sonoff_zigbee_device_count(SONOFF_ZIGBEE_DEVICE_TRV);
    char found_text[80];
    snprintf(found_text, sizeof(found_text), "%u sensori, %u TRV rilevati",
             (unsigned)sensor_count, (unsigned)trv_count);
    installer_status_label = make_label(content, found_text, 16,
                                        sensor_count > 0 && trv_count > 0 ? 0x455A64 : 0xC62828);
    lv_obj_set_pos(installer_status_label, 54, 58);

    if (installer_scan_button != NULL) {
        lv_obj_clear_flag(installer_scan_button, LV_OBJ_FLAG_HIDDEN);
    }

    lv_obj_t *head_zone = make_label(content, "Zona", 16, 0x455A64);
    lv_obj_set_pos(head_zone, 62, 84);
    lv_obj_t *head_sensor = make_label(content, "Sensore SONOFF Zigbee", 16, 0x455A64);
    lv_obj_set_pos(head_sensor, 195, 84);
    lv_obj_t *head_trv = make_label(content, "TRV SONOFF", 16, 0x455A64);
    lv_obj_set_pos(head_trv, 490, 84);
    lv_obj_t *head_damper = make_label(content, "Serranda", 16, 0x455A64);
    lv_obj_set_pos(head_damper, 785, 84);

    for (size_t i = 0; i < SONOFF_ZIGBEE_ZONE_COUNT; i++) {
        bool trv_only = i >= SONOFF_ZIGBEE_CLIMATE_ZONE_COUNT;
        lv_obj_t *row = lv_obj_create(content);
        lv_obj_set_size(row, 900, 70);
        lv_obj_set_pos(row, centered_x(900), 104 + (int32_t)i * 78);
        lv_obj_set_style_bg_color(row, lv_color_hex(0xF7F8FA), 0);
        lv_obj_set_style_border_color(row, lv_color_hex(0xD0D4DA), 0);
        lv_obj_set_style_border_width(row, 2, 0);
        lv_obj_set_style_radius(row, 6, 0);
        lv_obj_set_style_pad_all(row, 0, 0);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *name = make_label(row, thermostatic_zone_name(i), 20, 0x111111);
        lv_obj_set_pos(name, 12, 22);

        char sensor_name[64];
        char trv_name[64];
        char damper_name[24];
        installer_format_zigbee_name(installer_zone_configs[i].sensor_ieee_address,
                                     sensor_name, sizeof(sensor_name));
        installer_format_zigbee_name(installer_zone_configs[i].trv_ieee_address,
                                     trv_name, sizeof(trv_name));
        if (trv_only) {
            snprintf(sensor_name, sizeof(sensor_name), "INTERNO TRV");
            snprintf(damper_name, sizeof(damper_name), "NESSUNA");
        } else if (installer_zone_configs[i].damper_index == SONOFF_ZIGBEE_DAMPER_NONE) {
            snprintf(damper_name, sizeof(damper_name), "NESSUNO");
        } else {
            snprintf(damper_name, sizeof(damper_name), "Serranda %u",
                     (unsigned)(installer_zone_configs[i].damper_index + 1));
        }

        lv_obj_t *sensor = make_small_button(row, sensor_name, 240, 50);
        lv_obj_set_pos(sensor, 140, 10);
        lv_obj_t *sensor_label = lv_obj_get_child(sensor, 0);
        lv_obj_set_style_text_font(sensor_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_align(sensor_label, LV_TEXT_ALIGN_CENTER, 0);
        style_button(sensor, trv_only ? 0xD9DDE2 :
                     installer_zone_configs[i].sensor_ieee_address ? 0x455A64 : 0xE7E9ED,
                     trv_only ? 0x65717D :
                     installer_zone_configs[i].sensor_ieee_address ? 0xFFFFFF : 0x111111);
        zone_setup_actions[i][0] = (zone_setup_action_t){i, ZONE_SETUP_SENSOR};
        if (trv_only) {
            lv_obj_add_state(sensor, LV_STATE_DISABLED);
        } else {
            lv_obj_add_event_cb(sensor, installer_zone_selection_event_cb, LV_EVENT_CLICKED,
                                &zone_setup_actions[i][0]);
        }

        lv_obj_t *trv = make_small_button(row, trv_name, 240, 50);
        lv_obj_set_pos(trv, 400, 10);
        lv_obj_t *trv_label = lv_obj_get_child(trv, 0);
        lv_obj_set_style_text_font(trv_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_align(trv_label, LV_TEXT_ALIGN_CENTER, 0);
        style_button(trv, installer_zone_configs[i].trv_ieee_address ? 0x455A64 : 0xE7E9ED,
                     installer_zone_configs[i].trv_ieee_address ? 0xFFFFFF : 0x111111);
        zone_setup_actions[i][1] = (zone_setup_action_t){i, ZONE_SETUP_TRV};
        lv_obj_add_event_cb(trv, installer_zone_selection_event_cb, LV_EVENT_CLICKED,
                            &zone_setup_actions[i][1]);

        lv_obj_t *damper = make_small_button(row, damper_name, 180, 50);
        lv_obj_set_pos(damper, 670, 10);
        style_button(damper,
                     trv_only ? 0xD9DDE2 :
                     installer_zone_configs[i].damper_index != SONOFF_ZIGBEE_DAMPER_NONE ?
                         0x455A64 : 0xE7E9ED,
                     trv_only ? 0x65717D :
                     installer_zone_configs[i].damper_index != SONOFF_ZIGBEE_DAMPER_NONE ?
                         0xFFFFFF : 0x111111);
        zone_setup_actions[i][2] = (zone_setup_action_t){i, ZONE_SETUP_DAMPER};
        if (trv_only) {
            lv_obj_add_state(damper, LV_STATE_DISABLED);
        } else {
            lv_obj_add_event_cb(damper, installer_zone_selection_event_cb, LV_EVENT_CLICKED,
                                &zone_setup_actions[i][2]);
        }
    }

    lv_obj_t *hint = make_label(content,
                                "Bagno: usa il sensore interno della TRV, senza serranda",
                                16, 0x455A64);
    lv_obj_set_pos(hint, 54, 430);

    lv_obj_t *save = make_small_button(content, "SALVA", 180, 50);
    lv_obj_set_pos(save, 745, 418);
    style_button(save, installer_zone_dirty ? 0x2E7D32 : 0xD9DDE2,
                 installer_zone_dirty ? 0xFFFFFF : 0x777777);
    if (!installer_zone_dirty) {
        lv_obj_add_state(save, LV_STATE_DISABLED);
    }
    lv_obj_add_event_cb(save, installer_save_sensor_assignments_event_cb, LV_EVENT_CLICKED, NULL);
}

static void installer_shelly_view_event_cb(lv_event_t *e)
{
    installer_shelly_covers = (bool)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
    show_installer_page();
}

static void installer_edit_shelly_event_cb(lv_event_t *e)
{
    shelly_config_action_t *action = lv_event_get_user_data(e);
    if (action != NULL) {
        show_shelly_ip_editor(action->type, action->index);
    }
}

static void installer_ip_update_label(void)
{
    lv_label_set_text(installer_ip_label, installer_ip[0] != '\0' ? installer_ip : "IP non configurato");
}

static void installer_ip_key_event_cb(lv_event_t *e)
{
    const char *key = lv_event_get_user_data(e);
    size_t length = strlen(installer_ip);

    if (strcmp(key, "DEL") == 0) {
        if (length > 0) {
            installer_ip[length - 1] = '\0';
        }
    } else if (length < sizeof(installer_ip) - 1) {
        installer_ip[length] = key[0];
        installer_ip[length + 1] = '\0';
    }
    installer_ip_update_label();
}

static void installer_ip_clear_event_cb(lv_event_t *e)
{
    (void)e;
    installer_ip[0] = '\0';
    installer_ip_update_label();
}

static void installer_ip_save_event_cb(lv_event_t *e)
{
    (void)e;
    bool saved = shelly_config_set_ip(pending_shelly_type, pending_shelly_index, installer_ip);
    show_installer_page();
    if (installer_status_label != NULL) {
        lv_label_set_text(installer_status_label,
                          saved ? "Indirizzo IP salvato" : "Indirizzo IP non valido");
        lv_obj_set_style_text_color(installer_status_label,
                                    lv_color_hex(saved ? 0x2E7D32 : 0xC62828), 0);
    }
}

static void show_shelly_ip_editor(shelly_device_type_t type, size_t index)
{
    clear_content();
    pending_shelly_type = type;
    pending_shelly_index = index;
    snprintf(installer_ip, sizeof(installer_ip), "%s", shelly_config_ip(type, index));

    char title_text[72];
    snprintf(title_text, sizeof(title_text), "INDIRIZZO IP - %s", shelly_config_name(type, index));
    lv_obj_t *title = make_label(content, title_text, 26, 0x111111);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 22);

    lv_obj_t *ip_box = lv_obj_create(content);
    lv_obj_set_size(ip_box, 440, 64);
    lv_obj_set_pos(ip_box, 274, 74);
    lv_obj_set_style_bg_color(ip_box, lv_color_hex(0xF7F8FA), 0);
    lv_obj_set_style_border_color(ip_box, lv_color_hex(0x1565C0), 0);
    lv_obj_set_style_border_width(ip_box, 2, 0);
    lv_obj_set_style_radius(ip_box, 6, 0);
    lv_obj_clear_flag(ip_box, LV_OBJ_FLAG_SCROLLABLE);

    installer_ip_label = make_label(ip_box, "", 26, 0x1565C0);
    lv_obj_center(installer_ip_label);
    installer_ip_update_label();

    static const char *keys[12] = {
        "1", "2", "3",
        "4", "5", "6",
        "7", "8", "9",
        ".", "0", "DEL",
    };

    for (size_t i = 0; i < 12; i++) {
        lv_obj_t *button = make_small_button(content, keys[i], 88, 58);
        lv_obj_set_pos(button,
                       280 + (int32_t)(i % 3) * 102,
                       160 + (int32_t)(i / 3) * 66);
        if (strcmp(keys[i], "DEL") == 0) {
            style_button(button, 0xC62828, 0xFFFFFF);
        }
        lv_obj_add_event_cb(button, installer_ip_key_event_cb, LV_EVENT_CLICKED, (void *)keys[i]);
    }

    lv_obj_t *save = make_small_button(content, "SALVA", 180, 64);
    lv_obj_set_pos(save, 630, 190);
    style_button(save, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(save, installer_ip_save_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *clear = make_small_button(content, "CANCELLA IP", 180, 64);
    lv_obj_set_pos(clear, 630, 270);
    style_button(clear, 0xC62828, 0xFFFFFF);
    lv_obj_add_event_cb(clear, installer_ip_clear_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *cancel = make_small_button(content, "INDIETRO", 180, 64);
    lv_obj_set_pos(cancel, 630, 350);
    lv_obj_add_event_cb(cancel, installer_back_event_cb, LV_EVENT_CLICKED, NULL);
}

static void add_installer_shelly_row(size_t row_index,
                                     shelly_device_type_t type,
                                     size_t device_index,
                                     int32_t y)
{
    lv_obj_t *row = lv_obj_create(content);
    lv_obj_set_size(row, 840, 60);
    lv_obj_set_pos(row, centered_x(840), y);
    lv_obj_set_style_bg_color(row, lv_color_hex(0xF7F8FA), 0);
    lv_obj_set_style_border_color(row, lv_color_hex(0xD0D4DA), 0);
    lv_obj_set_style_border_width(row, 1, 0);
    lv_obj_set_style_radius(row, 4, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *name = make_label(row, shelly_config_name(type, device_index), 20, 0x111111);
    lv_obj_set_width(name, 280);
    lv_label_set_long_mode(name, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(name, 18, 18);

    const char *ip = shelly_config_ip(type, device_index);
    lv_obj_t *ip_label = make_label(row, ip[0] != '\0' ? ip : "IP non configurato", 20,
                                    ip[0] != '\0' ? 0x2E7D32 : 0xC62828);
    lv_obj_set_pos(ip_label, 320, 18);

    shelly_config_actions[row_index] = (shelly_config_action_t){.type = type, .index = device_index};
    lv_obj_t *edit = make_small_button(row, "MODIFICA", 130, 46);
    lv_obj_set_pos(edit, 684, 6);
    lv_obj_add_event_cb(edit, installer_edit_shelly_event_cb, LV_EVENT_CLICKED,
                        &shelly_config_actions[row_index]);
}

static void show_installer_shelly(void)
{
    lv_obj_t *covers = make_small_button(content, "TAPPARELLE", 180, 44);
    lv_obj_set_pos(covers, 315, 62);
    style_button(covers, installer_shelly_covers ? 0x1565C0 : 0xE7E9ED,
                 installer_shelly_covers ? 0xFFFFFF : 0x111111);
    lv_obj_set_user_data(covers, (void *)(intptr_t)true);
    lv_obj_add_event_cb(covers, installer_shelly_view_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *lights = make_small_button(content, "LUCI", 180, 44);
    lv_obj_set_pos(lights, 505, 62);
    style_button(lights, !installer_shelly_covers ? 0x1565C0 : 0xE7E9ED,
                 !installer_shelly_covers ? 0xFFFFFF : 0x111111);
    lv_obj_set_user_data(lights, (void *)(intptr_t)false);
    lv_obj_add_event_cb(lights, installer_shelly_view_event_cb, LV_EVENT_CLICKED, NULL);

    installer_status_label = make_label(content, "Toccare MODIFICA per inserire l'indirizzo IP", 16, 0x455A64);
    lv_obj_set_pos(installer_status_label, 92, 112);

    if (installer_shelly_covers) {
        for (size_t i = 0; i < shelly_config_count(SHELLY_DEVICE_COVER) && i < 5; i++) {
            add_installer_shelly_row(i, SHELLY_DEVICE_COVER, i, 136 + (int32_t)i * 66);
        }
    } else {
        size_t row = 0;
        for (size_t i = 0; i < shelly_config_count(SHELLY_DEVICE_DIMMER) && row < 5; i++, row++) {
            add_installer_shelly_row(row, SHELLY_DEVICE_DIMMER, i, 136 + (int32_t)row * 66);
        }
        for (size_t i = 0; i < shelly_config_count(SHELLY_DEVICE_SWITCH) && row < 5; i++, row++) {
            add_installer_shelly_row(row, SHELLY_DEVICE_SWITCH, i, 136 + (int32_t)row * 66);
        }
    }
}

static void installer_wifi_field_event_cb(lv_event_t *e)
{
    if (wifi_keyboard != NULL) {
        lv_keyboard_set_textarea(wifi_keyboard, lv_event_get_target(e));
    }
}

static void installer_wifi_save_event_cb(lv_event_t *e)
{
    (void)e;
    const char *ssid = lv_textarea_get_text(wifi_ssid_textarea);
    const char *password = lv_textarea_get_text(wifi_password_textarea);
    bool saved = wifi_web_set_credentials(ssid, password);

    show_installer_page();
    if (installer_status_label != NULL) {
        lv_label_set_text(installer_status_label,
                          saved ? "Credenziali salvate - connessione in corso" :
                                  "SSID vuoto o password non valida");
        lv_obj_set_style_text_color(installer_status_label,
                                    lv_color_hex(saved ? 0x2E7D32 : 0xC62828), 0);
    }
}

static void show_wifi_credentials_editor(void)
{
    clear_content();

    lv_obj_t *title = make_label(content, "CONFIGURAZIONE WIFI", 26, 0x111111);
    lv_obj_set_pos(title, 16, 2);

    lv_obj_t *ssid_label = make_label(content, "SSID", 20, 0x111111);
    lv_obj_set_pos(ssid_label, 16, 54);
    wifi_ssid_textarea = lv_textarea_create(content);
    lv_obj_set_size(wifi_ssid_textarea, 310, 44);
    lv_obj_set_pos(wifi_ssid_textarea, 76, 40);
    lv_textarea_set_one_line(wifi_ssid_textarea, true);
    lv_textarea_set_max_length(wifi_ssid_textarea, 32);
    lv_textarea_set_text(wifi_ssid_textarea, wifi_web_get_ssid());
    lv_obj_set_style_text_font(wifi_ssid_textarea, &lv_font_montserrat_20, 0);

    lv_obj_t *password_label = make_label(content, "Password", 20, 0x111111);
    lv_obj_set_pos(password_label, 400, 54);
    wifi_password_textarea = lv_textarea_create(content);
    lv_obj_set_size(wifi_password_textarea, 300, 44);
    lv_obj_set_pos(wifi_password_textarea, 505, 40);
    lv_textarea_set_one_line(wifi_password_textarea, true);
    lv_textarea_set_max_length(wifi_password_textarea, 64);
    lv_textarea_set_password_mode(wifi_password_textarea, true);
    lv_textarea_set_text(wifi_password_textarea, wifi_web_get_password());
    lv_obj_set_style_text_font(wifi_password_textarea, &lv_font_montserrat_20, 0);

    lv_obj_t *save = make_small_button(content, "SALVA", 86, 44);
    lv_obj_set_pos(save, 814, 40);
    style_button(save, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(save, installer_wifi_save_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *back = make_small_button(content, "BACK", 92, 44);
    lv_obj_set_pos(back, 908, 40);
    lv_obj_add_event_cb(back, installer_back_event_cb, LV_EVENT_CLICKED, NULL);

    wifi_keyboard = lv_keyboard_create(content);
    lv_obj_set_size(wifi_keyboard, 996, 388);
    lv_obj_align(wifi_keyboard, LV_ALIGN_TOP_MID, 0, 92);
    lv_obj_set_style_pad_all(wifi_keyboard, 4, LV_PART_MAIN);
    lv_obj_set_style_pad_row(wifi_keyboard, 4, LV_PART_MAIN);
    lv_obj_set_style_pad_column(wifi_keyboard, 4, LV_PART_MAIN);
    lv_obj_set_style_text_font(wifi_keyboard, &lv_font_montserrat_22, LV_PART_ITEMS);
    lv_keyboard_set_mode(wifi_keyboard, LV_KEYBOARD_MODE_TEXT_LOWER);
    lv_keyboard_set_textarea(wifi_keyboard, wifi_ssid_textarea);

    lv_obj_add_event_cb(wifi_ssid_textarea, installer_wifi_field_event_cb, LV_EVENT_FOCUSED, NULL);
    lv_obj_add_event_cb(wifi_password_textarea, installer_wifi_field_event_cb, LV_EVENT_FOCUSED, NULL);
}

static void installer_wifi_edit_event_cb(lv_event_t *e)
{
    (void)e;
    show_wifi_credentials_editor();
}

static void show_installer_wifi(void)
{
    const wifi_web_status_t *wifi = wifi_web_get_status();

    lv_obj_t *panel = lv_obj_create(content);
    lv_obj_set_size(panel, 760, 240);
    lv_obj_set_pos(panel, centered_x(760), 100);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0xF7F8FA), 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0xD0D4DA), 0);
    lv_obj_set_style_border_width(panel, 2, 0);
    lv_obj_set_style_radius(panel, 6, 0);
    lv_obj_set_style_pad_all(panel, 0, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title = make_label(panel, "Rete WiFi", 26, 0x111111);
    lv_obj_set_pos(title, 24, 20);

    lv_obj_t *ssid = make_label(panel, wifi_web_get_ssid(), 26, 0x1565C0);
    lv_obj_set_pos(ssid, 24, 72);

    installer_status_label = make_label(panel, wifi->status, 20,
                                        wifi->sta_connected ? 0x2E7D32 : 0xC62828);
    lv_obj_set_pos(installer_status_label, 24, 124);

    char ip_text[40];
    snprintf(ip_text, sizeof(ip_text), "IP: %s", wifi->ip);
    lv_obj_t *ip = make_label(panel, ip_text, 20, 0x455A64);
    lv_obj_set_pos(ip, 24, 168);

    lv_obj_t *edit = make_small_button(panel, "MODIFICA", 180, 60);
    lv_obj_set_pos(edit, 550, 88);
    style_button(edit, 0x1565C0, 0xFFFFFF);
    lv_obj_add_event_cb(edit, installer_wifi_edit_event_cb, LV_EVENT_CLICKED, NULL);
}

static void installer_brightness_event_cb(lv_event_t *e)
{
    lv_obj_t *slider = lv_event_get_target(e);
    int brightness = (int)lv_slider_get_value(slider);

    char text[16];
    snprintf(text, sizeof(text), "%d%%", brightness);
    lv_label_set_text(brightness_value_label, text);

    bool save = lv_event_get_code(e) == LV_EVENT_RELEASED;
    display_power_set_brightness(brightness, save);
    if (save && installer_status_label != NULL) {
        lv_label_set_text(installer_status_label, "Luminosita salvata");
        lv_obj_set_style_text_color(installer_status_label, lv_color_hex(0x2E7D32), 0);
    }
}

static void show_installer_display(void)
{
    lv_obj_t *title = make_label(content, "Luminosita display", 26, 0x111111);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 110);

    lv_obj_t *slider = lv_slider_create(content);
    lv_obj_set_size(slider, 620, 28);
    lv_obj_align(slider, LV_ALIGN_TOP_MID, -40, 210);
    lv_slider_set_range(slider, 10, 100);
    lv_slider_set_value(slider, display_power_get_brightness(), LV_ANIM_OFF);
    lv_obj_set_style_bg_color(slider, lv_color_hex(0xD0D4DA), LV_PART_MAIN);
    lv_obj_set_style_bg_color(slider, lv_color_hex(0x1565C0), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(slider, lv_color_hex(0x1565C0), LV_PART_KNOB);

    char brightness_text[16];
    snprintf(brightness_text, sizeof(brightness_text), "%d%%", display_power_get_brightness());
    brightness_value_label = make_label(content, brightness_text, 26, 0x1565C0);
    lv_obj_set_width(brightness_value_label, 100);
    lv_obj_align(brightness_value_label, LV_ALIGN_TOP_MID, 350, 198);

    lv_obj_add_event_cb(slider, installer_brightness_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(slider, installer_brightness_event_cb, LV_EVENT_RELEASED, NULL);

    installer_status_label = make_label(content,
                                        "La regolazione viene applicata subito e salvata al rilascio",
                                        20, 0x455A64);
    lv_obj_align(installer_status_label, LV_ALIGN_TOP_MID, 0, 285);

    lv_obj_t *note = make_label(content,
                                "Valore minimo 10% - massimo 100%",
                                20, 0x111111);
    lv_obj_align(note, LV_ALIGN_TOP_MID, 0, 340);
}

static void datetime_update_current_labels(void)
{
    if (datetime_date_label == NULL || datetime_time_label == NULL ||
        datetime_weekday_label == NULL || datetime_status_label == NULL) {
        return;
    }

    struct tm local_now;
    if (!rtc_time_get_local(&local_now)) {
        lv_label_set_text(datetime_date_label, "Data: --/--/----");
        lv_label_set_text(datetime_time_label, "Ora: --:--:--");
        lv_label_set_text(datetime_weekday_label, "Giorno: --");
        lv_label_set_text(datetime_status_label, "OROLOGIO DA IMPOSTARE");
        lv_obj_set_style_text_color(datetime_status_label, lv_color_hex(0xC62828), 0);
        return;
    }

    char value[48];
    snprintf(value, sizeof(value), "Data: %02d/%02d/%04d",
             local_now.tm_mday, local_now.tm_mon + 1, local_now.tm_year + 1900);
    lv_label_set_text(datetime_date_label, value);

    snprintf(value, sizeof(value), "Ora: %02d:%02d:%02d (%s)",
             local_now.tm_hour, local_now.tm_min, local_now.tm_sec,
             local_now.tm_isdst > 0 ? "CEST" : "CET");
    lv_label_set_text(datetime_time_label, value);

    snprintf(value, sizeof(value), "Giorno: %s",
             rtc_time_weekday_name(local_now.tm_wday));
    lv_label_set_text(datetime_weekday_label, value);

    if (rtc_time_battery_is_low()) {
        lv_label_set_text(datetime_status_label, "BATTERIA RTC SCARICA");
        lv_obj_set_style_text_color(datetime_status_label, lv_color_hex(0xC62828), 0);
    } else if (rtc_time_is_network_synced()) {
        lv_label_set_text(datetime_status_label, "Ora sincronizzata automaticamente da Internet");
        lv_obj_set_style_text_color(datetime_status_label, lv_color_hex(0x2E7D32), 0);
    } else {
        lv_label_set_text(datetime_status_label,
                          "Orologio RTC valido - attesa sincronizzazione Internet");
        lv_obj_set_style_text_color(datetime_status_label, lv_color_hex(0x2E7D32), 0);
    }
}

static void datetime_build_number_options(char *buffer, size_t buffer_size,
                                          int first, int last, int digits)
{
    size_t used = 0;
    buffer[0] = '\0';
    for (int value = first; value <= last && used < buffer_size; value++) {
        int written = snprintf(buffer + used, buffer_size - used,
                               value == last ? "%0*d" : "%0*d\n",
                               digits, value);
        if (written < 0 || (size_t)written >= buffer_size - used) {
            break;
        }
        used += (size_t)written;
    }
}

static lv_obj_t *datetime_make_roller(const char *options, int32_t x,
                                      int32_t width, uint32_t selected)
{
    lv_obj_t *roller = lv_roller_create(content);
    lv_obj_set_size(roller, width, 142);
    lv_obj_set_pos(roller, x, 232);
    lv_roller_set_visible_row_count(roller, 3);
    lv_roller_set_options(roller, options, LV_ROLLER_MODE_NORMAL);
    lv_roller_set_selected(roller, selected, LV_ANIM_OFF);
    lv_obj_set_style_text_font(roller, &lv_font_montserrat_20, 0);
    lv_obj_set_style_bg_color(roller, lv_color_hex(0xEEF1F4), 0);
    lv_obj_set_style_bg_color(roller, lv_color_hex(0x455A64), LV_PART_SELECTED);
    lv_obj_set_style_text_color(roller, lv_color_hex(0xFFFFFF), LV_PART_SELECTED);
    return roller;
}

static void datetime_save_event_cb(lv_event_t *e)
{
    (void)e;
    if (datetime_day_roller == NULL || datetime_month_roller == NULL ||
        datetime_year_roller == NULL || datetime_hour_roller == NULL ||
        datetime_minute_roller == NULL) {
        return;
    }

    int day = (int)lv_roller_get_selected(datetime_day_roller) + 1;
    int month = (int)lv_roller_get_selected(datetime_month_roller) + 1;
    int year = (int)lv_roller_get_selected(datetime_year_roller) + 2024;
    int hour = (int)lv_roller_get_selected(datetime_hour_roller);
    int minute = (int)lv_roller_get_selected(datetime_minute_roller);
    esp_err_t err = rtc_time_set_local(year, month, day, hour, minute, 0);

    datetime_update_current_labels();
    if (err == ESP_OK) {
        lv_label_set_text(datetime_status_label, "Data e ora salvate nell'RTC");
        lv_obj_set_style_text_color(datetime_status_label, lv_color_hex(0x2E7D32), 0);
    } else {
        lv_label_set_text(datetime_status_label,
                          "Data/ora non valida: controllare i valori");
        lv_obj_set_style_text_color(datetime_status_label, lv_color_hex(0xC62828), 0);
    }
}

static void show_installer_datetime(void)
{
    static char day_options[96];
    static char month_options[40];
    static char year_options[384];
    static char hour_options[72];
    static char minute_options[180];
    static bool options_ready;
    if (!options_ready) {
        datetime_build_number_options(day_options, sizeof(day_options), 1, 31, 2);
        datetime_build_number_options(month_options, sizeof(month_options), 1, 12, 2);
        datetime_build_number_options(year_options, sizeof(year_options), 2024, 2099, 4);
        datetime_build_number_options(hour_options, sizeof(hour_options), 0, 23, 2);
        datetime_build_number_options(minute_options, sizeof(minute_options), 0, 59, 2);
        options_ready = true;
    }

    datetime_date_label = make_label(content, "Data: --/--/----", 26, 0x111111);
    lv_obj_set_pos(datetime_date_label, 70, 74);
    datetime_time_label = make_label(content, "Ora: --:--:--", 26, 0x111111);
    lv_obj_set_pos(datetime_time_label, 370, 74);
    datetime_weekday_label = make_label(content, "Giorno: --", 26, 0x111111);
    lv_obj_set_pos(datetime_weekday_label, 720, 74);

    lv_obj_t *hint = make_label(content,
                                "Automatica con Internet oppure manuale (ora italiana, 24 ore)",
                                20, 0x455A64);
    lv_obj_align(hint, LV_ALIGN_TOP_MID, 0, 128);

    static const char *titles[] = {"GIORNO", "MESE", "ANNO", "ORA", "MINUTI"};
    static const int32_t positions[] = {96, 236, 376, 566, 706};
    for (size_t i = 0; i < 5; i++) {
        lv_obj_t *title = make_label(content, titles[i], 16, 0x65717D);
        lv_obj_set_width(title, i == 2 ? 150 : 110);
        lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_pos(title, positions[i], 194);
    }

    struct tm selected = {
        .tm_year = 2026 - 1900,
        .tm_mon = 0,
        .tm_mday = 1,
    };
    (void)rtc_time_get_local(&selected);

    datetime_day_roller = datetime_make_roller(day_options, positions[0], 110,
                                                (uint32_t)(selected.tm_mday - 1));
    datetime_month_roller = datetime_make_roller(month_options, positions[1], 110,
                                                  (uint32_t)selected.tm_mon);
    datetime_year_roller = datetime_make_roller(year_options, positions[2], 150,
                                                 (uint32_t)(selected.tm_year + 1900 - 2024));
    datetime_hour_roller = datetime_make_roller(hour_options, positions[3], 110,
                                                 (uint32_t)selected.tm_hour);
    datetime_minute_roller = datetime_make_roller(minute_options, positions[4], 110,
                                                   (uint32_t)selected.tm_min);

    lv_obj_t *save = make_small_button(content, "SALVA DATA E ORA", 220, 52);
    lv_obj_set_pos(save, 746, 397);
    style_button(save, 0x2E7D32, 0xFFFFFF);
    lv_obj_add_event_cb(save, datetime_save_event_cb, LV_EVENT_CLICKED, NULL);

    datetime_status_label = make_label(content, "", 20, 0x455A64);
    lv_obj_set_pos(datetime_status_label, 70, 411);
    datetime_update_current_labels();
}

static void show_installer_page(void)
{
    if (installer_scan_button != NULL) {
        lv_obj_add_flag(installer_scan_button, LV_OBJ_FLAG_HIDDEN);
    }

    if (!installer_unlocked) {
        show_installer_login();
        return;
    }

    clear_content();
    add_installer_tabs();

    if (installer_section == INSTALLER_SENSORS) {
        show_installer_sensors();
    } else if (installer_section == INSTALLER_SHELLY) {
        show_installer_shelly();
    } else if (installer_section == INSTALLER_WIFI) {
        show_installer_wifi();
    } else if (installer_section == INSTALLER_DISPLAY) {
        show_installer_display();
    } else if (installer_section == INSTALLER_RELAY) {
        show_installer_relay();
    } else {
        show_installer_datetime();
    }
}

static void home_update_clock(void)
{
    if (home_time_label == NULL || home_date_label == NULL ||
        home_weekday_label == NULL || home_status_label == NULL ||
        home_internet_label == NULL) {
        return;
    }

    const wifi_web_status_t *wifi = wifi_web_get_status();
    bool wifi_connected = wifi != NULL && wifi->sta_connected;
    bool internet_connected = wifi != NULL && wifi->internet_connected;
    lv_label_set_text(home_internet_label,
                      internet_connected ? LV_SYMBOL_WIFI "  INTERNET" :
                                           LV_SYMBOL_WIFI "  WIFI");
    lv_obj_set_style_text_color(home_internet_label,
                                lv_color_hex(internet_connected ? 0x66D17A :
                                             wifi_connected ? 0xFFB74D : 0x78909C), 0);

    struct tm local_now;
    if (!rtc_time_get_local(&local_now)) {
        lv_label_set_text(home_time_label, "--:--");
        lv_label_set_text(home_date_label, "-- / -- / ----");
        lv_label_set_text(home_weekday_label, "OROLOGIO NON IMPOSTATO");
        lv_label_set_text(home_status_label, "Impostare data e ora nel menu SETUP");
        lv_obj_set_style_text_color(home_status_label, lv_color_hex(0xFFB74D), 0);
        return;
    }

    char value[48];
    snprintf(value, sizeof(value), "%02d:%02d", local_now.tm_hour, local_now.tm_min);
    lv_label_set_text(home_time_label, value);

    snprintf(value, sizeof(value), "%02d / %02d / %04d",
             local_now.tm_mday, local_now.tm_mon + 1, local_now.tm_year + 1900);
    lv_label_set_text(home_date_label, value);

    snprintf(value, sizeof(value), "%s", rtc_time_weekday_name(local_now.tm_wday));
    lv_label_set_text(home_weekday_label, value);

    if (rtc_time_battery_is_low()) {
        lv_label_set_text(home_status_label, "Batteria RTC scarica");
        lv_obj_set_style_text_color(home_status_label, lv_color_hex(0xFFB74D), 0);
    } else {
        lv_label_set_text(home_status_label, "Tocca lo schermo per continuare");
        lv_obj_set_style_text_color(home_status_label, lv_color_hex(0xB9CBE0), 0);
    }
}

static void set_navigation_visible(bool visible)
{
    lv_obj_t *navigation[] = {
        home_nav, clima_nav, tapp_nav, luci_nav, wifi_web_nav, setup_nav,
    };
    for (size_t i = 0; i < sizeof(navigation) / sizeof(navigation[0]); i++) {
        if (visible) {
            lv_obj_clear_flag(navigation[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(navigation[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void show_home_page(void);

static void show_home_after_wake_async(void *user_data)
{
    (void)user_data;
    if (active_page != PAGE_HOME) {
        last_page = active_page;
    }
    active_page = PAGE_HOME;
    show_active_page();
}

static void show_home_on_display_wake(void)
{
    /* Il callback arriva dall'evento globale del touch. Rimandiamo la
     * ricostruzione della pagina alla successiva iterazione LVGL, dopo che
     * l'elaborazione del primo tocco e stata fermata. */
    lv_async_call(show_home_after_wake_async, NULL);
}

static void home_open_last_event_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }

    active_page = last_page;
    show_active_page();
}

static void home_nav_event_cb(lv_event_t *e)
{
    (void)e;
    if (display_power_consume_wake_event()) {
        return;
    }

    if (active_page != PAGE_HOME) {
        last_page = active_page;
    }
    active_page = PAGE_HOME;
    show_active_page();
}

static void show_home_page(void)
{
    set_navigation_visible(false);
    lv_obj_set_pos(content, 0, 0);
    lv_obj_set_size(content, 1024, 600);
    clear_content();
    lv_obj_set_style_bg_color(content, lv_color_hex(0x102A43), 0);

    lv_obj_t *panel = lv_obj_create(content);
    lv_obj_set_size(panel, 850, 460);
    lv_obj_align(panel, LV_ALIGN_CENTER, 0, -8);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0x173F5F), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0x3B82B6), 0);
    lv_obj_set_style_border_width(panel, 2, 0);
    lv_obj_set_style_radius(panel, 24, 0);
    lv_obj_set_style_shadow_color(panel, lv_color_hex(0x071A2B), 0);
    lv_obj_set_style_shadow_width(panel, 28, 0);
    lv_obj_set_style_shadow_opa(panel, LV_OPA_40, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title = make_label(panel, "CONTROLLO CASA", 20, 0x8FC7EA);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 38);
    lv_obj_set_style_text_letter_space(title, 5, 0);

    home_internet_label = make_label(panel, LV_SYMBOL_WIFI "  INTERNET", 20, 0x78909C);
    lv_obj_align(home_internet_label, LV_ALIGN_TOP_LEFT, 24, 22);

    lv_obj_t *logo = lv_image_create(panel);
    lv_image_set_src(logo, &treimpianti_logo);
    lv_obj_align(logo, LV_ALIGN_TOP_RIGHT, -22, 12);

    home_time_label = lv_label_create(panel);
    lv_label_set_text(home_time_label, "--:--");
    lv_obj_set_style_text_font(home_time_label, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(home_time_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_letter_space(home_time_label, 8, 0);
    lv_obj_align(home_time_label, LV_ALIGN_TOP_MID, 0, 100);

    lv_obj_t *separator = lv_obj_create(panel);
    lv_obj_set_size(separator, 360, 3);
    lv_obj_align(separator, LV_ALIGN_TOP_MID, 0, 177);
    lv_obj_set_style_bg_color(separator, lv_color_hex(0x4FC3F7), 0);
    lv_obj_set_style_bg_opa(separator, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(separator, 0, 0);
    lv_obj_set_style_radius(separator, LV_RADIUS_CIRCLE, 0);
    lv_obj_clear_flag(separator, LV_OBJ_FLAG_SCROLLABLE);

    home_weekday_label = make_label(panel, "--", 26, 0xDCEAF5);
    lv_obj_align(home_weekday_label, LV_ALIGN_TOP_MID, 0, 214);
    lv_obj_set_style_text_letter_space(home_weekday_label, 3, 0);

    home_date_label = make_label(panel, "-- / -- / ----", 26, 0xFFFFFF);
    lv_obj_align(home_date_label, LV_ALIGN_TOP_MID, 0, 268);

    home_status_label = make_label(panel, "", 20, 0xB9CBE0);
    lv_obj_align(home_status_label, LV_ALIGN_BOTTOM_MID, 0, -45);

    /* Overlay trasparente: qualunque punto della Home riapre l'ultima pagina. */
    lv_obj_t *touch = lv_obj_create(content);
    lv_obj_set_size(touch, 1024, 600);
    lv_obj_set_pos(touch, 0, 0);
    lv_obj_set_style_bg_opa(touch, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(touch, 0, 0);
    lv_obj_clear_flag(touch, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(touch, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(touch, home_open_last_event_cb, LV_EVENT_CLICKED, NULL);

    home_update_clock();
}

static void update_nav_style(void)
{
    style_button(clima_nav, active_page == PAGE_CLIMA ? 0xD71920 : 0xE7E9ED,
                 active_page == PAGE_CLIMA ? 0xFFFFFF : 0x111111);
    style_button(tapp_nav, active_page == PAGE_TAPPARELLE ? 0xD71920 : 0xE7E9ED,
                 active_page == PAGE_TAPPARELLE ? 0xFFFFFF : 0x111111);
    style_button(luci_nav, active_page == PAGE_LUCI ? 0xD71920 : 0xE7E9ED,
                 active_page == PAGE_LUCI ? 0xFFFFFF : 0x111111);
    style_button(wifi_web_nav, active_page == PAGE_WIFI_WEB ? 0xD71920 : 0xE7E9ED,
                 active_page == PAGE_WIFI_WEB ? 0xFFFFFF : 0x111111);
    style_button(setup_nav, active_page == PAGE_SETUP ? 0x455A64 : 0xE7E9ED,
                 active_page == PAGE_SETUP ? 0xFFFFFF : 0x111111);
}

static void show_active_page(void)
{
    if (installer_scan_button != NULL) {
        lv_obj_add_flag(installer_scan_button, LV_OBJ_FLAG_HIDDEN);
    }

    if (active_page == PAGE_HOME) {
        show_home_page();
        return;
    }

    set_navigation_visible(true);
    lv_obj_set_pos(content, 0, 88);
    lv_obj_set_size(content, 1024, 512);
    update_nav_style();

    if (active_page == PAGE_CLIMA) {
        show_clima_page();
    } else if (active_page == PAGE_TAPPARELLE) {
        show_tapparelle_page();
    } else if (active_page == PAGE_LUCI) {
        show_luci_page();
    } else if (active_page == PAGE_WIFI_WEB) {
        show_wifi_web_page();
    } else {
        show_installer_page();
    }
}

static void nav_event_cb(lv_event_t *e)
{
    if (display_power_consume_wake_event()) {
        return;
    }

    page_t requested_page = (page_t)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
    if (requested_page != PAGE_SETUP) {
        installer_unlocked = false;
        installer_pin_length = 0;
        installer_pin[0] = '\0';
    }

    trv_schedule_page_open = false;
    active_page = requested_page;
    last_page = requested_page;
    show_active_page();
}

void ui_create(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_clean(scr);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0xF2F4F7), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    home_nav = make_button(scr, LV_SYMBOL_HOME, 112, 58);
    lv_obj_set_pos(home_nav, 66, 18);
    style_button(home_nav, 0x455A64, 0xFFFFFF);
    lv_obj_add_event_cb(home_nav, home_nav_event_cb, LV_EVENT_CLICKED, NULL);

    clima_nav = make_button(scr, "CLIMA", 112, 58);
    lv_obj_set_pos(clima_nav, 190, 18);
    lv_obj_set_user_data(clima_nav, (void *)(intptr_t)PAGE_CLIMA);
    lv_obj_add_event_cb(clima_nav, nav_event_cb, LV_EVENT_CLICKED, NULL);

    tapp_nav = make_button(scr, "TAPP", 112, 58);
    lv_obj_set_pos(tapp_nav, 314, 18);
    lv_obj_set_user_data(tapp_nav, (void *)(intptr_t)PAGE_TAPPARELLE);
    lv_obj_add_event_cb(tapp_nav, nav_event_cb, LV_EVENT_CLICKED, NULL);

    luci_nav = make_button(scr, "LUCI", 112, 58);
    lv_obj_set_pos(luci_nav, 438, 18);
    lv_obj_set_user_data(luci_nav, (void *)(intptr_t)PAGE_LUCI);
    lv_obj_add_event_cb(luci_nav, nav_event_cb, LV_EVENT_CLICKED, NULL);

    wifi_web_nav = make_button(scr, "WEB", 112, 58);
    lv_obj_set_pos(wifi_web_nav, 562, 18);
    lv_obj_set_user_data(wifi_web_nav, (void *)(intptr_t)PAGE_WIFI_WEB);
    lv_obj_add_event_cb(wifi_web_nav, nav_event_cb, LV_EVENT_CLICKED, NULL);

    setup_nav = make_button(scr, "SETUP", 112, 58);
    lv_obj_set_pos(setup_nav, 686, 18);
    lv_obj_set_user_data(setup_nav, (void *)(intptr_t)PAGE_SETUP);
    lv_obj_add_event_cb(setup_nav, nav_event_cb, LV_EVENT_CLICKED, NULL);

    installer_scan_button = make_small_button(scr, "AGGIORNA", 150, 42);
    lv_obj_set_pos(installer_scan_button, 810, 26);
    style_button(installer_scan_button, 0x1565C0, 0xFFFFFF);
    lv_obj_add_event_cb(installer_scan_button, installer_scan_sensors_event_cb,
                        LV_EVENT_CLICKED, NULL);
    lv_obj_add_flag(installer_scan_button, LV_OBJ_FLAG_HIDDEN);

    content = lv_obj_create(scr);
    lv_obj_set_size(content, 1024, 512);
    lv_obj_set_pos(content, 0, 88);
    lv_obj_set_style_bg_color(content, lv_color_hex(0xF2F4F7), 0);
    lv_obj_set_style_bg_opa(content, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(content, 0, 0);
    lv_obj_set_style_radius(content, 0, 0);
    lv_obj_clear_flag(content, LV_OBJ_FLAG_SCROLLABLE);

    int32_t persisted_trv_shutdown = 0;
    trv_global_shutdown_active =
        storage_load_i32(TRV_GLOBAL_ACTIVE_KEY, &persisted_trv_shutdown) &&
        persisted_trv_shutdown != 0;
    ESP_LOGI(TAG, "Spegnimento globale TRV al boot: %s",
             trv_global_shutdown_active ? "ATTIVO" : "non attivo");

    display_power_set_wake_callback(show_home_on_display_wake);
    show_active_page();
}
