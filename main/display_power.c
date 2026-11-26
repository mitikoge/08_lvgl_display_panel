#include "display_power.h"

#include "bsp/display.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"

#include "storage.h"

static const char *TAG = "display_power";
static const int DISPLAY_DEFAULT_BRIGHTNESS_PERCENT = 35;
static const uint32_t DISPLAY_SLEEP_TIMEOUT_MS = 60000;
static const uint32_t TOUCH_WAKE_WINDOW_MS = 5000;

static lv_display_t *active_display;
static bool backlight_on = true;
static bool ignore_wake_event;
static int active_brightness_percent = DISPLAY_DEFAULT_BRIGHTNESS_PERCENT;
static display_power_wake_callback_t wake_callback;

static void display_power_touch_event_cb(lv_event_t *e)
{
    (void)e;
    if (backlight_on || active_display == NULL) {
        return;
    }

    /*
     * L'evento del dispositivo touch arriva prima dell'evento del pulsante.
     * La prima ditata riaccende soltanto il display e non esegue comandi.
     */
    bsp_display_brightness_set(active_brightness_percent);
    backlight_on = true;
    ignore_wake_event = false;
    lv_display_trigger_activity(active_display);

    if (wake_callback != NULL) {
        wake_callback();
    }

    lv_indev_t *indev = bsp_display_get_input_dev();
    if (indev != NULL) {
        lv_indev_stop_processing(indev);
    }

    ESP_LOGI(TAG, "Backlight on by touch");
}

void display_power_set_wake_callback(display_power_wake_callback_t callback)
{
    wake_callback = callback;
}

void display_power_init(lv_display_t *display)
{
    int32_t saved_brightness;
    if (storage_load_i32("brightness", &saved_brightness) && saved_brightness >= 10 && saved_brightness <= 100) {
        active_brightness_percent = (int)saved_brightness;
    }

    active_display = display;
    backlight_on = true;
    ignore_wake_event = false;
    bsp_display_brightness_set(active_brightness_percent);
    lv_display_trigger_activity(active_display);

    lv_indev_t *indev = bsp_display_get_input_dev();
    if (indev != NULL) {
        lv_indev_add_event_cb(indev, display_power_touch_event_cb, LV_EVENT_PRESSED, NULL);
    }
}

void display_power_update(void)
{
    if (active_display == NULL) {
        return;
    }

    uint32_t inactive_ms = lv_display_get_inactive_time(active_display);

    if (backlight_on && inactive_ms > DISPLAY_SLEEP_TIMEOUT_MS) {
        bsp_display_backlight_off();
        backlight_on = false;
        ESP_LOGI(TAG, "Backlight off");
        return;
    }

    if (!backlight_on && inactive_ms < TOUCH_WAKE_WINDOW_MS) {
        bsp_display_brightness_set(active_brightness_percent);
        backlight_on = true;
        ignore_wake_event = true;

        lv_indev_t *indev = bsp_display_get_input_dev();
        if (indev != NULL) {
            lv_indev_wait_release(indev);
        }

        lv_display_trigger_activity(active_display);
        if (wake_callback != NULL) {
            wake_callback();
        }
        ESP_LOGI(TAG, "Backlight on");
    }
}

uint32_t display_power_get_inactive_time(void)
{
    return active_display != NULL ? lv_display_get_inactive_time(active_display) : 0;
}

bool display_power_consume_wake_event(void)
{
    if (!ignore_wake_event) {
        return false;
    }

    ignore_wake_event = false;
    return true;
}

int display_power_get_brightness(void)
{
    return active_brightness_percent;
}

void display_power_set_brightness(int percent, bool save)
{
    if (percent < 10) {
        percent = 10;
    } else if (percent > 100) {
        percent = 100;
    }

    active_brightness_percent = percent;
    if (backlight_on) {
        bsp_display_brightness_set(active_brightness_percent);
    }
    if (save) {
        storage_save_i32("brightness", active_brightness_percent);
        ESP_LOGI(TAG, "Brightness saved: %d%%", active_brightness_percent);
    }
}
