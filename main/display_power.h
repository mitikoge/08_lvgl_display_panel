#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "lvgl.h"

typedef void (*display_power_wake_callback_t)(void);

void display_power_init(lv_display_t *display);
void display_power_set_wake_callback(display_power_wake_callback_t callback);
void display_power_update(void);
uint32_t display_power_get_inactive_time(void);
bool display_power_consume_wake_event(void);
int display_power_get_brightness(void);
void display_power_set_brightness(int percent, bool save);
