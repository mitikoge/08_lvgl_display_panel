#pragma once

#include <stdbool.h>

void ui_create(void);
void ui_refresh(void);

/** Stato e comando condivisi dal pulsante GUI e dalla pagina web. */
bool ui_trv_global_power_is_on(void);
bool ui_trv_global_set_power(bool power_on);
