idf_component_register(
    SRCS "sonoff_zigbee.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES
        espressif__cjson
        esp_timer
        freertos
        mongoose
        nvs_flash)
