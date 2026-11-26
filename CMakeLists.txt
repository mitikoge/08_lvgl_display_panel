# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)
cmake_policy(SET CMP0079 NEW)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(EXTRA_COMPONENT_DIRS
    ./components/bsp_extra
    )

add_compile_options(-Wno-format)
project(lvgl_demo_v9)

if(TARGET lvgl_port_lib)
    target_compile_definitions(lvgl_port_lib PRIVATE
        LV_COLOR_FORMAT_RGB565_SWAPPED=LV_COLOR_FORMAT_RGB565)
endif()

idf_component_get_property(AUDIO_PLAYER_LIB chmorgan__esp-audio-player COMPONENT_LIB)
if(AUDIO_PLAYER_LIB)
    target_link_libraries(${AUDIO_PLAYER_LIB} PUBLIC idf::esp_driver_i2s)
    target_compile_options(${AUDIO_PLAYER_LIB} PRIVATE -Wno-error=ignored-qualifiers)
endif()

idf_component_get_property(WAVESHARE_BSP_LIB waveshare__esp32_p4_wifi6_touch_lcd_7b COMPONENT_LIB)
if(WAVESHARE_BSP_LIB)
    target_link_libraries(${WAVESHARE_BSP_LIB} PUBLIC
        idf::esp_driver_i2s
        idf::esp_driver_ledc)
endif()
