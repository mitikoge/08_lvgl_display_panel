#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SENSORS_ROM_SIZE 8

void sensors_init(void);
void sensors_update(void);
size_t sensors_scan(void);
size_t sensors_discovered_count(void);
bool sensors_get_discovered(size_t index, uint8_t rom[SENSORS_ROM_SIZE], float *temperature, bool *temperature_valid);
bool sensors_get_zone_rom(size_t zone_index, uint8_t rom[SENSORS_ROM_SIZE]);
bool sensors_assign_zone(size_t zone_index, size_t sensor_index);
bool sensors_assign_all(const size_t *zone_sensor_indices, size_t zone_count);
void sensors_format_rom(const uint8_t rom[SENSORS_ROM_SIZE], char *text, size_t text_size);
