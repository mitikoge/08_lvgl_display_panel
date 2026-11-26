#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void storage_init(void);
void storage_load_climate(void);
void storage_save_climate(void);

bool storage_load_blob(const char *key, void *data, size_t expected_size);
bool storage_save_blob(const char *key, const void *data, size_t size);
bool storage_load_string(const char *key, char *value, size_t value_size);
bool storage_save_string(const char *key, const char *value);
bool storage_load_i32(const char *key, int32_t *value);
bool storage_save_i32(const char *key, int32_t value);
