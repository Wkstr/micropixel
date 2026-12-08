#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "cc_lua/sandbox.h"

#ifdef __cplusplus
extern "C" {
#endif

size_t pocket_lua_sdk_module_count(void);
const cc_lua_module *pocket_lua_sdk_modules(void);
bool pocket_lua_sdk_reserved_path(const char *path);

#ifdef __cplusplus
}
#endif
