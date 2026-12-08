#include "lua_sdk.h"

#include <string.h>

static const cc_lua_module pocket_modules[] = {
#include "lua_sdk_sources.inc"
};

size_t pocket_lua_sdk_module_count(void)
{
    return sizeof(pocket_modules) / sizeof(pocket_modules[0]);
}

const cc_lua_module *pocket_lua_sdk_modules(void)
{
    return pocket_modules;
}

bool pocket_lua_sdk_reserved_path(const char *path)
{
    return path && strncmp(path, "sdk/pocket/", 11) == 0;
}
