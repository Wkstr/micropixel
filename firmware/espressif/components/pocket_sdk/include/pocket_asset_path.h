#pragma once

#include <stdbool.h>
#include <string.h>

static inline bool pocket_asset_path_valid(const char *path)
{
    if (strncmp(path, "assets/", 7) != 0)
        return false;
    const char *name = path + 7;
    if (!*name || *name == '.' || strlen(name) > 24 || strstr(name, ".."))
        return false;
    for (const char *c = name; *c; ++c) {
        if ((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') ||
            (*c >= '0' && *c <= '9') || *c == '_' || *c == '-' || *c == '.')
            continue;
        return false;
    }
    const char *ext = strrchr(name, '.');
    return ext && (!strcmp(ext, ".png") || !strcmp(ext, ".jpg") || !strcmp(ext, ".jpeg") ||
                   !strcmp(ext, ".wav") || !strcmp(ext, ".json") || !strcmp(ext, ".txt"));
}
