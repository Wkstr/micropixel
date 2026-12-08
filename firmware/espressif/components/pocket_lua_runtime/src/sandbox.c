#include "cc_lua/sandbox.h"
#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"
#include "esp_timer.h"
#include <stdlib.h>
#include <string.h>
#include <limits.h>
_Static_assert(sizeof(lua_Integer) == 8, "lua54-v1 requires 64-bit integers");
_Static_assert(sizeof(lua_Number) == 8, "lua54-v1 requires 64-bit floating point");

typedef union {
    size_t bytes;
    long double align_float;
    void *align_pointer;
} allocation_header;

typedef struct {
    char *name;
    uint8_t *source;
    size_t size;
    int reference;
    int loading;
    int compiled;
} module;

struct cc_lua_vm {
    cc_lua_config config;
    lua_State *state;
    module *modules;
    size_t count, bytes, peak;
    uint8_t *io;
    int entry, faulted, readonly, loading;
    cc_lua_status failure;
    uint64_t instructions, started;
    uint64_t random_state;
    uint32_t host_calls;
    const char *requested_export;
    const char *requested_entry;
    const uint8_t *request;
    size_t request_size;
    uint8_t *response;
    size_t capacity, response_size;
    char error[192];
};

static void *standard_realloc(void *context, void *pointer, size_t size)
{
    (void)context;
    if (!size) {
        free(pointer);
        return NULL;
    }
    return realloc(pointer, size);
}

static cc_lua_vm *owner(lua_State *state);

static uint64_t random_u64(cc_lua_vm *vm)
{
    uint64_t value = vm->random_state;
    value ^= value >> 12;
    value ^= value << 25;
    value ^= value >> 27;
    vm->random_state = value;
    return value * UINT64_C(2685821657736338717);
}

static void random_seed(cc_lua_vm *vm)
{
    uint64_t seed = (uint64_t)esp_timer_get_time() ^ (uint64_t)(uintptr_t)vm;
    vm->random_state = seed ? seed : UINT64_C(0x9e3779b97f4a7c15);
    for (int i = 0; i < 8; ++i)
        (void)random_u64(vm);
}

static int safe_random(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    const int arguments = lua_gettop(state);
    const uint64_t value = random_u64(vm);
    lua_Integer low, up;
    if (arguments == 0) {
        lua_pushnumber(state, (lua_Number)(value >> 11) / 9007199254740992.0);
        return 1;
    }
    if (arguments == 1) {
        low = 1;
        up = luaL_checkinteger(state, 1);
        if (up == 0) {
            lua_pushinteger(state, (lua_Integer)value);
            return 1;
        }
    } else if (arguments == 2) {
        low = luaL_checkinteger(state, 1);
        up = luaL_checkinteger(state, 2);
    } else {
        return luaL_error(state, "wrong number of arguments");
    }
    luaL_argcheck(state, low <= up, 1, "interval is empty");
    const uint64_t span = (uint64_t)up - (uint64_t)low + 1U;
    const uint64_t offset = span ? value % span : value;
    lua_pushinteger(state, (lua_Integer)((uint64_t)low + offset));
    return 1;
}

static int safe_randomseed(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    if (lua_isnone(state, 1)) {
        random_seed(vm);
        lua_pushinteger(state, (lua_Integer)vm->random_state);
        lua_pushinteger(state, 0);
        return 2;
    }
    const lua_Integer first = luaL_checkinteger(state, 1);
    const lua_Integer second = luaL_optinteger(state, 2, 0);
    vm->random_state = ((uint64_t)first << 32) ^ (uint64_t)second ^ UINT64_C(0x9e3779b97f4a7c15);
    if (!vm->random_state)
        vm->random_state = UINT64_C(0x9e3779b97f4a7c15);
    for (int i = 0; i < 8; ++i)
        (void)random_u64(vm);
    lua_pushinteger(state, first);
    lua_pushinteger(state, second);
    return 2;
}

static void install_random(lua_State *state)
{
    random_seed(owner(state));
    lua_getglobal(state, "math");
    if (!lua_istable(state, -1)) {
        lua_pop(state, 1);
        lua_newtable(state);
        lua_pushvalue(state, -1);
        lua_setglobal(state, "math");
    }
    lua_pushcfunction(state, safe_random);
    lua_setfield(state, -2, "random");
    lua_pushcfunction(state, safe_randomseed);
    lua_setfield(state, -2, "randomseed");
    lua_pop(state, 1);
}

static void *allocate(void *context, void *pointer, size_t old_size, size_t size)
{
    cc_lua_vm *vm = (cc_lua_vm *)context;
    allocation_header *original = pointer ? ((allocation_header *)pointer) - 1 : NULL;
    size_t previous = original ? original->bytes : 0;
    allocation_header *updated;
    (void)old_size;
    if (!size) {
        vm->config.reallocate(vm->config.context, original, 0);
        vm->bytes -= previous;
        return NULL;
    }
    // Pocket hard quota. Resource exhaustion faults the VM; pcall cannot hide it.
    if (previous > vm->bytes || size > SIZE_MAX - sizeof(allocation_header) ||
        size + sizeof(allocation_header) > SIZE_MAX - (vm->bytes - previous) ||
        vm->bytes - previous > vm->config.heap_limit_bytes ||
        size + sizeof(allocation_header) > vm->config.heap_limit_bytes - (vm->bytes - previous)) {
        vm->failure = CC_LUA_MEMORY;
        vm->faulted = 1;
        return NULL;
    }
    size += sizeof(allocation_header);
    updated = vm->config.reallocate(vm->config.context, original, size);
    if (!updated) {
        vm->failure = CC_LUA_MEMORY;
        vm->faulted = 1;
        return NULL;
    }
    updated->bytes = size;
    vm->bytes = vm->bytes - previous + size;
    if (vm->bytes > vm->peak)
        vm->peak = vm->bytes;
    return updated + 1;
}

static cc_lua_vm *owner(lua_State *state)
{
    void *context = NULL;
    lua_getallocf(state, &context);
    return context;
}

static int abort_script(lua_State *state, cc_lua_status code, const char *error)
{
    cc_lua_vm *vm = owner(state);
    vm->faulted = 1;
    if (!vm->failure)
        vm->failure = code;
    return luaL_error(state, "%s", error);
}

static int check_budget(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    if (vm->faulted)
        return luaL_error(state, "instance terminated");
    if (vm->instructions >= vm->config.instruction_budget ||
        (vm->config.monotonic_ms &&
         vm->config.monotonic_ms(vm->config.context) - vm->started >= vm->config.timeout_ms))
        return abort_script(state, CC_LUA_BUDGET, "execution budget exhausted");
    return 0;
}

static void instruction_hook(lua_State *state, lua_Debug *debug)
{
    lua_Debug frame;
    if (debug->event == LUA_HOOKCOUNT)
        owner(state)->instructions += 100;
    if (lua_getstack(state, (int)owner(state)->config.stack_depth, &frame)) {
        abort_script(state, CC_LUA_BUDGET, "call depth exhausted");
        return;
    }
    check_budget(state);
}

/* This wrapper never returns a caught resource-termination error to user Lua. */
static int safe_pcall(lua_State *state)
{
    int status;
    int arguments = lua_gettop(state) - 1;
    luaL_checktype(state, 1, LUA_TFUNCTION);
    check_budget(state);
    status = lua_pcall(state, arguments, LUA_MULTRET, 0);
    if (owner(state)->faulted)
        return lua_error(state);
    lua_pushboolean(state, status == LUA_OK);
    lua_insert(state, 1);
    return lua_gettop(state);
}

static int valid_utf8(const uint8_t *text, size_t size)
{
    size_t i = 0;
    while (i < size) {
        uint32_t value;
        uint8_t first = text[i++];
        unsigned count, n;
        if (!first)
            return 0;
        if (first < 0x80)
            continue;
        count = first >= 0xc2 && first <= 0xdf   ? 1
                : first >= 0xe0 && first <= 0xef ? 2
                : first >= 0xf0 && first <= 0xf4 ? 3
                                                 : 0;
        if (!count || count > size - i)
            return 0;
        value = first & (0x7f >> (count + 1));
        for (n = 0; n < count; ++n) {
            uint8_t next = text[i++];
            if ((next & 0xc0) != 0x80)
                return 0;
            value = (value << 6) | (next & 0x3f);
        }
        if (value < (count == 1   ? 0x80u
                     : count == 2 ? 0x800u
                                  : 0x10000u) ||
            value > 0x10ffff || (value >= 0xd800 && value <= 0xdfff))
            return 0;
    }
    return 1;
}

static int valid_path(const char *path)
{
    size_t i, segment = 0, length;
    if (!path || !(length = strlen(path)) || length > 160)
        return 0;
    for (i = 0; i <= length; ++i) {
        unsigned char c = (unsigned char)path[i];
        if (c && c != '/' && !(c >= 'a' && c <= 'z') && !(c >= 'A' && c <= 'Z') &&
            !(c >= '0' && c <= '9') && c != '_' && c != '-' && c != '.')
            return 0;
        if (!c || c == '/') {
            size_t n = i - segment;
            if (!n || (n == 1 && path[segment] == '.') ||
                (n == 2 && path[segment] == '.' && path[segment + 1] == '.'))
                return 0;
            segment = i + 1;
        }
    }
    return length >= 4 && !strcmp(path + length - 4, ".lua");
}

static int same_path(const char *a, const char *b)
{
    while (*a && *b) {
        char x = *a++, y = *b++;
        if (x >= 'A' && x <= 'Z')
            x += 'a' - 'A';
        if (y >= 'A' && y <= 'Z')
            y += 'a' - 'A';
        if (x != y)
            return 0;
    }
    return *a == *b;
}

static int host_call(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    lua_Integer operation = luaL_checkinteger(state, 1);
    size_t size = 0;
    const char *bytes = luaL_checklstring(state, 2, &size);
    int32_t result;
    check_budget(state);
    if (vm->loading || (vm->readonly && operation != 5 && operation != 6 && operation != 10) ||
        !vm->config.host)
        return luaL_error(state, "host effects unavailable in this phase");
    if (operation < 1 || operation > UINT32_MAX || size > vm->config.io_bytes)
        return abort_script(state, CC_LUA_INVALID, "host request exceeds bounds");
    if (++vm->host_calls > vm->config.host_call_budget)
        return abort_script(state, CC_LUA_BUDGET, "host call budget exhausted");
    /* Input belongs to Lua. The synchronous callback must copy queued requests. */
    result = vm->config.host(vm->config.context, (uint32_t)operation, (const uint8_t *)bytes, size,
                             vm->io, vm->config.io_bytes);
    check_budget(state);
    if (result > (int32_t)vm->config.io_bytes)
        return abort_script(state, CC_LUA_HOST, "host response exceeds bounds");
    lua_pushlstring(state, (const char *)vm->io, result < 0 ? 0 : (size_t)result);
    lua_pushinteger(state, result < 0 ? result : 0);
    return 2;
}

static int bounded_string(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    size_t size;
    int i, arguments = lua_gettop(state);
    check_budget(state);
    for (i = 1; i <= arguments; ++i)
        if (lua_type(state, i) == LUA_TSTRING) {
            lua_tolstring(state, i, &size);
            if (size > vm->config.io_bytes)
                return luaL_error(state, "string operand exceeds profile bound");
        }
    lua_pushvalue(state, lua_upvalueindex(1));
    lua_insert(state, 1);
    lua_call(state, arguments, LUA_MULTRET);
    check_budget(state);
    return lua_gettop(state);
}

static int bounded_table(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    const char *name = lua_tostring(state, lua_upvalueindex(2));
    int arguments = lua_gettop(state);
    lua_Integer first = 1, last;
    check_budget(state);
    if (!strcmp(name, "pack")) {
        if ((size_t)arguments > vm->config.io_bytes)
            return luaL_error(state, "table argument bound exceeded");
    } else {
        luaL_checktype(state, 1, LUA_TTABLE);
        if (lua_rawlen(state, 1) > vm->config.io_bytes)
            return luaL_error(state, "table bound exceeded");
        if (!strcmp(name, "move")) {
            first = luaL_checkinteger(state, 2);
            last = luaL_checkinteger(state, 3);
        } else if (!strcmp(name, "unpack")) {
            first = luaL_optinteger(state, 2, 1);
            last = luaL_optinteger(state, 3, (lua_Integer)lua_rawlen(state, 1));
        } else if (!strcmp(name, "concat")) {
            first = luaL_optinteger(state, 3, 1);
            last = luaL_optinteger(state, 4, (lua_Integer)lua_rawlen(state, 1));
        } else
            last = (lua_Integer)lua_rawlen(state, 1);
        if (first < 0 || last < 0 || first > (lua_Integer)vm->config.io_bytes ||
            last > (lua_Integer)vm->config.io_bytes)
            return luaL_error(state, "table index bound exceeded");
    }
    lua_pushvalue(state, lua_upvalueindex(1));
    lua_insert(state, 1);
    lua_call(state, arguments, LUA_MULTRET);
    check_budget(state);
    return lua_gettop(state);
}

static void restrict_functions(lua_State *state, const char *library, const char *const *allowed)
{
    int source, target;
    size_t i;
    lua_getglobal(state, library);
    source = lua_gettop(state);
    lua_newtable(state);
    target = lua_gettop(state);
    for (i = 0; allowed[i]; ++i) {
        lua_getfield(state, source, allowed[i]);
        if (!strcmp(library, "string") && lua_isfunction(state, -1))
            lua_pushcclosure(state, bounded_string, 1);
        if (!strcmp(library, "utf8") && lua_isfunction(state, -1))
            lua_pushcclosure(state, bounded_string, 1);
        if (!strcmp(library, "table") && lua_isfunction(state, -1)) {
            lua_pushstring(state, allowed[i]);
            lua_pushcclosure(state, bounded_table, 2);
        }
        lua_setfield(state, target, allowed[i]);
    }
    if (!strcmp(library, "string")) {
        /* The original string library is also reached via the string metatable. */
        lua_pushliteral(state, "");
        lua_getmetatable(state, -1);
        lua_pushvalue(state, target);
        lua_setfield(state, -2, "__index");
        lua_pop(state, 2);
    }
    lua_setglobal(state, library);
    lua_pop(state, 1);
}

static int require_module(lua_State *state);

static int readonly_phase(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    check_budget(state);
    /* Projection is latched through the outer invocation. User code cannot
   * reopen an effects window by toggling false from inside a state reader. */
    if (lua_toboolean(state, 1)) {
        const uint8_t flag = 1;
        int32_t result;
        vm->readonly = 1;
        if (vm->loading || !vm->config.host)
            return abort_script(state, CC_LUA_HOST, "projection host unavailable");
        if (++vm->host_calls > vm->config.host_call_budget)
            return abort_script(state, CC_LUA_BUDGET, "host call budget exhausted");
        result = vm->config.host(vm->config.context, 10, &flag, 1, vm->io, vm->config.io_bytes);
        if (result != 0)
            return abort_script(state, CC_LUA_HOST, "projection boundary rejected");
    }
    return 0;
}

static int weak_registry(lua_State *state)
{
    lua_newtable(state);
    lua_newtable(state);
    lua_pushliteral(state, "k");
    lua_setfield(state, -2, "__mode");
    lua_pushboolean(state, 0);
    lua_setfield(state, -2, "__metatable");
    lua_setmetatable(state, -2);
    return 1;
}

static int initialize(lua_State *state)
{
    static const char *const forbidden[] = {"load",   "loadfile", "dofile",       "collectgarbage",
                                            "print",  "warn",     "setmetatable", "getmetatable",
                                            "xpcall", NULL};
    static const char *const strings[] = {"byte",  "char",  "len",     "sub",
                                          "lower", "upper", "reverse", NULL};
    static const char *const tables[] = {"concat", "insert", "remove", "pack",
                                         "unpack", "move",   NULL};
    static const char *const utf8[] = {"char",   "codes",       "codepoint", "len",
                                       "offset", "charpattern", NULL};
    size_t i;
    luaL_requiref(state, "_G", luaopen_base, 1);
    lua_pop(state, 1);
    luaL_requiref(state, "string", luaopen_string, 1);
    lua_pop(state, 1);
    luaL_requiref(state, "table", luaopen_table, 1);
    lua_pop(state, 1);
    luaL_requiref(state, "math", luaopen_math, 1);
    lua_pop(state, 1);
    luaL_requiref(state, "utf8", luaopen_utf8, 1);
    lua_pop(state, 1);
    install_random(state);
    for (i = 0; forbidden[i]; ++i) {
        lua_pushnil(state);
        lua_setglobal(state, forbidden[i]);
    }
    /* Lua's PRNG is local to the VM and safe for games and sample selection. */
    restrict_functions(state, "string", strings);
    restrict_functions(state, "table", tables);
    restrict_functions(state, "utf8", utf8);
    lua_pushcfunction(state, safe_pcall);
    lua_setglobal(state, "pcall");
    lua_pushcfunction(state, require_module);
    lua_setglobal(state, "require");
    return 0;
}

static int require_exact(lua_State *state, const char *path)
{
    cc_lua_vm *vm = owner(state);
    size_t index;
    for (index = 0; index < vm->count; ++index) {
        module *item = &vm->modules[index];
        if (strcmp(path, item->name))
            continue;
        if (item->reference != LUA_NOREF) {
            lua_rawgeti(state, LUA_REGISTRYINDEX, item->reference);
            return 1;
        }
        if (item->loading)
            return luaL_error(state, "cyclic module dependency");
        item->loading = 1;
        check_budget(state);
        {
            /* Text compilation does not execute App code. Its finite input and heap
       * are bounded by the verified module profile; on the device it can take
       * longer than a callback's execution deadline. Exclude only its first
       * compiler interval, retaining elapsed execution and the instruction count
       * across nested require calls. Module initializers still run below under
       * the same hook and deadline as the caller. Failed-module retries count
       * their full compilation time, so pcall cannot multiply this exemption. */
            uint64_t started =
                vm->config.monotonic_ms ? vm->config.monotonic_ms(vm->config.context) : 0;
            int status =
                luaL_loadbufferx(state, (const char *)item->source, item->size, item->name, "t");
            if (vm->config.monotonic_ms && !item->compiled)
                vm->started += vm->config.monotonic_ms(vm->config.context) - started;
            item->compiled = 1;
            if (status != LUA_OK) {
                item->loading = 0;
                return lua_error(state);
            }
        }
        check_budget(state);
        {
            int previous = vm->loading;
            int status;
            vm->loading = 1;
            status = lua_pcall(state, 0, 1, 0);
            vm->loading = previous;
            item->loading = 0;
            if (status != LUA_OK || vm->faulted)
                return lua_error(state);
        }
        item->loading = 0;
        if (lua_isnil(state, -1))
            lua_pushboolean(state, 1), lua_replace(state, -2);
        lua_pushvalue(state, -1);
        item->reference = luaL_ref(state, LUA_REGISTRYINDEX);
        return 1;
    }
    return luaL_error(state, "module not present in verified executable: %s", path);
}

static int require_module(lua_State *state)
{
    size_t length, i;
    const char *name = luaL_checklstring(state, 1, &length);
    char path[161];
    check_budget(state);
    if (length != strlen(name) || !length || length > 140)
        return luaL_error(state, "invalid module name");
    if (!strcmp(name, "__cc_native")) {
        lua_Debug caller;
        if (!lua_getstack(state, 1, &caller) || !lua_getinfo(state, "S", &caller) ||
            strncmp(caller.source, "sdk/", 4))
            return luaL_error(state, "native module is reserved for verified SDK modules");
        lua_newtable(state);
        lua_pushcfunction(state, host_call);
        lua_setfield(state, -2, "call");
        lua_pushcfunction(state, readonly_phase);
        lua_setfield(state, -2, "readonly");
        lua_pushcfunction(state, weak_registry);
        lua_setfield(state, -2, "weak_registry");
        return 1;
    }
    if ((!strncmp(name, "codecraft", 9) && (name[9] == 0 || name[9] == '.')) ||
        (!strncmp(name, "pocket", 6) && (name[6] == 0 || name[6] == '.'))) {
        strcpy(path, "sdk/");
    } else
        strcpy(path, "lua/");
    {
        size_t prefix = strlen(path);
        for (i = 0; i < length; ++i) {
            char c = name[i];
            if (!(c >= 'a' && c <= 'z') && !(c >= 'A' && c <= 'Z') && !(c >= '0' && c <= '9') &&
                c != '_' && c != '.' && c != '-')
                return luaL_error(state, "invalid module name");
            if (c == '.' && (!i || i + 1 == length || name[i - 1] == '.'))
                return luaL_error(state, "invalid module name");
            path[prefix + i] = c == '.' ? '/' : c;
        }
        memcpy(path + prefix + length, ".lua", 5);
    }
    return require_exact(state, path);
}

static int load_entry(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    require_exact(state, vm->requested_entry);
    luaL_checktype(state, -1, LUA_TTABLE);
    vm->entry = luaL_ref(state, LUA_REGISTRYINDEX);
    return 0;
}

static int call_export(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    const char *result;
    size_t size;
    lua_rawgeti(state, LUA_REGISTRYINDEX, vm->entry);
    lua_pushstring(state, vm->requested_export);
    lua_rawget(state, -2);
    if (lua_isnil(state, -1)) {
        vm->failure = CC_LUA_NOT_FOUND;
        return 0;
    }
    luaL_checktype(state, -1, LUA_TFUNCTION);
    lua_pushlstring(state, (const char *)vm->request, vm->request_size);
    lua_call(state, 1, 1);
    if (lua_isnil(state, -1))
        return 0;
    if (lua_type(state, -1) != LUA_TSTRING)
        return luaL_error(state, "export must return byte string or nil");
    result = lua_tolstring(state, -1, &size);
    if (size > vm->capacity)
        return abort_script(state, CC_LUA_OUTPUT, "export response exceeds buffer");
    if (size)
        memcpy(vm->response, result, size);
    vm->response_size = size;
    return 0;
}

static cc_lua_status protected_call(cc_lua_vm *vm, lua_CFunction operation)
{
    int result;
    if (vm->faulted)
        return CC_LUA_FAULTED;
    vm->instructions = 0;
    vm->host_calls = 0;
    vm->failure = CC_LUA_OK;
    vm->started = vm->config.monotonic_ms ? vm->config.monotonic_ms(vm->config.context) : 0;
    vm->error[0] = 0;
    lua_settop(vm->state, 0);
    lua_sethook(vm->state, instruction_hook, LUA_MASKCOUNT | LUA_MASKCALL, 100);
    lua_pushcfunction(vm->state, operation);
    result = lua_pcall(vm->state, 0, 0, 0);
    lua_sethook(vm->state, NULL, 0, 0);
    if (vm->config.monotonic_ms &&
        vm->config.monotonic_ms(vm->config.context) - vm->started >= vm->config.timeout_ms) {
        vm->faulted = 1;
        vm->failure = CC_LUA_BUDGET;
    }
    if (result != LUA_OK || vm->faulted) {
        if (lua_type(vm->state, -1) == LUA_TSTRING) {
            size_t length;
            const char *error = lua_tolstring(vm->state, -1, &length);
            if (length >= sizeof(vm->error))
                length = sizeof(vm->error) - 1;
            memcpy(vm->error, error, length);
            vm->error[length] = 0;
        }
        vm->faulted = 1;
        if (!vm->failure)
            vm->failure = result == LUA_ERRMEM ? CC_LUA_MEMORY : CC_LUA_SCRIPT;
    }
    lua_settop(vm->state, 0);
    vm->readonly = 0;
    return vm->failure;
}

cc_lua_config cc_lua_default_config(void)
{
    cc_lua_config c;
    memset(&c, 0, sizeof(c));
    c.heap_limit_bytes = 2 * 1024 * 1024;
    c.module_bytes = 128 * 1024;
    c.module_count = 64;
    c.io_bytes = 4096;
    c.instruction_budget = 1000000;
    c.timeout_ms = 100;
    c.host_call_budget = 256;
    c.stack_depth = 64;
    return c;
}

cc_lua_vm *cc_lua_create(const cc_lua_config *config, const cc_lua_module *sources, size_t count,
                         cc_lua_status *status)
{
    cc_lua_vm *vm;
    cc_lua_config c;
    size_t i, j, total = 0;
    if (status)
        *status = CC_LUA_INVALID;
    if (!config || !sources || !count)
        return NULL;
    c = *config;
    if (!c.reallocate)
        c.reallocate = standard_realloc;
    if (!c.module_bytes || c.module_count > 256 || !c.io_bytes || c.io_bytes > 71680 ||
        count > c.module_count || c.instruction_budget < 100 || !c.host_call_budget ||
        !c.timeout_ms || c.stack_depth < 16 || c.stack_depth > 128)
        return NULL;
    for (i = 0; i < count; ++i) {
        if (!valid_path(sources[i].name) || !sources[i].source || !sources[i].size ||
            sources[i].size > c.module_bytes - total ||
            !valid_utf8(sources[i].source, sources[i].size) || sources[i].source[0] == 0x1b)
            return NULL;
        for (j = 0; j < i; ++j)
            if (same_path(sources[i].name, sources[j].name))
                return NULL;
        total += sources[i].size;
    }
    vm = c.reallocate(c.context, NULL, sizeof(*vm));
    if (!vm) {
        if (status)
            *status = CC_LUA_MEMORY;
        return NULL;
    }
    memset(vm, 0, sizeof(*vm));
    vm->config = c;
    vm->entry = LUA_NOREF;
    vm->bytes = sizeof(*vm);
    vm->peak = vm->bytes;
    vm->modules = allocate(vm, NULL, 0, sizeof(module) * count);
    if (vm->modules) {
        memset(vm->modules, 0, sizeof(module) * count);
        vm->count = count;
    }
    vm->io = allocate(vm, NULL, 0, c.io_bytes);
    for (i = 0; vm->modules && i < count && !vm->faulted; ++i) {
        module *item = &vm->modules[i];
        size_t name_size = strlen(sources[i].name) + 1;
        item->reference = LUA_NOREF;
        item->name = allocate(vm, NULL, 0, name_size);
        item->source = allocate(vm, NULL, 0, sources[i].size);
        item->size = sources[i].size;
        if (item->name)
            memcpy(item->name, sources[i].name, name_size);
        if (item->source)
            memcpy(item->source, sources[i].source, item->size);
    }
    if (!vm->faulted)
        vm->state = lua_newstate(allocate, vm);
    if (!vm->state || vm->faulted) {
        if (status)
            *status = CC_LUA_MEMORY;
        cc_lua_destroy(vm);
        return NULL;
    }
    if (protected_call(vm, initialize) != CC_LUA_OK) {
        if (status)
            *status = vm->failure;
        cc_lua_destroy(vm);
        return NULL;
    }
    if (status)
        *status = CC_LUA_OK;
    return vm;
}

static int check_source(lua_State *state)
{
    cc_lua_vm *vm = owner(state);
    size_t i;
    for (i = 0; i < vm->count; ++i)
        if (strcmp(vm->modules[i].name, vm->requested_entry) == 0) {
            module *item = &vm->modules[i];
            if (luaL_loadbufferx(state, (const char *)item->source, item->size, item->name, "t") !=
                LUA_OK)
                return lua_error(state);
            lua_pop(state, 1);
            return 0;
        }
    return luaL_error(state, "module not found");
}

cc_lua_status cc_lua_check(cc_lua_vm *vm, const char *name)
{
    cc_lua_status result;
    if (!vm || !valid_path(name))
        return CC_LUA_INVALID;
    vm->requested_entry = name;
    result = protected_call(vm, check_source);
    vm->requested_entry = NULL;
    return result;
}

cc_lua_status cc_lua_load(cc_lua_vm *vm, const char *entry)
{
    cc_lua_status result;
    if (!vm || !valid_path(entry) || vm->entry != LUA_NOREF)
        return CC_LUA_INVALID;
    vm->requested_entry = entry;
    vm->loading = 1;
    result = protected_call(vm, load_entry);
    vm->requested_entry = NULL;
    vm->loading = 0;
    return result;
}

cc_lua_status cc_lua_call(cc_lua_vm *vm, const char *name, const uint8_t *request, size_t size,
                          uint8_t *response, size_t capacity, size_t *response_size)
{
    cc_lua_status result;
    if (response_size)
        *response_size = 0;
    if (!vm || !name || !*name || strlen(name) > 80 || vm->entry == LUA_NOREF ||
        (size && !request) || (capacity && !response) || size > vm->config.io_bytes)
        return CC_LUA_INVALID;
    vm->requested_export = name;
    vm->request = request;
    vm->request_size = size;
    vm->response = response;
    vm->capacity = capacity;
    vm->response_size = 0;
    result = protected_call(vm, call_export);
    if (response_size && result == CC_LUA_OK)
        *response_size = vm->response_size;
    vm->request = NULL;
    vm->response = NULL;
    vm->requested_export = NULL;
    return result;
}

void cc_lua_set_readonly(cc_lua_vm *vm, int readonly)
{
    if (vm)
        vm->readonly = !!readonly;
}

void cc_lua_terminate(cc_lua_vm *vm)
{
    if (vm) {
        vm->faulted = 1;
        vm->failure = CC_LUA_BUDGET;
    }
}

cc_lua_usage cc_lua_get_usage(const cc_lua_vm *vm)
{
    cc_lua_usage usage;
    memset(&usage, 0, sizeof(usage));
    if (vm) {
        usage.heap_bytes = vm->bytes;
        usage.heap_peak_bytes = vm->peak;
        usage.instructions = vm->instructions;
        usage.host_calls = vm->host_calls;
        usage.faulted = vm->faulted;
    }
    return usage;
}

const char *cc_lua_error(const cc_lua_vm *vm)
{
    return vm ? vm->error : "missing Lua VM";
}

void cc_lua_destroy(cc_lua_vm *vm)
{
    size_t i;
    cc_lua_config config;
    if (!vm)
        return;
    config = vm->config;
    /* No user metatables/finalizers exist in this profile. Closing cannot reenter
   * business code, even after memory exhaustion or hook termination. */
    if (vm->state)
        lua_close(vm->state);
    for (i = 0; i < vm->count; ++i) {
        allocate(vm, vm->modules[i].name, 0, 0);
        allocate(vm, vm->modules[i].source, 0, 0);
    }
    allocate(vm, vm->modules, 0, 0);
    allocate(vm, vm->io, 0, 0);
    config.reallocate(config.context, vm, 0);
}
