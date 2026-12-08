#ifndef CC_LUA_SANDBOX_H
#define CC_LUA_SANDBOX_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct cc_lua_vm cc_lua_vm;

typedef enum {
    CC_LUA_OK = 0,
    CC_LUA_INVALID = -1,
    CC_LUA_MEMORY = -2,
    CC_LUA_BUDGET = -3,
    CC_LUA_SCRIPT = -4,
    CC_LUA_FAULTED = -5,
    CC_LUA_OUTPUT = -6,
    CC_LUA_NOT_FOUND = -7,
    CC_LUA_HOST = -8
} cc_lua_status;

/* Reallocation has the C realloc contract. size=0 frees. It never calls Lua.
 * Firmware supplies a PSRAM-capable allocator; Host uses realloc by default. */
typedef void *(*cc_lua_realloc_fn)(void *context, void *pointer, size_t size);
typedef uint64_t (*cc_lua_clock_fn)(void *context);
/* Borrowed spans are valid only for this synchronous call. Copy before queueing.
 * Return response bytes, or a negative error. Native calls must themselves be
 * bounded: Lua hooks cannot interrupt a blocking C callback. */
typedef int32_t (*cc_lua_host_fn)(void *context, uint32_t operation, const uint8_t *request,
                                  size_t request_size, uint8_t *response, size_t capacity);

typedef struct {
    size_t heap_limit_bytes; // Pocket hard quota, including copied source and VM allocations.
    size_t module_bytes;
    size_t module_count;
    size_t io_bytes;
    uint32_t instruction_budget;
    uint32_t timeout_ms;
    uint32_t host_call_budget;
    uint32_t stack_depth;
    cc_lua_realloc_fn reallocate;
    cc_lua_clock_fn monotonic_ms;
    cc_lua_host_fn host;
    void *context;
} cc_lua_config;

typedef struct {
    const char *name;
    const uint8_t *source;
    size_t size;
} cc_lua_module;

typedef struct {
    size_t heap_bytes, heap_peak_bytes;
    uint64_t instructions;
    uint32_t host_calls;
    int faulted;
} cc_lua_usage;

cc_lua_config cc_lua_default_config(void);
/* Modules must already belong to a completely verified executable. This layer
 * validates names, UTF-8 and text-only content again and owns copies of them.
 * It performs no signature, artifact ownership or package-digest validation. */
cc_lua_vm *cc_lua_create(const cc_lua_config *config, const cc_lua_module *modules, size_t count,
                         cc_lua_status *status);
cc_lua_status cc_lua_load(cc_lua_vm *vm, const char *entry);
/* Syntax-only compilation of a copied module. Does not execute it or require
 * imports, call a host function, start timers, or touch any peripheral. */
cc_lua_status cc_lua_check(cc_lua_vm *vm, const char *module_name);
/* Entry module returns a table of exported functions. Exports receive one byte
 * string and return a byte string or nil. All allocation/execution is protected.
 * Missing exports return NOT_FOUND; callers explicitly decide optionality. */
cc_lua_status cc_lua_call(cc_lua_vm *vm, const char *export_name, const uint8_t *request,
                          size_t request_size, uint8_t *response, size_t capacity,
                          size_t *response_size);
void cc_lua_set_readonly(cc_lua_vm *vm, int readonly);
void cc_lua_terminate(cc_lua_vm *vm);
cc_lua_usage cc_lua_get_usage(const cc_lua_vm *vm);
const char *cc_lua_error(const cc_lua_vm *vm);
void cc_lua_destroy(cc_lua_vm *vm);
#ifdef __cplusplus
}
#endif
#endif
