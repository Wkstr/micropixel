# Frozen Lua 5.4 from the user-provided Craft Base, symbol-isolated from Claw Lua.
file(GLOB LUA54_SOURCES "${CMAKE_CURRENT_LIST_DIR}/lua54/*.c")
idf_component_register(
  SRCS
  "src/sandbox.c"
  ${LUA54_SOURCES}
  INCLUDE_DIRS
  "include"
  "lua54"
  REQUIRES
  esp_timer)
target_compile_options(
  ${COMPONENT_LIB} PRIVATE "-include${CMAKE_CURRENT_LIST_DIR}/lua_prefix.h"
  -Wno-misleading-indentation -Wno-unused-function -Wno-implicit-fallthrough)
target_compile_definitions(${COMPONENT_LIB} PRIVATE LUAI_MAXCCALLS=80)
