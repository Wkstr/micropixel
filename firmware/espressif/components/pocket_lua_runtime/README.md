# Isolated CodeCraft Lua ABI

Imported from the user-provided mosaico-craft-base/components/craft_lua.
Lua 5.4.9 C sources retain their upstream notices/license in lua.h.
src/sandbox.c and include/cc_lua/sandbox.h are the reference's constrained CodeCraft ABI layer.
lua_prefix.h keeps the pcc_ symbol prefix so Lua symbols cannot collide with any other Lua runtime in the tree.
No existing third_party or managed_components sources are modified.

Native host regression: cmake -S tests/codecraft -B .cache/codecraft-host -G Ninja, build, then ctest.
