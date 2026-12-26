#include <catch2/catch_test_macros.hpp>
#include "simcore_c_api.h"

extern "C" {
#include <lua.h>
#include <lauxlib.h>
#include <luajit.h>
}

TEST_CASE("Toolchain smoke test: C11 ABI lifecycle and LuaJIT 2.1 linkage", "[smoke]") {
    sim_ctx_t* ctx = sim_create(nullptr, 42);
    REQUIRE(ctx != nullptr);
    sim_destroy(ctx);

    lua_State* L = luaL_newstate();
    REQUIRE(L != nullptr);
    REQUIRE(luaL_dostring(L, "return 21 + 21") == 0);
    REQUIRE(lua_tonumber(L, -1) == 42.0);
    lua_close(L);
}
