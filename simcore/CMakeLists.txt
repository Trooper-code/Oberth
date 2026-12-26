include(FetchContent)

# --- 1. Fetch nlohmann/json (MIT) ---
FetchContent_Declare(
    nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG        v3.12.0
    GIT_SHALLOW    TRUE
)
set(JSON_BuildTests OFF CACHE INTERNAL "")
FetchContent_MakeAvailable(nlohmann_json)

# --- 2. Fetch Catch2 (BSL-1.0) ---
FetchContent_Declare(
    Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG        v3.8.1
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(Catch2)

# --- 3. Fetch and statically build LuaJIT 2.1 (MIT) per D5 ---
FetchContent_Declare(
    luajit
    GIT_REPOSITORY https://github.com/LuaJIT/LuaJIT.git
    GIT_TAG        v2.1
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(luajit)

set(LUAJIT_BUILD_DIR "${CMAKE_CURRENT_BINARY_DIR}/luajit-build")
set(LUAJIT_LIB "${LUAJIT_BUILD_DIR}/src/libluajit.a")
set(LUAJIT_INCLUDE_DIR "${LUAJIT_BUILD_DIR}/src")

find_program(MAKE_EXE NAMES make gmake REQUIRED)

# Copy LuaJIT sources into build tree and build static PIC library so libsimcore.so can link it cleanly
add_custom_command(
    OUTPUT "${LUAJIT_LIB}"
    COMMAND "${CMAKE_COMMAND}" -E remove_directory "${LUAJIT_BUILD_DIR}"
    COMMAND "${CMAKE_COMMAND}" -E copy_directory "${luajit_SOURCE_DIR}" "${LUAJIT_BUILD_DIR}"
    COMMAND "${MAKE_EXE}" -C "${LUAJIT_BUILD_DIR}/src" -j4
            BUILDMODE=static
            "CC=${CMAKE_C_COMPILER}"
            "TARGET_CFLAGS=-O2 -fPIC -fno-fast-math"
            "XCFLAGS=-DLUAJIT_ENABLE_GC64"
            libluajit.a
    COMMENT "Building LuaJIT 2.1 static PIC library (libluajit.a)"
    VERBATIM
)
add_custom_target(luajit_static_build DEPENDS "${LUAJIT_LIB}")

add_library(luajit_static STATIC IMPORTED GLOBAL)
set_target_properties(luajit_static PROPERTIES
    IMPORTED_LOCATION "${LUAJIT_LIB}"
)
add_dependencies(luajit_static luajit_static_build)

# --- Strict IEEE-754 deterministic flags for Oberth physics core ---
set(SIMCORE_CXX_FLAGS
    -fno-fast-math
    -ffp-contract=off
    -Wall
    -Wextra
    -Werror
    -Wpedantic
)

# --- Internal static library (for white-box unit tests) and exported shared library libsimcore.so ---
set(SIMCORE_SOURCES
    src/atmosphere.cpp
    src/celestial.cpp
    src/lua_sandbox.cpp
    src/propulsion.cpp
    src/schematic.cpp
    src/serialization.cpp
    src/sim_context.cpp
    src/simcore_c_api.cpp
    src/vessel.cpp
)

add_library(simcore_obj OBJECT ${SIMCORE_SOURCES})
set_target_properties(simcore_obj PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(simcore_obj
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
    PRIVATE
        "${LUAJIT_INCLUDE_DIR}"
)
target_compile_options(simcore_obj PRIVATE ${SIMCORE_CXX_FLAGS})
target_link_libraries(simcore_obj PUBLIC nlohmann_json::nlohmann_json)
add_dependencies(simcore_obj luajit_static_build)

add_library(simcore SHARED $<TARGET_OBJECTS:simcore_obj>)
set_target_properties(simcore PROPERTIES
    OUTPUT_NAME "simcore"
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
)
target_include_directories(simcore PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(simcore PRIVATE luajit_static m dl)
# Export only SIMCORE_API symbols cleanly; keep libsimcore.so 100% free of GUI/GPU libs.

# --- Tests ---
add_executable(simcore_tests
    tests/test_smoke.cpp
    tests/test_celestial.cpp
    tests/test_propulsion.cpp
    tests/test_atmosphere.cpp
    tests/test_schematic.cpp
    tests/test_lua_sandbox.cpp
    tests/test_ascent_and_determinism.cpp
)
target_include_directories(simcore_tests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${LUAJIT_INCLUDE_DIR}"
)
target_compile_options(simcore_tests PRIVATE ${SIMCORE_CXX_FLAGS})
target_compile_definitions(simcore_tests PRIVATE
    OBERTH_ASSETS_DIR="${CMAKE_SOURCE_DIR}/assets"
)
target_link_libraries(simcore_tests PRIVATE
    $<TARGET_OBJECTS:simcore_obj>
    luajit_static
    nlohmann_json::nlohmann_json
    Catch2::Catch2WithMain
    m
    dl
)

include(CTest)
list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
include(Catch)
catch_discover_tests(simcore_tests)

# --- Single-core Release throughput benchmark ---
add_executable(bench_ascent
    bench/bench_ascent.cpp
)
target_include_directories(bench_ascent PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_compile_options(bench_ascent PRIVATE ${SIMCORE_CXX_FLAGS})
target_compile_definitions(bench_ascent PRIVATE
    OBERTH_ASSETS_DIR="${CMAKE_SOURCE_DIR}/assets"
)
target_link_libraries(bench_ascent PRIVATE simcore)

add_test(
    NAME "Throughput gate: 600 s ascent at 50 Hz < 60 ms (>= 10,000x RT)"
    COMMAND bench_ascent
)
