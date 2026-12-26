# ============================================================
# memory_host/CMakeLists.txt - Agent-Kernel Memory integration host
# ============================================================
# Builds a small command process that opens the real Agent-Kernel
# Memory with the SQLite provider, performs exactly one operation
# per invocation, and exits. It owns no task lifecycle and no
# second Memory runtime: each invocation constructs and destroys
# one Memory instance, so separate invocations prove real
# cross-process persistence.
#
# Required caller inputs (no machine path is hardcoded):
#   AGENT_KERNEL_SOURCE_DIR    Agent-Kernel source tree
#   NLOHMANN_JSON_INCLUDE_DIR  directory containing <nlohmann/json.hpp>
#   SQLite3                    found via CMAKE_PREFIX_PATH
# ============================================================
cmake_minimum_required(VERSION 3.22)
project(vln_avp_memory_host LANGUAGES CXX)

if(NOT DEFINED AGENT_KERNEL_SOURCE_DIR OR AGENT_KERNEL_SOURCE_DIR STREQUAL "")
    message(FATAL_ERROR
        "AGENT_KERNEL_SOURCE_DIR must point to an Agent-Kernel source tree")
endif()
if(NOT DEFINED NLOHMANN_JSON_INCLUDE_DIR OR NLOHMANN_JSON_INCLUDE_DIR STREQUAL "")
    message(FATAL_ERROR
        "NLOHMANN_JSON_INCLUDE_DIR must contain <nlohmann/json.hpp>")
endif()

get_filename_component(AGENT_KERNEL_SOURCE_DIR
    "${AGENT_KERNEL_SOURCE_DIR}" ABSOLUTE)
get_filename_component(NLOHMANN_JSON_INCLUDE_DIR
    "${NLOHMANN_JSON_INCLUDE_DIR}" ABSOLUTE)

if(NOT EXISTS "${AGENT_KERNEL_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR
        "not an Agent-Kernel source tree: ${AGENT_KERNEL_SOURCE_DIR}")
endif()
if(NOT EXISTS "${NLOHMANN_JSON_INCLUDE_DIR}/nlohmann/json.hpp")
    message(FATAL_ERROR
        "nlohmann/json.hpp not found under ${NLOHMANN_JSON_INCLUDE_DIR}")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Imported targets are directory-scoped; finding SQLite3 here makes
# SQLite::SQLite3 visible to the Kernel subdirectory and this target.
find_package(SQLite3 REQUIRED)

set(AK_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(AK_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(AK_BUILD_PROTOTYPE OFF CACHE BOOL "" FORCE)
set(AK_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
set(AK_BUILD_SQLITE_MEMORY_PROVIDER ON CACHE BOOL "" FORCE)
add_subdirectory("${AGENT_KERNEL_SOURCE_DIR}"
                 "${CMAKE_CURRENT_BINARY_DIR}/_agent_kernel"
                 EXCLUDE_FROM_ALL)

add_executable(memory_host memory_host.cpp)
target_include_directories(memory_host PRIVATE "${NLOHMANN_JSON_INCLUDE_DIR}")
target_link_libraries(memory_host PRIVATE
    agent_kernel_memory_sqlite
    agent_kernel_memory
    agent_kernel_foundation
    SQLite::SQLite3
)
target_compile_features(memory_host PRIVATE cxx_std_20)

if(MSVC)
    target_compile_options(memory_host PRIVATE /W4 /WX /utf-8 /MP)
else()
    target_compile_options(memory_host PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
