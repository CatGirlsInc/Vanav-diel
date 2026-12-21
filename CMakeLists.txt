cmake_minimum_required(VERSION 3.20)
project(VanavDiel LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_BIN_CONVERT "Build binary: OBJ to navmesh converter" ON)
option(BUILD_BIN_ROUTING_CLI "Build binary: routing CLI" ON)
option(BUILD_BIN_ROUTING_SERVER "Build binary: HTTP routing server" ON)
option(BUILD_BIN_DEBUG_TOOL "Build binary: debug connectivity tool" ON)
option(BUILD_BIN_VISUALIZER "Build binary: navmesh visualizer" ON)
option(BUILD_UNIT_TESTS "Build unit tests" ON)

set(VANAV_MSET_DIR "${CMAKE_SOURCE_DIR}/MSETs" CACHE PATH "Directory containing generated .bin navmeshes")
set(VANAV_SQLITE_LIB "" CACHE FILEPATH "Optional explicit path to sqlite3 library")

if (VANAV_SQLITE_LIB)
  if (EXISTS "${VANAV_SQLITE_LIB}")
    set(SQLite3_FOUND TRUE)
  else()
    message(FATAL_ERROR "VANAV_SQLITE_LIB was provided but does not exist: ${VANAV_SQLITE_LIB}")
  endif()
else()
  find_package(SQLite3 QUIET)
  if (SQLite3_FOUND)
    set(VANAV_SQLITE_LIB SQLite::SQLite3)
  else()
    find_library(VANAV_SQLITE3_FALLBACK NAMES sqlite3 libsqlite3.so.0)
    if (VANAV_SQLITE3_FALLBACK)
      set(VANAV_SQLITE_LIB ${VANAV_SQLITE3_FALLBACK})
      set(SQLite3_FOUND TRUE)
    endif()
  endif()
endif()

set(WARN_FLAGS
  $<$<CXX_COMPILER_ID:MSVC>:/W4>
  $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>
)

include(FetchContent)
include(CTest)
enable_testing()

if (NOT TARGET Detour)
  set(RECASTNAVIGATION_DEMO OFF CACHE BOOL "" FORCE)
  set(RECASTNAVIGATION_TESTS OFF CACHE BOOL "" FORCE)
  set(RECASTNAVIGATION_EXAMPLES OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(
    recastnavigation
    GIT_REPOSITORY https://github.com/recastnavigation/recastnavigation.git
    GIT_TAG 9f4ce64458dfae86e1239c525ddc219c4e9e06f1
    GIT_PROGRESS TRUE
  )
  # Use a persistent base directory for dependencies to avoid re-downloading
  set(FETCHCONTENT_BASE_DIR "${CMAKE_SOURCE_DIR}/.deps" CACHE PATH "Base directory for FetchContent dependencies")
  set(FETCHCONTENT_QUIET OFF)
  FetchContent_MakeAvailable(recastnavigation)
endif()

FetchContent_Declare(
  jsoncpp
  GIT_REPOSITORY https://github.com/open-source-parsers/jsoncpp.git
  GIT_TAG 1.9.8
  GIT_SHALLOW TRUE
  GIT_PROGRESS TRUE
)
set(JSONCPP_WITH_TESTS OFF CACHE BOOL "" FORCE)
set(JSONCPP_WITH_POST_BUILD_UNITTEST OFF CACHE BOOL "" FORCE)
set(JSONCPP_WITH_EXAMPLE OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(jsoncpp)

add_library(vanav_json STATIC
  src/json/connection_metadata.cpp
)
target_include_directories(vanav_json PUBLIC
  ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(vanav_json PRIVATE
  ${jsoncpp_SOURCE_DIR}/include
)
target_link_libraries(vanav_json PUBLIC jsoncpp_static)
target_compile_options(vanav_json PRIVATE ${WARN_FLAGS})

if (BUILD_BIN_VISUALIZER)
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
  set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 6.2
    GIT_SHALLOW TRUE
    GIT_PROGRESS TRUE
  )
  FetchContent_MakeAvailable(raylib)
endif()

if (BUILD_UNIT_TESTS)
  FetchContent_Declare(
    Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.16.1
    GIT_SHALLOW TRUE
    GIT_PROGRESS TRUE
  )
  FetchContent_MakeAvailable(Catch2)
endif()

if (BUILD_BIN_ROUTING_CLI AND NOT SQLite3_FOUND)
  message(FATAL_ERROR "BUILD_BIN_ROUTING_CLI requires SQLite3, but it was not found")
endif()

add_library(vanav_navmesh_core STATIC
  src/conversion/mesh_io.cpp
)
target_include_directories(vanav_navmesh_core PUBLIC
  ${CMAKE_SOURCE_DIR}/src
  ${CMAKE_SOURCE_DIR}/src/conversion
)
target_link_libraries(vanav_navmesh_core PUBLIC Detour)

add_library(vanav_navmesh_debug STATIC
  src/debugging/navmesh_debug_common.cpp
)
target_include_directories(vanav_navmesh_debug PUBLIC
  ${CMAKE_SOURCE_DIR}/src
  ${CMAKE_SOURCE_DIR}/src/debugging
)
target_link_libraries(vanav_navmesh_debug PUBLIC Detour)

add_library(vanav_navmesh_debug_tool STATIC
  src/debugging/navmesh_debug_tool.cpp
)
target_include_directories(vanav_navmesh_debug_tool PUBLIC
  ${CMAKE_SOURCE_DIR}/src
  ${CMAKE_SOURCE_DIR}/src/debugging
)
target_link_libraries(vanav_navmesh_debug_tool PUBLIC
  Detour
  vanav_navmesh_debug
  vanav_json
)

add_library(vanav_zone_router STATIC
  src/pathfinding/routing/zone_route.cpp
)
target_include_directories(vanav_zone_router PUBLIC
  ${CMAKE_SOURCE_DIR}/src
  ${CMAKE_SOURCE_DIR}/src/pathfinding
  ${CMAKE_SOURCE_DIR}/src/pathfinding/routing
  ${CMAKE_SOURCE_DIR}/src/conversion
)
target_link_libraries(vanav_zone_router PUBLIC
  Detour
  vanav_navmesh_core
)

if (BUILD_BIN_CONVERT)
  add_executable(vanav_convert
    src/conversion/obj_to_mset.cpp
    src/conversion/obj_to_mset_cli.cpp
    src/conversion/generation/navmesh_generation_common.cpp
    src/conversion/generation/navmesh_generation_monolithic.cpp
    src/conversion/generation/navmesh_generation_tiled.cpp
    src/conversion/preprocessing/obj_preprocessing.cpp
    src/conversion/postprocessing/navmesh_postprocessing.cpp
  )
  target_include_directories(vanav_convert PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/conversion
    ${CMAKE_SOURCE_DIR}/src/debugging
  )
  target_link_libraries(vanav_convert PRIVATE Recast Detour vanav_navmesh_core vanav_navmesh_debug vanav_json)
  if (SQLite3_FOUND)
    target_link_libraries(vanav_convert PRIVATE ${VANAV_SQLITE_LIB})
    target_compile_definitions(vanav_convert PRIVATE VANAV_CONVERT_HAS_SQLITE=1)
  endif()
  target_compile_options(vanav_convert PRIVATE ${WARN_FLAGS})
endif()

if (BUILD_BIN_ROUTING_CLI)
  add_executable(vanav_query
    src/pathfinding/query_cli.cpp
    src/pathfinding/route_request_utils.cpp
    src/pathfinding/routing/world_route.cpp
  )
  target_include_directories(vanav_query PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/pathfinding
    ${CMAKE_SOURCE_DIR}/src/pathfinding/routing
    ${CMAKE_SOURCE_DIR}/src/conversion
  )
  target_link_libraries(vanav_query PRIVATE Detour ${VANAV_SQLITE_LIB} vanav_zone_router)
  target_compile_options(vanav_query PRIVATE ${WARN_FLAGS})
endif()

if (BUILD_BIN_ROUTING_SERVER)
  add_executable(vanav_server
    src/pathfinding/vanav_server.cpp
    src/pathfinding/route_request_utils.cpp
    src/pathfinding/routing/world_route.cpp
  )
  target_include_directories(vanav_server PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/pathfinding
    ${CMAKE_SOURCE_DIR}/src/pathfinding/routing
    ${CMAKE_SOURCE_DIR}/src/conversion
  )
  target_link_libraries(vanav_server PRIVATE Detour ${VANAV_SQLITE_LIB} vanav_zone_router vanav_json)
  target_compile_options(vanav_server PRIVATE ${WARN_FLAGS})
endif()

if (BUILD_BIN_DEBUG_TOOL)
  add_executable(vanav_debug
    src/debugging/navmesh_debug_cli.cpp
  )
  target_include_directories(vanav_debug PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/debugging
    ${CMAKE_SOURCE_DIR}/src/pathfinding
    ${CMAKE_SOURCE_DIR}/src/pathfinding/routing
  )
  target_link_libraries(vanav_debug PRIVATE vanav_zone_router vanav_navmesh_debug_tool vanav_json)
  target_compile_options(vanav_debug PRIVATE ${WARN_FLAGS})
endif()

if (BUILD_BIN_VISUALIZER)
  add_executable(vanav_viewer
    src/visualization/main.cpp
    src/visualization/viz.cpp
  )
  target_include_directories(vanav_viewer PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/visualization
    ${CMAKE_SOURCE_DIR}/src/pathfinding
    ${CMAKE_SOURCE_DIR}/src/pathfinding/routing
    ${CMAKE_SOURCE_DIR}/src/debugging
    ${CMAKE_SOURCE_DIR}/src/conversion
  )
  target_link_libraries(vanav_viewer PRIVATE Detour raylib vanav_zone_router vanav_navmesh_debug vanav_json)
  if (SQLite3_FOUND)
    target_link_libraries(vanav_viewer PRIVATE ${VANAV_SQLITE_LIB})
    target_compile_definitions(vanav_viewer PRIVATE VANAV_VIEWER_HAS_SQLITE=1)
  endif()
  target_compile_options(vanav_viewer PRIVATE ${WARN_FLAGS})

  add_executable(vanav_extract_verts
    src/utilities/extract_verts_from_navmesh.cpp
  )
  target_include_directories(vanav_extract_verts PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/pathfinding
    ${CMAKE_SOURCE_DIR}/src/pathfinding/routing
    ${CMAKE_SOURCE_DIR}/src/conversion
  )
  target_link_libraries(vanav_extract_verts PRIVATE Detour vanav_zone_router)
  target_compile_options(vanav_extract_verts PRIVATE ${WARN_FLAGS})
endif()

if (BUILD_UNIT_TESTS)
  file(GLOB_RECURSE VANAV_TEST_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/test/*.cpp"
  )

  add_executable(vanav_tests
    ${VANAV_TEST_SOURCES}
    src/pathfinding/route_request_utils.cpp
    src/pathfinding/routing/world_route.cpp
    src/conversion/obj_to_mset_cli.cpp
    src/conversion/generation/navmesh_generation_common.cpp
    src/conversion/generation/navmesh_generation_monolithic.cpp
    src/conversion/generation/navmesh_generation_tiled.cpp
    src/conversion/preprocessing/obj_preprocessing.cpp
    src/conversion/postprocessing/navmesh_postprocessing.cpp
  )
  target_include_directories(vanav_tests PRIVATE
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/test/pathfinding
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/conversion
    ${CMAKE_SOURCE_DIR}/src/pathfinding
    ${CMAKE_SOURCE_DIR}/src/pathfinding/routing
  )
  target_link_libraries(vanav_tests PRIVATE Recast 
    Detour
    Catch2::Catch2WithMain
    vanav_navmesh_core
    vanav_zone_router
    vanav_json
  )
  if (SQLite3_FOUND)
    target_link_libraries(vanav_tests PRIVATE ${VANAV_SQLITE_LIB})
    target_compile_definitions(vanav_tests PRIVATE VANAV_TESTS_HAS_SQLITE=1)
  endif()
  target_compile_definitions(vanav_tests PRIVATE
    NAVMESH_DIR="${VANAV_MSET_DIR}"
    CONNECTIONS_DIR="${CMAKE_SOURCE_DIR}/OBJs"
  )
  target_compile_options(vanav_tests PRIVATE ${WARN_FLAGS})

  include(Catch)
  catch_discover_tests(vanav_tests)
endif()
