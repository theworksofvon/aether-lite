cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/src/app"
    "${CMAKE_CURRENT_LIST_DIR}/src/command"
    "${CMAKE_CURRENT_LIST_DIR}/src/config"
    "${CMAKE_CURRENT_LIST_DIR}/src/events"
    "${CMAKE_CURRENT_LIST_DIR}/src/fc"
    "${CMAKE_CURRENT_LIST_DIR}/src/protocol"
    "${CMAKE_CURRENT_LIST_DIR}/src/radio"
    "${CMAKE_CURRENT_LIST_DIR}/src/state"
    "${CMAKE_CURRENT_LIST_DIR}/src/telemetry"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(aether-lite-esp32 CXX C)

idf_build_set_property(CXX_COMPILE_OPTIONS "-std=gnu++20" APPEND)
