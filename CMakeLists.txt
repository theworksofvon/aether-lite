cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/src/app"
    "${CMAKE_CURRENT_LIST_DIR}/src/command"
    "${CMAKE_CURRENT_LIST_DIR}/src/fc"
    "${CMAKE_CURRENT_LIST_DIR}/src/protocol"
    "${CMAKE_CURRENT_LIST_DIR}/src/radio"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(aether-lite-esp32 C)
