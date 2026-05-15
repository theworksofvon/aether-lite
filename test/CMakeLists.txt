cmake_minimum_required(VERSION 3.16)

project(aether-lite-protocol-tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

add_executable(protocol_serializer_test
    protocol_serializer_test.cpp
    ../src/protocol/serializer.cpp
)

target_include_directories(protocol_serializer_test PRIVATE
    ../src/protocol/include
)
