cmake_minimum_required(VERSION 3.16)
project(cfxf_collision_reader VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(cfxf_collision_reader STATIC src/collision_reader.cpp src/offsets.cpp)
add_library(cfxf::collision_reader ALIAS cfxf_collision_reader)
target_include_directories(cfxf_collision_reader PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(cfxf_collision_reader PUBLIC cxx_std_17)

include(CTest)
if(BUILD_TESTING)
    add_executable(cfxf_collision_reader_tests tests/reader_tests.cpp)
    target_link_libraries(cfxf_collision_reader_tests PRIVATE cfxf::collision_reader)
    add_test(NAME cfxf_collision_reader COMMAND cfxf_collision_reader_tests)
endif()
