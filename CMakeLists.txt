cmake_minimum_required(VERSION 3.14)
project(astrosync_kop_flight C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra -Werror -O2)
endif()

add_library(astrosync_kop STATIC
    flight_codec/astrosync_kop.c
)
target_include_directories(astrosync_kop PUBLIC flight_codec)

add_executable(astrosync_kop_test
    tests/test_kop.c
)
target_link_libraries(astrosync_kop_test PRIVATE astrosync_kop)