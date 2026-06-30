cmake_minimum_required(VERSION 3.16)
project(pathfinder_fc C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Werror -Wshadow -Wpointer-arith -Wstrict-prototypes)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

file(GLOB_RECURSE FSW_SRC CONFIGURE_DEPENDS fsw/*.c)

add_executable(fsw_host ${FSW_SRC})
target_include_directories(fsw_host PRIVATE fsw)
