cmake_minimum_required(VERSION 3.16)
project(diff_geo)

set(CMAKE_CXX_STANDARD 20)

# shared libraries here

# find_package(X REQUIRED)
# include_directories(${X_INCLUDE_DIR})

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
file(GLOB CPP_FILES CONFIGURE_DEPENDS "practice/*.cpp")

foreach(FILE ${CPP_FILES})
    get_filename_component(NAME ${FILE} NAME_WE)
    add_executable(${NAME} ${FILE})
endforeach()