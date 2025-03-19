cmake_minimum_required(VERSION 3.17)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME infantry_assemble)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

#######################################children cmake
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(app)
add_subdirectory(components/controller)

#######################################static lib
find_library(ARM_MATH_LIBRARY
             NAMES arm_cortexM4lf_math
             PATHS components/lib/
             )
if(NOT ARM_MATH_LIBRARY)
    message(FATAL_ERROR "${R}arm_cortexM4lf_math library not found!${E}")
else()
    message(STATUS "Found ${G}arm_cortexM4lf_math${E} library at ${ARM_MATH_LIBRARY}")
endif()
# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    application
    controller
    ${ARM_MATH_LIBRARY}
    # Add user defined libraries
)
