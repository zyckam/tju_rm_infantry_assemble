#######################################cmake init config
cmake_minimum_required(VERSION 3.17)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
string(ASCII 27 Esc)  # 定义�?义字�?
set(R "${Esc}[0;31m")   # 红色
set(G "${Esc}[0;32m")   # 绿色
set(B "${Esc}[0;34m")   # 蓝色
set(E "${Esc}[0m")      # 重置颜色
set(CMAKE_PROJECT_NAME tju_rm_universe)
#######################################cmake include kconfig and gcc config

include("cmake/gcc-arm-none-eabi.cmake")
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
project(${CMAKE_PROJECT_NAME})
enable_language(C ASM)
add_executable(${CMAKE_PROJECT_NAME})

#######################################cmake show output
set(ROBOT_TYPE "acv_infantry")
set(MCU_TYPE "dm-stm32h723")
message("${G}+++++++++++++++++++Start Build++++++++++++++++++++++${E}")
message(STATUS "Build add: " ${B}${USER_CMAKE_FLAGS}${E})
message(STATUS "Build project: " ${B}${CMAKE_PROJECT_NAME}${E})
message(STATUS "Build mcu: " ${B}${MCU_TYPE}${E})
message(STATUS "Build robot: " ${B}${ROBOT_TYPE}${E})
#######################################children cmake
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(app)
add_subdirectory(bsp)
add_subdirectory(bsp/log)
add_subdirectory(bsp/motor_driver)
add_subdirectory(bsp/referee)
add_subdirectory(bsp/data_communicate)
add_subdirectory(bsp/buzzer_detect)
add_subdirectory(components/controller)
add_subdirectory(components/devices)
add_subdirectory(components/lib)
add_subdirectory(components/algorithm)
#######################################static lib
find_library(ARM_M7_MATH_LIBRARY
             NAMES arm_cortexM7lfsp_math
             PATHS components/lib/
             )
if(NOT ARM_M7_MATH_LIBRARY)
    message(FATAL_ERROR "${R}arm_cortexM7lfsp_math library not found!${E}")
else()
    message(STATUS "Found ${G}arm_cortexM7lfsp_math${E} library at ${ARM_M7_MATH_LIBRARY}")
endif()
#######################################other add
target_sources(${CMAKE_PROJECT_NAME} PRIVATE)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    __FPU_PRESENT 
    __FPU_USED
    DEBUG_MODE
)
#######################################link lib
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    application
    controller
    bsp
    ospi_log
    device
    data_communicate
    user_lib
    algorithm
    motor_drv
    referee
    buzzer_detect
    ${ARM_M7_MATH_LIBRARY}
)

#######################################make hex and bin
add_custom_command(
    TARGET  ${CMAKE_PROJECT_NAME}
    POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
)

add_custom_command(
    TARGET  ${CMAKE_PROJECT_NAME}
    POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
)
#######################################add other files
target_include_directories(controller INTERFACE
    ./config
)

