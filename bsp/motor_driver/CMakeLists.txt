project(motor_drv)
add_library(motor_drv INTERFACE)

enable_language(C ASM)

target_include_directories(motor_drv INTERFACE
    ./
)

target_sources(motor_drv INTERFACE
    ./dji_motor.c
    ./dm_motor.c
    ./unitree_motor.c
    ./crc_ccitt.c
    ./motor_solve.c
)