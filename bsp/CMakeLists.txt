project(bsp)
add_library(bsp INTERFACE)

enable_language(C ASM)

target_include_directories(bsp INTERFACE
    ./
)

target_sources(bsp INTERFACE
    ./bsp_dwt.c
    ./bsp_fdcan.c
    ./bsp_PWM.c
    ./bsp_rc.c
)
