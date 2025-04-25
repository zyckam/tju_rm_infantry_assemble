project(data_communicate)
add_library(data_communicate INTERFACE)

enable_language(C ASM)

target_include_directories(data_communicate INTERFACE
    ./
)

target_sources(data_communicate INTERFACE
    ./fdcan_transfer.c
    ./bsp_tjc_hmi.c
)