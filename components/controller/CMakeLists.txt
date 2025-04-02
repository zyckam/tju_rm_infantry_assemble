project(controller)
add_library(controller INTERFACE)

enable_language(C ASM)

target_include_directories(controller INTERFACE
    ./
)

target_sources(controller INTERFACE
    ./pid.c
    ./controller.c
    ./TD.c
    ./Average_Filter.c
)
