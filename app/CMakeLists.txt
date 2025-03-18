project(application)
add_library(application INTERFACE)

enable_language(C ASM)

target_include_directories(application INTERFACE
    ./
)

target_sources(application INTERFACE
    ./calculate_task.c
    ./state_update_task.c
)
