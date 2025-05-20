project(buzzer_detect)
add_library(buzzer_detect INTERFACE)

enable_language(C ASM)

target_include_directories(buzzer_detect INTERFACE
    ./
)

target_sources(buzzer_detect INTERFACE
    ./buzzer_detect.c
)