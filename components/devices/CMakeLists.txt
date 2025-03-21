project(device)
add_library(device INTERFACE)

enable_language(C ASM)

target_include_directories(device INTERFACE
    ./
)

target_sources(device INTERFACE
    ./BMI088driver.c
    ./BMI088Middleware.c
    ./tof_sense.c
)
