project(algorithm)
add_library(algorithm INTERFACE)

enable_language(C ASM)

target_include_directories(algorithm INTERFACE
    ./
)

target_sources(algorithm INTERFACE
    ./QuaternionEKF.c
    ./kalman_filter.c
    ./Butterworth_Filter.c
)
