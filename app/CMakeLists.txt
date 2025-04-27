project(application)
add_library(application INTERFACE)

enable_language(C ASM)

target_include_directories(application INTERFACE
    ./
)

target_sources(application INTERFACE
    ./calculate_task.c
    ./main_task.c
    ./ins_task.c
    ./remote_control.c
    ./fdcan_task.c
    ./referee_task.c
    ./power_control.c
    ./cap_msg.c
    ./observe_task.c
    ./tjc_hmi_task.c
    ./ospi_log_task.c
)
