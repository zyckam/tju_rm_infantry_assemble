project(ospi_log)
add_library(ospi_log INTERFACE)

enable_language(C ASM)

target_include_directories(ospi_log INTERFACE
    ./
)


target_sources(ospi_log INTERFACE
    ./bsp_ospi_log.c
)