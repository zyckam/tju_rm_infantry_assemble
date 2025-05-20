project(referee)
add_library(referee INTERFACE)

enable_language(C ASM)

target_include_directories(referee INTERFACE
    ./
)

target_sources(referee INTERFACE
    ./CRC8_CRC16.c
    ./fifo.c
    ./referee.c
)