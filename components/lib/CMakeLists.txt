set(USER_LIB_SOURCES "")
list(APPEND USER_LIB_SOURCES 

)


project(user_lib)
add_library(user_lib INTERFACE)


target_sources(user_lib INTERFACE ${USER_LIB_SOURCES}
    ./user_lib.c
)
target_include_directories(user_lib INTERFACE
    ./
)