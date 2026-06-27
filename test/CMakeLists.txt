# test/CMakeLists.txt — PID 单元测试构建配置
#
# 用法：
#   本地 PC (需要 gcc/clang):
#     cd test && mkdir build && cd build
#     cmake .. && cmake --build .
#     ./test_pid.exe
#
#   GitHub Actions (自动):
#     push 到 GitHub 后 Actions 自动拉取并运行

cmake_minimum_required(VERSION 3.10)
project(tju_rm_pid_test C)

# 只需要标准 C 库，不需要任何 ARM 或 HAL 依赖
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# 模拟头文件路径 (覆盖掉 STM32 的头文件)
include_directories(BEFORE "${CMAKE_CURRENT_SOURCE_DIR}/mock")

# 需要原项目的 pid.h 来编译
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/../components/controller")
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/../components/lib")

# 构建测试可执行文件
add_executable(test_pid
    test_pid.c
)

# 数学库
if(WIN32)
    # Windows 下 Visual Studio 不需要显式链接 m
    target_link_libraries(test_pid PRIVATE)
else()
    target_link_libraries(test_pid PRIVATE m)
endif()

# 方便测试运行
add_custom_target(run_test
    COMMAND test_pid
    DEPENDS test_pid
    COMMENT "Running PID unit tests..."
)
