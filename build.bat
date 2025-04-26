@echo off
cd config
cmd /c "echo #pragma once> compile_time.h && echo const char* BUILD_TIME = "%DATE% %TIME%";>> compile_time.h"
cd ..
cd build
cmake -G Ninja ..
ninja -j12
cd ..