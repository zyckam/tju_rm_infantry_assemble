@echo off
cd config
cmd /c "echo #pragma once> compile_time.h && echo const char* BUILD_TIME = "%DATE% %TIME%\nboard author: Dog2\nLog of Limit: 450*17.6kbytes";>> compile_time.h"
cd ..
cd build
cmake -G Ninja ..
ninja -j14
cd ..