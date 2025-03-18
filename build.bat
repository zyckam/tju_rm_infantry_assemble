@echo off
cd build
cmake -G Ninja ..
ninja -j6
cd ..