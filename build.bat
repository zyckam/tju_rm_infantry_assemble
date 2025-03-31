@echo off
cd build
cmake -G Ninja ..
ninja -j12
cd ..