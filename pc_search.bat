@echo off
cd build
arm-none-eabi-addr2line -e tju_rm_universe.elf %1
cd ..