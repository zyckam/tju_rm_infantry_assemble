/*
 * mock_main.h — 为 PC 端单元测试 mock 掉 STM32 的 main.h
 * 原版 pid.c 包含了 "main.h"，这里提供一个空的桩
 */
#ifndef MOCK_MAIN_H
#define MOCK_MAIN_H

/* 提供主控板上才有的类型定义，测试时用标准替代 */
#include <stdint.h>

/* 模仿 STM32 的 NULL 指针检查，但 pid.c 只用到了 NULL */
#ifndef NULL
#define NULL ((void *)0)
#endif

#endif /* MOCK_MAIN_H */
