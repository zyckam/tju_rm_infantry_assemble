#ifndef STRUCT_TYPEDEF_H
#define STRUCT_TYPEDEF_H
#include "stdint.h"
typedef unsigned long long uint64_t;
typedef unsigned char bool_t;
typedef float fp32;
typedef double fp64;

#define ITCM __attribute__((section(".ITCM")))

#endif
