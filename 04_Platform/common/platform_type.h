/**
 * @file    platform_type.h
 * @brief   平台基础类型出口
 * @note    直接使用 C99 标准整数类型，避免额外 board_types.h 依赖。
 */
#ifndef PLATFORM_TYPE_H
#define PLATFORM_TYPE_H

#include <stddef.h>
#include <stdint.h>

/* 少量旧接口仍可能使用的兼容别名。 */
typedef char    char_t;
typedef uint8_t uchar_t;
typedef uint8_t bool_t;

#endif /* PLATFORM_TYPE_H */
