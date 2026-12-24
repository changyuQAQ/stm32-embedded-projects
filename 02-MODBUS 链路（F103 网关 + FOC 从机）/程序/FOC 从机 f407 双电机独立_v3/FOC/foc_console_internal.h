/**
 * @file    foc_console_internal.h
 * @brief   串口命令层内部共享接口 (仅 foc_console.c <-> foc_console_tune.c 使用)
 */
#ifndef FOC_CONSOLE_INTERNAL_H
#define FOC_CONSOLE_INTERNAL_H

#include "stm32f4xx.h"

/* ---- 共用解析工具 (定义在 foc_console.c) -------------------------------- */
uint8_t     con_is_sep(char c);
const char *con_skip_sep(const char *p);
const char *con_parse_float(const char *p, float *out);
uint8_t     con_parse_floats(const char *p, float *v, uint8_t count);
uint8_t     con_parse_axis(const char **pp);

/* ---- 共用回显工具 (定义在 foc_console.c) -------------------------------- */
void        con_ok(const char *what);
void        con_reject(const char *why);

/* ---- 在线调参子模块 (定义在 foc_console_tune.c) ------------------------- */
void        con_tune_apply(void);
void        con_cmd_tune(const char *arg);

#endif /* FOC_CONSOLE_INTERNAL_H */
