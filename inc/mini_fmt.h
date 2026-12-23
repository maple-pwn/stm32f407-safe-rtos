/**
 * @file    mini_fmt.h
 * @brief   零堆分配轻量级字符串格式化接口（替代 newlib snprintf，消除 malloc/dtoa 开销）
 */
#ifndef MINI_FMT_H
#define MINI_FMT_H

#include <stddef.h>

/**
 * @brief  轻量级格式化输出（支持 -, 0, 宽度, l 修饰符, %s, %d, %i, %u, %x, %X, %c, %%）
 * @param  buf   目标缓冲区（若为 NULL 或 size==0 则直接返回 0）
 * @param  size  缓冲区总字节数（自动预留末尾 '\0'）
 * @param  fmt   格式字符串
 * @return 实际写入 buf 的字节数（不含末尾 '\0'，必定 <= size - 1）
 * @note   零堆分配、无浮点依赖，适合 -nostdlib 嵌入式环境替代 newlib snprintf
 */
int mini_snprintf(char *buf, size_t size, const char *fmt, ...);

#endif /* MINI_FMT_H */
