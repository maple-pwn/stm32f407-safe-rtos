/**
 * @file    syscalls.c
 * @brief   -nostdlib 模式下自实现的独立内存与字符串基础原语
 * @details 完全去除 newlib-nano / crt0 后，消除 __sf (312 B)、_impure_data (76 B) 等隐式残留。
 *          CMakeLists.txt 对本文件单独关闭 -fno-lto -fno-builtin -fno-tree-loop-distribute-patterns，
 *          防止 GCC -Os 循环模式识别把手写循环重新改写为自递归 memcpy/memset/strlen 调用。
 */
#include <stddef.h>
#include <stdint.h>

/** @brief 逐字节拷贝内存（要求 dst 与 src 区域不重叠） */
__attribute__((used)) void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) {
        *d++ = *s++;
    }
    return dst;
}

/** @brief 支持重叠区域的内存搬移（dst > src 时从尾向前拷贝防覆盖） */
__attribute__((used)) void *memmove(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (d < s) {
        while (n--) {
            *d++ = *s++;
        }
    } else if (d > s) {
        d += n;
        s += n;
        while (n--) {
            *--d = *--s;
        }
    }
    return dst;
}

/** @brief 用字节值 (uint8_t)c 填充指定长度内存 */
__attribute__((used)) void *memset(void *dst, int c, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    uint8_t v = (uint8_t)c;
    while (n--) {
        *d++ = v;
    }
    return dst;
}

/** @brief 计算以 '\0' 结尾的字符串字节长度 */
__attribute__((used)) size_t strlen(const char *s)
{
    const char *p = s;
    while (*p) {
        p++;
    }
    return (size_t)(p - s);
}
