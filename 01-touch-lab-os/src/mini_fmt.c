/**
 * @file    mini_fmt.c
 * @brief   零堆分配轻量级格式化实现（无动态内存、无浮点依赖）
 */
#include "mini_fmt.h"
#include <stdarg.h>
#include <stdint.h>

/* 输出缓冲区游标上下文 */
typedef struct {
    char  *buf; /* 目标字符串缓冲首址 */
    size_t cap; /* 缓冲区总容量（字节） */
    size_t pos; /* 当前已写入字节数（始终 <= cap - 1，为末尾 '\0' 预留空间） */
} FmtOut;

/* 安全追加单个字符，越界时自动截断但不破坏结束符位置 */
static void out_ch(FmtOut *o, char ch)
{
    if (o->pos + 1U < o->cap) {
        o->buf[o->pos] = ch;
    }
    if (o->pos + 1U < o->cap) {
        o->pos++;
    }
}

/* 按宽度、对齐方向与填充字符输出字符串切片 */
static void out_padded(FmtOut *o, const char *s, size_t len, int width, int left_align, char pad_ch)
{
    int pad = (width > (int)len) ? (width - (int)len) : 0;
    if (!left_align) {
        while (pad-- > 0) out_ch(o, pad_ch);
    }
    for (size_t i = 0U; i < len; ++i) {
        out_ch(o, s[i]);
    }
    if (left_align) {
        while (pad-- > 0) out_ch(o, ' ');
    }
}

/* 将 32 位无符号数转换为指定进制 (10/16) 正序 ASCII 字符串，返回字符长度 */
static size_t u32_to_str(uint32_t v, uint32_t base, int upper, char *tmp)
{
    const char *dig = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    char rev[12];
    size_t n = 0U;
    if (v == 0U) {
        rev[n++] = '0';
    } else {
        while (v > 0U) {
            rev[n++] = dig[v % base];
            v /= base;
        }
    }
    for (size_t i = 0U; i < n; ++i) {
        tmp[i] = rev[n - 1U - i];
    }
    return n;
}

int mini_snprintf(char *buf, size_t size, const char *fmt, ...)
{
    if (!buf || size == 0U) return 0;
    if (!fmt) {
        buf[0] = '\0';
        return 0;
    }

    FmtOut o;
    o.buf = buf;
    o.cap = size;
    o.pos = 0U;

    va_list ap;
    va_start(ap, fmt);

    while (*fmt) {
        if (*fmt != '%') {
            out_ch(&o, *fmt++);
            continue;
        }
        fmt++;
        if (*fmt == '%') {
            out_ch(&o, '%');
            fmt++;
            continue;
        }

        int left_align = 0;
        char pad_ch = ' ';
        for (;;) {
            if (*fmt == '-') { left_align = 1; fmt++; }
            else if (*fmt == '0') { pad_ch = '0'; fmt++; }
            else break;
        }
        if (left_align) pad_ch = ' ';

        int width = 0;
        while (*fmt >= '0' && *fmt <= '9') {
            width = width * 10 + (*fmt - '0');
            fmt++;
        }

        int is_long = 0;
        if (*fmt == 'l') {
            is_long = 1;
            fmt++;
        }

        char spec = *fmt ? *fmt++ : '\0';
        if (spec == 's') {
            const char *s = va_arg(ap, const char *);
            if (!s) s = "";
            size_t len = 0U;
            while (s[len]) len++;
            out_padded(&o, s, len, width, left_align, ' ');
        } else if (spec == 'd' || spec == 'i') {
            int32_t sv = is_long ? (int32_t)va_arg(ap, long) : (int32_t)va_arg(ap, int);
            char tmp[14];
            size_t len = 0U;
            uint32_t uv;
            if (sv < 0) {
                /* 采用 -(sv + 1) + 1 转换绝对值，避免 INT32_MIN (-2147483648) 取反溢出 */
                uv = (uint32_t)(-(sv + 1)) + 1U;
                if (pad_ch == '0' && !left_align) {
                    out_ch(&o, '-');
                    if (width > 0) width--;
                    len = u32_to_str(uv, 10U, 0, tmp);
                    out_padded(&o, tmp, len, width, 0, '0');
                    continue;
                }
                tmp[0] = '-';
                len = 1U + u32_to_str(uv, 10U, 0, tmp + 1);
            } else {
                len = u32_to_str((uint32_t)sv, 10U, 0, tmp);
            }
            out_padded(&o, tmp, len, width, left_align, pad_ch);
        } else if (spec == 'u' || spec == 'x' || spec == 'X') {
            uint32_t uv = is_long ? (uint32_t)va_arg(ap, unsigned long) : (uint32_t)va_arg(ap, unsigned int);
            char tmp[12];
            uint32_t base = (spec == 'u') ? 10U : 16U;
            size_t len = u32_to_str(uv, base, (spec == 'X'), tmp);
            out_padded(&o, tmp, len, width, left_align, pad_ch);
        } else if (spec == 'c') {
            char ch = (char)va_arg(ap, int);
            out_padded(&o, &ch, 1U, width, left_align, ' ');
        }
    }

    va_end(ap);
    o.buf[o.pos] = '\0';
    return (int)o.pos;
}
