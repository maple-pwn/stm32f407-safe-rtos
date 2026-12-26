#!/usr/bin/env python3
"""自动提取源码字符串字面量中实际引用的汉字，生成统一无损压缩字库头文件 (inc/font_data.h)。

压缩架构（ASCII 8x16 与 汉字 16x16 共享码表与 MSB-first 位流）：
  1. 提取汉字行模式 (hi!=prev_hi && lo!=prev_lo) 中 Top-32 最高频 16-bit 整行模式作为行字典
     FONT_ZH_ROW_DICT[32] (64 B)。
  2. 对 ASCII 与汉字的全部“非重复差异字节”共同构建一棵长度受限 (<=16 bit) 的 8-bit
     规范 Huffman (Canonical Huffman) 码表：FONT_HUFF_COUNTS[16] + FONT_HUFF_SYMS[M]。
  3. 位流 FONT_BITSTREAM[] 按 MSB-first 紧凑存放：
     - 先存 95 个 ASCII 8x16 字模（每 8 字在 FONT_ASCII_BLK_BITS[] 记一次 uint16 bit 偏移）：
       每行 (prev=0): 0 -> 重复上一行; 1 + Huff(b) -> 写入新字节并更新 prev。
     - 再存 N 个按 Unicode 升序排列的 16x16 汉字（每 8 字在 FONT_ZH_BLK_BITS[] 记一次 uint16 bit 偏移）：
       每行 (ph=0, pl=0):
         - 0       + Huff(h) + Huff(l) : 高低字节均变且未命中字典
         - 100                         : 与上一行完全相同
         - 101     + Huff(h)           : 仅高字节变化
         - 110     + 5-bit dict_idx    : 整行命中 Top-32 字典
         - 111     + Huff(l)           : 仅低字节变化
  4. 生成前执行严格逐字逐位往返解码校验，确保 100% 无损且总位数 < 65536。
"""

import heapq
import re
from collections import Counter
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont


BLK_STRIDE = 8
ZH_DICT_MAX = 32
HUFF_MAX_LEN = 16


def unique_zh_chars(text: str) -> list[str]:
    """去重并按 Unicode 码点升序排列所有非空白非 ASCII 字符（便于嵌入式端二分查找）。"""
    seen = set()
    chars = []
    for ch in text:
        if ord(ch) > 0x7F and not ch.isspace() and ch not in seen:
            seen.add(ch)
            chars.append(ch)
    chars.sort(key=ord)
    return chars


def render_ascii_8x16(font_path: str) -> list[list[int]]:
    """使用指定等宽字体光栅化 ASCII 0x20..0x7E 共 95 个 8x16 单色点阵字符。"""
    font = ImageFont.truetype(font_path, 15)
    glyphs = []
    for code in range(0x20, 0x7F):
        ch = chr(code)
        img = Image.new("1", (8, 16), 0)
        draw = ImageDraw.Draw(img)
        bbox = draw.textbbox((0, 0), ch, font=font)
        w = bbox[2] - bbox[0]
        x = max(0, (8 - w) // 2 - bbox[0])
        draw.text((x, 1), ch, fill=1, font=font)
        rows = []
        for y in range(16):
            byte = 0
            for x in range(8):
                if img.getpixel((x, y)):
                    byte |= (0x80 >> x)
            rows.append(byte)
        glyphs.append(rows)
    return glyphs


def render_zh_16x16(font_path: str, chars: list[str]) -> list[tuple[int, list[int]]]:
    """使用宋体光栅化汉字列表为 (Unicode码点, 16行uint16像素数组)。"""
    font = ImageFont.truetype(font_path, 16)
    out = []
    for ch in chars:
        img = Image.new("1", (16, 16), 0)
        draw = ImageDraw.Draw(img)
        draw.text((0, 0), ch, fill=1, font=font)
        if img.getbbox() is None:
            gimg = Image.new("L", (16, 16), 0)
            gdraw = ImageDraw.Draw(gimg)
            gdraw.text((0, 0), ch, fill=255, font=font)
            img = gimg.point(lambda p: 1 if p > 96 else 0, mode="1")
        rows = []
        for y in range(16):
            w16 = 0
            for x in range(16):
                if img.getpixel((x, y)):
                    w16 |= (0x8000 >> x)
            rows.append(w16)
        out.append((ord(ch), rows))
    return out


def build_canonical_huffman(
    syms_stream: list[int],
) -> tuple[list[int], list[int], dict[int, tuple[int, int]]]:
    """构建长度 <= HUFF_MAX_LEN 的规范 Huffman 码表，返回 (counts[16], syms, encode_map)。"""
    freq = Counter(syms_stream)
    assert len(freq) >= 2, "Need at least 2 distinct symbols for Huffman"

    heap = [[w, [s, 0]] for s, w in freq.items()]
    heapq.heapify(heap)
    while len(heap) > 1:
        lo = heapq.heappop(heap)
        hi = heapq.heappop(heap)
        for pair in lo[1:]:
            pair[1] += 1
        for pair in hi[1:]:
            pair[1] += 1
        heapq.heappush(heap, [lo[0] + hi[0]] + lo[1:] + hi[1:])

    lens = {s: l for s, l in heap[0][1:]}
    max_len = max(lens.values())
    assert max_len <= HUFF_MAX_LEN, f"Huffman code length {max_len} exceeds {HUFF_MAX_LEN}"

    # 规范序：先按码长升序，再按符号值升序
    ordered = sorted(lens.items(), key=lambda kv: (kv[1], kv[0]))
    counts = [0] * HUFF_MAX_LEN
    syms: list[int] = []
    enc_map: dict[int, tuple[int, int]] = {}
    code = 0
    prev_len = 0
    for s, l in ordered:
        code <<= (l - prev_len)
        counts[l - 1] += 1
        syms.append(s)
        enc_map[s] = (code, l)
        code += 1
        prev_len = l
    return counts, syms, enc_map


class BitWriter:
    def __init__(self) -> None:
        self.bits: list[int] = []

    def put(self, val: int, n: int) -> None:
        for i in range(n - 1, -1, -1):
            self.bits.append((val >> i) & 1)

    def pos(self) -> int:
        return len(self.bits)

    def to_bytes(self) -> bytes:
        out = bytearray((len(self.bits) + 7) // 8)
        for i, b in enumerate(self.bits):
            if b:
                out[i >> 3] |= (0x80 >> (i & 7))
        return bytes(out)


class BitReader:
    def __init__(self, data: bytes, pos: int) -> None:
        self.data = data
        self.pos = pos

    def get(self, n: int) -> int:
        v = 0
        for _ in range(n):
            b = (self.data[self.pos >> 3] >> (7 - (self.pos & 7))) & 1
            v = (v << 1) | b
            self.pos += 1
        return v

    def huff(self, counts: list[int], syms: list[int]) -> int:
        code = 0
        first = 0
        idx = 0
        for l in range(1, HUFF_MAX_LEN + 1):
            code = (code << 1) | self.get(1)
            c = counts[l - 1]
            if code < first + c:
                return syms[idx + (code - first)]
            idx += c
            first = (first + c) << 1
        raise AssertionError("Invalid Huffman code in bitstream")


def compress_unified(
    ascii_glyphs: list[list[int]],
    zh_glyphs: list[tuple[int, list[int]]],
) -> dict:
    """执行统一无损压缩并完成全部 95 ASCII + N 汉字的位级往返解码断言。"""
    # 1. 统计汉字高低均变行并选出 Top-32 字典
    both_diff_freq: Counter[int] = Counter()
    for _, rows in zh_glyphs:
        ph, pl = 0, 0
        for w in rows:
            h, l = (w >> 8) & 0xFF, w & 0xFF
            if h != ph and l != pl:
                both_diff_freq[w] += 1
            ph, pl = h, l

    row_dict = [w for w, cnt in both_diff_freq.most_common(ZH_DICT_MAX) if cnt >= 3]
    while len(row_dict) < ZH_DICT_MAX:
        # 仅在有效高频项充足时填满 32 项（否则用真实高频项补足或保留实际长度）
        break
    dict_map = {w: idx for idx, w in enumerate(row_dict)}

    # 2. 收集全部非重复差异字节，构建共享 Canonical Huffman 码表
    diff_syms: list[int] = []
    for rows in ascii_glyphs:
        prev = 0
        for b in rows:
            if b != prev:
                diff_syms.append(b)
            prev = b
    for _, rows in zh_glyphs:
        ph, pl = 0, 0
        for w in rows:
            h, l = (w >> 8) & 0xFF, w & 0xFF
            if h != ph and l != pl:
                if w not in dict_map:
                    diff_syms.append(h)
                    diff_syms.append(l)
            elif h != ph:
                diff_syms.append(h)
            elif l != pl:
                diff_syms.append(l)
            ph, pl = h, l

    counts, syms, enc_map = build_canonical_huffman(diff_syms)

    # 3. 编码统一 MSB-first 位流
    bw = BitWriter()
    ascii_blk_bits: list[int] = []
    for idx, rows in enumerate(ascii_glyphs):
        if (idx % BLK_STRIDE) == 0:
            ascii_blk_bits.append(bw.pos())
        prev = 0
        for b in rows:
            if b == prev:
                bw.put(0, 1)
            else:
                bw.put(1, 1)
                c, l = enc_map[b]
                bw.put(c, l)
                prev = b

    zh_codes: list[int] = []
    zh_blk_bits: list[int] = []
    for idx, (cp, rows) in enumerate(zh_glyphs):
        zh_codes.append(cp)
        if (idx % BLK_STRIDE) == 0:
            zh_blk_bits.append(bw.pos())
        ph, pl = 0, 0
        for w in rows:
            h, l = (w >> 8) & 0xFF, w & 0xFF
            if h != ph and l != pl:
                if w in dict_map:
                    bw.put(0b110, 3)
                    bw.put(dict_map[w], 5)
                else:
                    bw.put(0, 1)
                    ch, lh = enc_map[h]
                    cl, ll = enc_map[l]
                    bw.put(ch, lh)
                    bw.put(cl, ll)
            elif h == ph and l == pl:
                bw.put(0b100, 3)
            elif h != ph:
                bw.put(0b101, 3)
                ch, lh = enc_map[h]
                bw.put(ch, lh)
            else:
                bw.put(0b111, 3)
                cl, ll = enc_map[l]
                bw.put(cl, ll)
            ph, pl = h, l

    total_bits = bw.pos()
    assert total_bits < 65536, f"Total font bitstream {total_bits} bits exceeds uint16 offset"
    stream = bw.to_bytes()

    # 4. 严格位级往返解码断言（镜像 C 端 decode_ascii8 / decode_zh16）
    for idx, expected in enumerate(ascii_glyphs):
        br = BitReader(stream, ascii_blk_bits[idx // BLK_STRIDE])
        target_in_blk = idx % BLK_STRIDE
        dec = []
        for g in range(target_in_blk + 1):
            prev = 0
            cur = []
            for _ in range(16):
                if br.get(1) == 1:
                    prev = br.huff(counts, syms)
                cur.append(prev)
            if g == target_in_blk:
                dec = cur
        assert dec == expected, f"ASCII round-trip mismatch at idx={idx} (0x{0x20+idx:02X})"

    for idx, (cp, expected) in enumerate(zh_glyphs):
        br = BitReader(stream, zh_blk_bits[idx // BLK_STRIDE])
        target_in_blk = idx % BLK_STRIDE
        dec = []
        for g in range(target_in_blk + 1):
            ph, pl = 0, 0
            cur = []
            for _ in range(16):
                if br.get(1) == 0:
                    ph = br.huff(counts, syms)
                    pl = br.huff(counts, syms)
                else:
                    sub = br.get(2)
                    if sub == 0:
                        pass
                    elif sub == 1:
                        ph = br.huff(counts, syms)
                    elif sub == 2:
                        dw = row_dict[br.get(5)]
                        ph, pl = (dw >> 8) & 0xFF, dw & 0xFF
                    else:
                        pl = br.huff(counts, syms)
                cur.append((ph << 8) | pl)
            if g == target_in_blk:
                dec = cur
        assert dec == expected, f"ZH round-trip mismatch at U+{cp:04X}"

    return {
        "row_dict": row_dict,
        "counts": counts,
        "syms": syms,
        "ascii_blk_bits": ascii_blk_bits,
        "zh_codes": zh_codes,
        "zh_blk_bits": zh_blk_bits,
        "stream": stream,
        "total_bits": total_bits,
    }


def main() -> None:
    """扫描 src/ 与 inc/ 全部 C/H 源文件字符串字面量，输出 inc/font_data.h。"""
    root = Path(__file__).resolve().parent.parent
    out_path = root / "inc" / "font_data.h"
    ascii_font = r"C:\Windows\Fonts\consola.ttf"
    zh_font = r"C:\Windows\Fonts\simsun.ttc"

    # 同步匹配双引号字符串、/* ... */ 块注释与 // 行注释，避免中文注释混入字库
    lit_pattern = re.compile(r'"(?:\\.|[^"\\])*"|/\*[\s\S]*?\*/|//[^\n]*')
    extra = []
    for folder in ("src", "inc"):
        for p in (root / folder).glob("*.[ch]"):
            if p.name == "font_data.h":
                continue
            src = p.read_text(encoding="utf-8", errors="ignore")
            for m in lit_pattern.finditer(src):
                tok = m.group(0)
                if tok.startswith('"'):
                    extra.append(tok)

    ascii_glyphs = render_ascii_8x16(ascii_font)
    zh_chars = unique_zh_chars("\n".join(extra))
    zh_glyphs = render_zh_16x16(zh_font, zh_chars)
    pkg = compress_unified(ascii_glyphs, zh_glyphs)

    row_dict = pkg["row_dict"]
    counts = pkg["counts"]
    syms = pkg["syms"]
    ascii_blk_bits = pkg["ascii_blk_bits"]
    zh_codes = pkg["zh_codes"]
    zh_blk_bits = pkg["zh_blk_bits"]
    stream = pkg["stream"]

    lines = [
        "/**",
        " * @file    font_data.h",
        " * @brief   自动生成的统一无损压缩字库（ASCII 8x16 + 汉字 16x16，请勿手工编辑）",
        " * @details 由 tools/gen_font.py 生成：半行差分 + Top-32 整行字典 + 共享规范 Huffman。",
        " *          修改或新增中文 UI 字符串后编译前须重新运行脚本。",
        " */",
        "#ifndef FONT_DATA_H",
        "#define FONT_DATA_H",
        "",
        "#include <stdint.h>",
        "",
        f"#define FONT_ASCII_COUNT   {len(ascii_glyphs)}U",
        f"#define FONT_ZH16_COUNT    {len(zh_codes)}U",
        f"#define FONT_BLK_STRIDE    {BLK_STRIDE}U",
        f"#define FONT_ZH_DICT_COUNT {len(row_dict)}U",
        f"#define FONT_HUFF_MAX_LEN  {HUFF_MAX_LEN}U",
        f"#define FONT_HUFF_SYMS_CNT {len(syms)}U",
        "",
        "/* Top-32 高频汉字 16-bit 整行像素字典（模式 110 + 5-bit 索引） */",
        "static const uint16_t FONT_ZH_ROW_DICT[FONT_ZH_DICT_COUNT] = {",
    ]
    for i in range(0, len(row_dict), 8):
        lines.append("    " + ", ".join(f"0x{v:04X}U" for v in row_dict[i : i + 8]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("/* 规范 Huffman 各码长 (1..16 bit) 符号个数 */")
    lines.append("static const uint8_t FONT_HUFF_COUNTS[FONT_HUFF_MAX_LEN] = {")
    lines.append("    " + ", ".join(f"{c}U" for c in counts))
    lines.append("};")
    lines.append("")
    lines.append("/* 规范 Huffman 排序符号表（非重复差异字节） */")
    lines.append("static const uint8_t FONT_HUFF_SYMS[FONT_HUFF_SYMS_CNT] = {")
    for i in range(0, len(syms), 16):
        lines.append("    " + ", ".join(f"0x{b:02X}U" for b in syms[i : i + 16]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("/* ASCII 每 8 字一组在 FONT_BITSTREAM 中的起始 bit 偏移 */")
    lines.append(f"static const uint16_t FONT_ASCII_BLK_BITS[{len(ascii_blk_bits)}] = {{")
    for i in range(0, len(ascii_blk_bits), 12):
        lines.append("    " + ", ".join(f"{v}U" for v in ascii_blk_bits[i : i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("/* 按 Unicode 码点升序排列，供 lcd_ili9806g.c 的 decode_zh16() 二分查找 */")
    lines.append("static const uint16_t FONT_ZH_CODES[FONT_ZH16_COUNT] = {")
    for i in range(0, len(zh_codes), 12):
        lines.append("    " + ", ".join(f"0x{v:04X}U" for v in zh_codes[i : i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("/* 汉字每 8 字一组在 FONT_BITSTREAM 中的起始 bit 偏移 */")
    lines.append(f"static const uint16_t FONT_ZH_BLK_BITS[{len(zh_blk_bits)}] = {{")
    for i in range(0, len(zh_blk_bits), 12):
        lines.append("    " + ", ".join(f"{v}U" for v in zh_blk_bits[i : i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append(f"/* 统一 MSB-first 压缩位流（{pkg['total_bits']} bits = {len(stream)} B） */")
    lines.append(f"static const uint8_t FONT_BITSTREAM[{len(stream)}] = {{")
    for i in range(0, len(stream), 16):
        lines.append("    " + ", ".join(f"0x{b:02X}U" for b in stream[i : i + 16]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("#endif /* FONT_DATA_H */")
    lines.append("")

    out_path.write_text("\n".join(lines), encoding="utf-8")
    tbl_b = len(row_dict) * 2 + len(counts) + len(syms)
    idx_b = (len(ascii_blk_bits) + len(zh_codes) + len(zh_blk_bits)) * 2
    total_ro = tbl_b + idx_b + len(stream)
    print(
        f"Generated {out_path}: {len(ascii_glyphs)} ASCII + {len(zh_codes)} ZH chars, "
        f"tbl={tbl_b} B (dict={len(row_dict)*2} huff={len(counts)+len(syms)}), "
        f"idx={idx_b} B, stream={len(stream)} B ({pkg['total_bits']} bits), "
        f"total font rodata={total_ro} B (round-trip verified)"
    )


if __name__ == "__main__":
    main()
