# -*- coding: utf-8 -*-
"""把 WorkBuddy 交付的 OLED 素材转成本工程能直接用的头文件。

输入（外部交付物，不在仓库里，路径可改）：
  ...\\xiaozhi_oled_boot\\frames_data.h   开机动画 36 帧 × 1024B（行优先、MSB 在左）
  ...\\xiaozhi_oled_clock\\clock_bitmaps.h 待机时钟位图（行优先、MSB 在左）

输出：
  main/display/boot_frames.h   —— 转成**本工程 framebuffer 的原生格式**
                                  (byte = (y/8)*128 + x，bit = y%8，bit0 是页顶行)
                                  → 可直接 memcpy 进 fb_，不用逐像素
  main/display/clock_bitmaps.h —— 原样搬（去掉 Arduino 的 PROGMEM，GBK 转 UTF-8）

正常构建使用仓库内已生成的头文件，不依赖外部素材。
用法：python scripts/gen_oled_assets.py --boot <frames_data.h> --clock <clock_bitmaps.h>
"""
import argparse
import io
import os
import re

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "main", "display")
OUT_BOOT = os.path.join(ROOT, "boot_frames.h")
OUT_CLOCK = os.path.join(ROOT, "clock_bitmaps.h")

W, H = 128, 64
ROW_BYTES = W // 8          # 16
FRAME_BYTES = W * H // 8    # 1024


def read_text(path):
    raw = open(path, "rb").read()
    for enc in ("utf-8", "gbk", "latin-1"):
        try:
            return raw.decode(enc)
        except UnicodeDecodeError:
            continue
    return raw.decode("utf-8", "replace")


def extract_ada_frames(text):
    """抓 frames_ada 那个块里的所有 0x.. 数字。"""
    start = text.index("frames_ada")
    brace = text.index("{", start)
    end = text.index("};", brace)
    nums = re.findall(r"0[xX]([0-9a-fA-F]{1,2})\b", text[brace:end])
    data = bytearray(int(n, 16) for n in nums)
    if len(data) % FRAME_BYTES != 0:
        raise SystemExit("帧数据长度不是 1024 的倍数：%d" % len(data))
    return data


def to_page_format(data):
    """行优先 MSB → 本工程页格式（bit0 = 页顶行）。"""
    out = bytearray()
    for base in range(0, len(data), FRAME_BYTES):
        frame = data[base:base + FRAME_BYTES]
        for page in range(H // 8):
            for x in range(W):
                b = 0
                for bit in range(8):
                    y = page * 8 + bit
                    src = frame[y * ROW_BYTES + (x >> 3)]
                    if src & (0x80 >> (x & 7)):
                        b |= (1 << bit)
                out.append(b)
    return out


def write_boot(data_page):
    n = len(data_page) // FRAME_BYTES
    lines = [
        "// 自动生成，勿手改。重新生成：python scripts/gen_oled_assets.py",
        "// 来源：WorkBuddy xiaozhi_oled_boot/frames_data.h（36 帧 128x64）",
        "// 格式：本工程 framebuffer 原生页格式 —— byte=(y/8)*128+x，bit=y%8（bit0=页顶行）",
        "//       → 直接 memcpy(fb_, kBootFrames[i], 1024) 即可，无需逐像素转",
        "#pragma once",
        "#include <stdint.h>",
        "",
        "#define BOOT_FRAME_COUNT %d" % n,
        "#define BOOT_FRAME_BYTES %d" % FRAME_BYTES,
        "",
        "static const uint8_t kBootFrames[%d][%d] = {" % (n, FRAME_BYTES),
    ]
    for f in range(n):
        chunk = data_page[f * FRAME_BYTES:(f + 1) * FRAME_BYTES]
        lines.append("  {  // frame %d" % f)
        for i in range(0, len(chunk), 16):
            lines.append("    " + ",".join("0x%02X" % b for b in chunk[i:i + 16]) + ",")
        lines.append("  },")
    lines.append("};")
    lines.append("")
    io.open(OUT_BOOT, "w", encoding="utf-8", newline="\n").write("\n".join(lines))


ARRAY_RE = re.compile(
    r"const\s+uint8_t\s+(\w+)\[(\d+)\]\[(\d+)\]\s*=\s*\{(.*?)\};", re.S)


def split_row_bytes(text):
    """交付稿把「一行」写成 1 个 24/16 位字面量塞进 uint8_t 数组，C++ 会报
    narrowing conversion。这里按 [行][每行字节] 把它拆成真正的单字节。"""
    def one(m):
        name, rows, rb, body = m.group(1), int(m.group(2)), int(m.group(3)), m.group(4)
        vals = [int(v, 16) for v in re.findall(r"0[xX]([0-9a-fA-F]+)", body)]
        if len(vals) != rows:
            raise SystemExit("%s：字面量 %d 个，但声明是 [%d][%d]"
                             % (name, len(vals), rows, rb))
        out = ["const uint8_t %s[%d][%d] = {" % (name, rows, rb)]
        line = "  "
        for i, v in enumerate(vals):
            for k in range(rb):
                b = (v >> (8 * (rb - 1 - k))) & 0xFF
                line += "0x%02X," % b
            if (i + 1) % 6 == 0:
                out.append(line)
                line = "  "
        if line.strip():
            out.append(line)
        out.append("};")
        return "\n".join(out)
    return ARRAY_RE.sub(one, text)


def write_clock(text):
    text = text.replace("PROGMEM", "")
    text = text.replace("#ifndef CLOCK_BITMAPS_H", "#pragma once\n// 自动生成，勿手改。重新生成：python scripts/gen_oled_assets.py")
    # 只保留一份 #pragma once
    text = re.sub(r"#ifndef CLOCK_BITMAPS_H[^\n]*\n", "", text, count=1)
    text = re.sub(r"#define CLOCK_BITMAPS_H[^\n]*\n", "", text, count=1)
    text = text.replace("#endif", "")
    text = split_row_bytes(text)
    head = ("// 来源：WorkBuddy xiaozhi_oled_clock/clock_bitmaps.h\n"
            "// 位序：行优先、MSB 在左；每个数组按 [行][每行字节] 排列，\n"
            "//       取第 d 个字形要用 &arr[d * 高度][0]（见 CarOledDisplay::DrawBitmap1bpp）\n")
    io.open(OUT_CLOCK, "w", encoding="utf-8", newline="\n").write(head + text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--boot", required=True, help="Source boot frames header")
    parser.add_argument("--clock", required=True, help="Source clock bitmaps header")
    args = parser.parse_args()
    boot_src = read_text(args.boot)
    frames = extract_ada_frames(boot_src)
    write_boot(to_page_format(frames))
    write_clock(read_text(args.clock))
    print("boot: %d 帧, %d 字节/帧 -> %s" % (len(frames) // FRAME_BYTES, FRAME_BYTES, OUT_BOOT))
    print("clock -> %s" % OUT_CLOCK)


if __name__ == "__main__":
    main()
