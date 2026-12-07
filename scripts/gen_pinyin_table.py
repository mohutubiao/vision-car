# -*- coding: utf-8 -*-
"""生成 main/audio/pinyin_table.h：汉字 → 无调拼音 的离线查找表。

用户在网页里只填中文唤醒词，设备端用这张表把中文转成拼音再喂给
esp_mn_commands_add()（该 API 只吃拼音）。

表结构（全部 const，放 flash，不占 RAM）：
    kPyCodepoints[N]  升序的 Unicode 码点（uint16）
    kPyOffsets[N]     每个字对应 kPyBlob 里的偏移
    kPyBlob[]         "ni\0hao\0..." 连续存的无调拼音
查找：二分码点 → 偏移 → 字符串。

用法：python scripts/gen_pinyin_table.py
依赖：pip install pypinyin
"""
import io
import os

from pypinyin import lazy_pinyin

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "main", "audio", "pinyin_table.h")


def collect_chars():
    """GB2312 一级+二级汉字（6763 个），覆盖日常用字。"""
    chars = []
    for hi in range(0xB0, 0xF8):
        for lo in range(0xA1, 0xFF):
            try:
                ch = bytes([hi, lo]).decode("gb2312")
            except UnicodeDecodeError:
                continue
            chars.append(ch)
    return chars


def main():
    chars = sorted(set(collect_chars()), key=lambda c: ord(c))

    entries = []      # (codepoint, syllable)
    skipped = 0
    for ch in chars:
        cp = ord(ch)
        if not (0x4E00 <= cp <= 0x9FFF):
            continue
        py = lazy_pinyin(ch)
        if not py:
            skipped += 1
            continue
        syl = py[0]
        if not syl or any(not ('a' <= c <= 'z') for c in syl):
            skipped += 1
            continue
        entries.append((cp, syl))

    blob = bytearray()
    offsets = []
    for _, syl in entries:
        offsets.append(len(blob))
        blob += syl.encode("ascii") + b"\0"

    assert len(blob) < 65536, "blob 超过 uint16 偏移上限"

    lines = []
    lines.append("// 自动生成，勿手改。重新生成：python scripts/gen_pinyin_table.py")
    lines.append("// 数据来源：GB2312 汉字 + pypinyin 无调拼音")
    lines.append("#pragma once")
    lines.append("#include <stdint.h>")
    lines.append("")
    lines.append("// 汉字总数 %d（跳过 %d 个无法转写的）" % (len(entries), skipped))
    lines.append("static const uint16_t kPyCodepoints[%d] = {" % len(entries))
    for i in range(0, len(entries), 12):
        lines.append("    " + ",".join("0x%04X" % cp for cp, _ in entries[i:i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("static const uint16_t kPyOffsets[%d] = {" % len(offsets))
    for i in range(0, len(offsets), 12):
        lines.append("    " + ",".join(str(v) for v in offsets[i:i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("static const char kPyBlob[%d] = {" % len(blob))
    for i in range(0, len(blob), 20):
        lines.append("    " + ",".join(str(b) for b in blob[i:i + 20]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("static constexpr int kPyCount = %d;" % len(entries))
    lines.append("")

    with io.open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))

    print("chars=%d blob=%d bytes  ->  %s" % (len(entries), len(blob), os.path.abspath(OUT)))


if __name__ == "__main__":
    main()
