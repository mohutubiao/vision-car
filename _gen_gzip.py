# -*- coding: utf-8 -*-
"""生成 main/web_server/gzip_html.h：把主页/配置页 HTML 预压缩成 gzip 内嵌数组。
改完 HTML 后运行本脚本重新生成，再编译即可。"""
import io, gzip, re
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "main/web_server/web_server.cc"
OUT = ROOT / "main/web_server/gzip_html.h"

s = io.open(SRC, "r", encoding="utf-8", errors="replace").read()

# 三个 R"html(...)html" 块：0=主页 1=保存页 2=配置页
blocks = re.findall(r'R"html\((.*?)\)html"', s, flags=re.S)

# 只压 block 0（主页）和 block 2（配置页）；保存页太小跳过
targets = [
    ("kIndexHtmlGz", blocks[0]),
    ("kConfigHtmlGz", blocks[2]),
]

lines = []
lines.append("// 自动生成，勿手改。改 HTML 后运行 _gen_gzip.py 重新生成。")
lines.append("#pragma once")
lines.append("#include <stdint.h>")
lines.append("")

for name, html in targets:
    raw = html.encode("utf-8")
    gz = gzip.compress(raw, 9, mtime=0)
    lines.append(f"static const uint8_t {name}[] = {{")
    for off in range(0, len(gz), 16):
        chunk = gz[off:off + 16]
        lines.append("    " + ",".join(f"0x{c:02x}" for c in chunk) + ",")
    lines.append("};")
    lines.append(f"static const unsigned {name}Len = {len(gz)};")
    lines.append("")

io.open(OUT, "w", encoding="utf-8", newline="\n").write("\n".join(lines))

for name, html in targets:
    print(f"{name}: {len(html.encode('utf-8'))} -> {len(gzip.compress(html.encode('utf-8'), 9, mtime=0))} bytes")
print("written:", OUT)
