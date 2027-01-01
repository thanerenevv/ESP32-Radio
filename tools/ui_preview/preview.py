#!/usr/bin/env python3
"""Draw every screen on a PC, with the same code the radio runs.

    python3 tools/ui_preview/preview.py [U8g2 folder] [output.png]

The U8g2 folder is found by itself once PlatformIO has built the project. Needs only
Python and a C/C++ compiler.
"""
import glob
import os
import struct
import subprocess
import sys
import tempfile
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCALE, GAP, COLUMNS = 3, 24, 4
LIT, DARK, PAGE = (205, 232, 255), (6, 8, 14), (38, 42, 52)


def build_and_run(u8g2):
    clib = os.path.join(u8g2, "src", "clib")
    with tempfile.TemporaryDirectory() as tmp:
        sources = glob.glob(os.path.join(clib, "*.c"))
        subprocess.check_call(["cc", "-O1", "-w", "-ffunction-sections", "-fdata-sections", "-c"] + sources, cwd=tmp)
        exe = os.path.join(tmp, "render")
        core = os.path.join(ROOT, "lib", "wt_core", "src")
        subprocess.check_call(
            ["c++", "-std=gnu++17", "-Wall", "-Wextra", "-Wl,--gc-sections", "-I" + os.path.join(u8g2, "src"), "-I" + core,
             "-I" + os.path.join(ROOT, "src"), "-I" + os.path.join(ROOT, "include"),
             os.path.join(ROOT, "tools", "ui_preview", "render.cpp"), os.path.join(ROOT, "src", "screens.cpp"),
             os.path.join(core, "wt_dsp.cpp")] + glob.glob(os.path.join(tmp, "*.o")) + ["-o", exe])
        lines = subprocess.check_output([exe], text=True).splitlines()
    return [lines[i + 1:i + 65] for i in range(0, len(lines), 65)]


def write_png(path, frames):
    rows = -(-len(frames) // COLUMNS)
    cw, ch = 128 * SCALE + GAP, 64 * SCALE + GAP
    width, height = COLUMNS * cw + GAP, rows * ch + GAP
    image = [bytearray(bytes(PAGE) * width) for _ in range(height)]
    for n, frame in enumerate(frames):
        x0, y0 = GAP + n % COLUMNS * cw, GAP + n // COLUMNS * ch
        for y in range(64 * SCALE):
            line = b"".join(bytes(LIT if c == "1" else DARK) * SCALE for c in frame[y // SCALE])
            image[y0 + y][3 * x0:3 * x0 + len(line)] = line
    raw = b"".join(b"\0" + bytes(r) for r in image)

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def main():
    found = sys.argv[1:2] or glob.glob(os.path.join(ROOT, ".pio", "libdeps", "*", "U8g2"))
    if not found:
        sys.exit(__doc__)
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "docs", "screens.png")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    write_png(out, build_and_run(found[0]))
    print("wrote", out)


if __name__ == "__main__":
    main()
