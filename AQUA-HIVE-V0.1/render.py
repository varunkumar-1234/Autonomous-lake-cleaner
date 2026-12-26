"""Portable GIF recordings and experiment plots using the standard library."""
from __future__ import annotations

import html
import json
import math
import struct

PALETTE = (
    (9, 24, 35), (25, 49, 61), (56, 205, 189), (246, 186, 80),
    (124, 156, 252), (248, 249, 255), (105, 132, 141), (29, 65, 75),
)
COLORS = ("#087e8b", "#793d92", "#2166bb", "#bc5100", "#b03562", "#4e7221")


def write_dashboard(path, template, cases):
    document = template.read_text(encoding="utf-8")
    payload = json.dumps(cases, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    path.write_text(document.replace("/* EMBEDDED_DATA */", payload), encoding="utf-8")


def plot(path, rows, metric, title, y_label, maximum, ticks):
    width, height = 940, 510
    left, right, top, bottom = 80, 666, 92, 424
    sizes = sorted({row["size"] for row in rows})
    scenarios = list(dict.fromkeys(row["scenario"] for row in rows))
    x = lambda size: left + (right - left) * size / max(sizes)
    y = lambda value: bottom - (bottom - top) * value / maximum
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" role="img" viewBox="0 0 {width} {height}" '
        f'aria-labelledby="title desc"><title id="title">{html.escape(title)}</title>'
        '<desc id="desc">Six scenario series and their pooled mean. Each point is a five-seed mean.</desc>',
        f'<rect width="{width}" height="{height}" fill="#f8fafb"/>',
        '<g font-family="Inter, Segoe UI, sans-serif" fill="#102b38">',
        f'<text x="30" y="42" font-size="26" font-weight="700">{html.escape(title)}</text>',
        '<text x="30" y="66" font-size="13">180 s trials · five paired seeds per scenario · 0 USVs = active collector only</text>',
        f'<text x="25" y="260" font-size="13" text-anchor="middle" transform="rotate(-90 25 260)">{html.escape(y_label)}</text>',
        '<text x="373" y="484" font-size="14" text-anchor="middle">Fleet size (USVs)</text>',
    ]
    for tick in ticks:
        lines.append(f'<path d="M{left} {y(tick):.1f}H{right}" stroke="#dce5e9"/>'
                     f'<text x="{left-10}" y="{y(tick)+4:.1f}" text-anchor="end" font-size="12">{tick:g}</text>')
    for size in sizes:
        lines.append(f'<text x="{x(size):.1f}" y="{bottom+24}" text-anchor="middle" font-size="13">{size}</text>')

    def draw(values, color, label, index, pooled=False):
        points = " ".join(f"{x(size):.1f},{y(value):.1f}" for size, value in zip(sizes, values))
        weight = 3.4 if pooled else 1.85
        dash = ' stroke-dasharray="6 4"' if pooled else ""
        lines.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="{weight}"{dash}/>')
        for size, value in zip(sizes, values):
            lines.append(f'<circle cx="{x(size):.1f}" cy="{y(value):.1f}" r="{4 if pooled else 3}" fill="{color}"/>')
        key_y = 120 + 34 * index
        lines.append(f'<path d="M700 {key_y}h20" stroke="{color}" stroke-width="{weight}"{dash}/>'
                     f'<text x="730" y="{key_y+4}" font-size="12">{html.escape(label)}</text>')

    for index, scenario in enumerate(scenarios):
        group = [row for row in rows if row["scenario"] == scenario]
        lookup = {row["size"]: row[metric] for row in group}
        draw([lookup[size] for size in sizes], COLORS[index], group[0]["name"], index)
    pooled = [sum(row[metric] for row in rows if row["size"] == size) / len(scenarios) for size in sizes]
    draw(pooled, "#102b38", "All scenarios", len(scenarios), pooled=True)
    lines.append("</g></svg>")
    return path.write_text("\n".join(lines), encoding="utf-8")


def gif_lzw(pixels):
    """Encode GIF palette indices using 9-bit codes and periodic clear codes."""
    clear, end = 256, 257
    output = bytearray()
    bits = accumulator = 0

    def emit(code):
        nonlocal bits, accumulator
        accumulator |= code << bits
        bits += 9
        while bits >= 8:
            output.append(accumulator & 255)
            accumulator >>= 8
            bits -= 8

    emit(clear)
    table = {}
    next_code = 258
    prefix = pixels[0]
    for pixel in pixels[1:]:
        pair = (prefix, pixel)
        if pair in table:
            prefix = table[pair]
            continue
        emit(prefix)
        if next_code == 510:
            emit(clear)
            table.clear()
            next_code = 258
        else:
            table[pair] = next_code
            next_code += 1
        prefix = pixel
    emit(prefix)
    emit(end)
    if bits:
        output.append(accumulator & 255)
    return output


def draw_frame(frame, dimensions, collector, width, height):
    pixels = bytearray(width * height)
    border = 14
    zoom = min((width - 2 * border) / dimensions[0], (height - 2 * border) / dimensions[1])

    def pixel(point):
        return (round(border + point[0] * zoom), round(height - border - point[1] * zoom))

    def circle(x, y, radius, color, hollow=False):
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                squared = dx * dx + dy * dy
                if squared > radius * radius or (hollow and squared < (radius - 2) ** 2):
                    continue
                if 0 <= x + dx < width and 0 <= y + dy < height:
                    pixels[(y + dy) * width + x + dx] = color

    def line(start, end, color):
        x0, y0 = start
        x1, y1 = end
        length = max(1, abs(x1 - x0), abs(y1 - y0))
        for step in range(length + 1):
            x = round(x0 + (x1 - x0) * step / length)
            y = round(y0 + (y1 - y0) * step / length)
            if 0 <= x < width and 0 <= y < height:
                pixels[y * width + x] = color

    for coordinate in range(0, math.floor(dimensions[0]) + 1, 5):
        line(pixel((coordinate, 0)), pixel((coordinate, dimensions[1])), 1)
    for coordinate in range(0, math.floor(dimensions[1]) + 1, 5):
        line(pixel((0, coordinate)), pixel((dimensions[0], coordinate)), 1)
    line(pixel((dimensions[0], 0)), pixel(dimensions), 1)
    line(pixel((0, dimensions[1])), pixel(dimensions), 1)

    center = pixel(collector["position_m"])
    circle(*center, round(collector["influence_radius_m"] * zoom), 7, hollow=True)
    circle(*center, round(collector["capture_radius_m"] * zoom), 2, hollow=True)
    for _, x, y, _, _, caught in frame["debris"]:
        if caught is None:
            circle(*pixel((x, y)), 3, 3)
    for _, x, y, _, _, ux, uy, _ in frame["vessels"]:
        if ux or uy:
            line(pixel((x, y)), pixel((x + 4 * ux, y + 4 * uy)), 6)
        circle(*pixel((x, y)), 4, 4)
    return pixels


def write_gif(path, frames, dimensions, collector):
    width, height = 390, 265
    with path.open("wb") as output:
        output.write(b"GIF89a")
        output.write(struct.pack("<HHBBB", width, height, 247, 0, 0))
        output.write(bytes(component for color in PALETTE for component in color) + bytes((256 - len(PALETTE)) * 3))
        output.write(b"\x21\xff\x0bNETSCAPE2.0\x03\x01\x00\x00\x00")
        for index, frame in enumerate(frames):
            delay = 125 if index == len(frames) - 1 else 12
            output.write(b"\x21\xf9\x04\x04" + struct.pack("<H", delay) + b"\x00\x00")
            output.write(b"\x2c" + struct.pack("<HHHHB", 0, 0, width, height, 0) + b"\x08")
            data = gif_lzw(draw_frame(frame, dimensions, collector, width, height))
            for start in range(0, len(data), 255):
                block = data[start:start + 255]
                output.write(bytes([len(block)]) + block)
            output.write(b"\x00")
        output.write(b"\x3b")
