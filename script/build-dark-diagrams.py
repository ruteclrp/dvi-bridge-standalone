#!/usr/bin/env python3
"""Recolour neutral GIF palette entries without re-encoding animations."""

from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def dark_colour(red: int, green: int, blue: int) -> tuple:
    if max(red, green, blue) - min(red, green, blue) > 24:
        # Replace white mixed into coloured shading with the charcoal canvas.
        white = min(red, green, blue)
        return tuple(round(channel - white * 225 / 255) for channel in (red, green, blue))
    grey = round(220 - (red + green + blue) / 3 * 190 / 255)
    return grey, grey, grey


def recolour_gif(source: bytes) -> bytes:
    if source[:6] not in (b"GIF87a", b"GIF89a") or len(source) < 13:
        raise ValueError("Invalid GIF header")
    result = bytearray(source)

    def palette(offset: int, packed: int) -> int:
        size = 3 * (2 ** ((packed & 7) + 1))
        if offset + size > len(source):
            raise ValueError("Truncated GIF palette")
        for index in range(offset, offset + size, 3):
            result[index:index + 3] = bytes(dark_colour(*source[index:index + 3]))
        return offset + size

    def subblocks(offset: int) -> int:
        while offset < len(source):
            size = source[offset]
            offset += size + 1
            if offset > len(source):
                raise ValueError("Truncated GIF subblock")
            if size == 0:
                return offset
        raise ValueError("Missing GIF subblock terminator")

    offset = palette(13, source[10]) if source[10] & 0x80 else 13
    while offset < len(source):
        marker = source[offset]
        if marker == 0x3B:
            return bytes(result)
        if marker == 0x21:
            offset = subblocks(offset + 2)
        elif marker == 0x2C:
            if offset + 10 >= len(source):
                raise ValueError("Truncated GIF image descriptor")
            packed = source[offset + 9]
            offset += 10
            if packed & 0x80:
                offset = palette(offset, packed)
            offset = subblocks(offset + 1)
        else:
            raise ValueError(f"Unexpected GIF block at byte {offset}")
    raise ValueError("Missing GIF trailer")


def build() -> None:
    source = ROOT / "src/dvi-card/dvi/diagram"
    destination = source.with_name("diagram-dark")
    for path in sorted(source.rglob("*.gif")):
        output = destination / path.relative_to(source)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_bytes(recolour_gif(path.read_bytes()))


if __name__ == "__main__":
    build()
