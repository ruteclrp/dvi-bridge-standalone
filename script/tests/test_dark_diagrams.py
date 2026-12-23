import importlib.util
import unittest
from pathlib import Path


SPEC = importlib.util.spec_from_file_location(
    "dark_diagrams", Path(__file__).resolve().parents[1] / "build-dark-diagrams.py",
)
dark_diagrams = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(dark_diagrams)


class DarkDiagramTests(unittest.TestCase):
    def test_global_and_local_palettes_change_without_touching_animation_data(self):
        header = b"GIF89a\x01\x00\x01\x00\x80\x00\x00"
        neutral = bytes([255, 255, 255, 0, 0, 0])
        converted = bytes([30, 30, 30, 220, 220, 220])
        loop = b"\x21\xff\x0bNETSCAPE2.0\x03\x01\x00\x00\x00"
        control = b"\x21\xf9\x04\x09\x14\x00\x01\x00"
        image = b"\x2c\x00\x00\x00\x00\x01\x00\x01\x00"
        pixels = b"\x02\x02\x44\x01\x00"
        colours = bytes([244, 0, 0, 0, 169, 231])
        shading = bytes([255, 225, 225, 251, 167, 167]) + neutral
        dark_shading = bytes([56, 26, 26, 104, 20, 20]) + converted
        original = (header + neutral + loop + control + image + b"\x00" + pixels
                    + control + image + b"\x82" + neutral + colours + shading + pixels + b"\x3b")
        expected = (header + converted + loop + control + image + b"\x00" + pixels
                    + control + image + b"\x82" + converted + colours + dark_shading + pixels + b"\x3b")
        self.assertEqual(dark_diagrams.recolour_gif(original), expected)

    def test_rejects_malformed_gifs(self):
        for content in [b"not a GIF", b"GIF89a" + bytes(7), b"GIF89a" + bytes(4) + b"\x80\x00\x00"]:
            with self.subTest(content=content), self.assertRaises(ValueError):
                dark_diagrams.recolour_gif(content)

    def test_committed_dark_tiles_match_all_originals(self):
        source = dark_diagrams.ROOT / "src/dvi-card/dvi/diagram"
        destination = source.with_name("diagram-dark")
        originals = {path.relative_to(source) for path in source.rglob("*.gif")}
        generated = {path.relative_to(destination) for path in destination.rglob("*.gif")}
        self.assertEqual(generated, originals)
        for path in originals:
            with self.subTest(path=path):
                self.assertEqual(
                    (destination / path).read_bytes(),
                    dark_diagrams.recolour_gif((source / path).read_bytes()),
                )
