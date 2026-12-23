import importlib.util
import subprocess
import tempfile
import unittest
from pathlib import Path


SPEC = importlib.util.spec_from_file_location(
    "prepare_release", Path(__file__).resolve().parents[1] / "prepare-release.py",
)
release = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(release)


class PrepareReleaseTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.origin = self.directory / "origin.git"
        self.root = self.directory / "checkout"
        self.command("init", "--bare", "--initial-branch=main", str(self.origin))
        self.command("clone", str(self.origin), str(self.root))
        self.configure(self.root)
        source = self.root / "src/dvi-card"
        (source / "dvi/diagram/LV").mkdir(parents=True)
        (source / "dvi-heatpump-card.js").write_text('import "./dvi/diagram.js";\n')
        (source / "dvi/diagram.js").write_text('export const artwork = "diagram/LV/A1-0.gif";\n')
        (source / "dvi/heatpump-card.css").write_text(".alarm-overlay { opacity: 0; }\n")
        (source / "dvi/diagram/LV/A1-0.gif").write_bytes(b"test diagram")
        (source / "dvi/.DS_Store").write_bytes(b"not a card asset")
        (self.root / "dist").mkdir()
        (self.root / "dist/VERSION").write_text("v7.00\n")
        (self.root / "dist/obsolete.gif").write_bytes(b"old diagram")
        self.commit(self.root, "Source updated but distribution is old")
        self.command("-C", str(self.root), "push", "-u", "origin", "main")

    def command(self, *arguments):
        return subprocess.run(
            ["git", *arguments], text=True, capture_output=True, check=True,
        ).stdout.strip()

    def configure(self, root):
        for key, value in (
            ("user.name", "Release Test"), ("user.email", "release-test@example.invalid"),
            ("commit.gpgsign", "false"), ("tag.gpgsign", "false"),
            ("core.hooksPath", str(root / ".git/no-hooks")),
        ):
            self.command("-C", str(root), "config", key, value)

    def commit(self, root, message):
        self.command("-C", str(root), "add", "--all")
        self.command("-C", str(root), "commit", "-m", message, "-m", release.COAUTHOR)

    def test_tag_contains_matching_modules_styles_and_images_before_later_branch_updates(self):
        version = "v8.0.0-beta-2"
        commit = release.prepare_release(version, self.root)
        release.check_card(version, self.root)
        self.assertEqual(self.command("--git-dir", str(self.origin), "rev-parse", version), commit)
        self.assertEqual(self.command("--git-dir", str(self.origin), "show", f"{version}:dist/VERSION"), version)
        for name in ("dvi-heatpump-card.js", "dvi/diagram.js", "dvi/heatpump-card.css",
                     "dvi/diagram/LV/A1-0.gif"):
            self.assertEqual(
                self.command("--git-dir", str(self.origin), "show", f"{version}:dist/{name}"),
                (self.root / "src/dvi-card" / name).read_text().strip(),
            )
        self.assertFalse((self.root / "dist/obsolete.gif").exists())
        self.assertFalse((self.root / "dist/dvi/.DS_Store").exists())
        (self.root / "package-list.txt").write_text("Later package commit\n")
        self.commit(self.root, "Store Raspberry Pi packages after tagging")
        self.command("-C", str(self.root), "push", "origin", "main")
        self.assertNotEqual(self.command("--git-dir", str(self.origin), "rev-parse", "main"), commit)
        self.assertEqual(self.command("--git-dir", str(self.origin), "rev-parse", version), commit)

    def test_stale_assets_and_reused_versions_are_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "Tagged Marketplace assets"):
            release.check_card("v8.0.0-beta-2", self.root)
        release.prepare_release("v8.0.0-beta-2", self.root)
        before = self.command("-C", str(self.root), "rev-parse", "HEAD")
        with self.assertRaisesRegex(ValueError, "already exists"):
            release.prepare_release("v8.0.0-beta-2", self.root)
        self.assertEqual(self.command("-C", str(self.root), "rev-parse", "HEAD"), before)
        (self.root / "dist/dvi/heatpump-card.css").unlink()
        with self.assertRaisesRegex(RuntimeError, "heatpump-card.css"):
            release.check_card("v8.0.0-beta-2", self.root)

    def test_rejected_branch_push_does_not_publish_a_tag(self):
        concurrent = self.directory / "concurrent"
        self.command("clone", str(self.origin), str(concurrent))
        self.configure(concurrent)
        (concurrent / "other-change.txt").write_text("Concurrent update\n")
        self.commit(concurrent, "Another branch update during the build")
        self.command("-C", str(concurrent), "push", "origin", "main")
        current_main = self.command("--git-dir", str(self.origin), "rev-parse", "main")
        with self.assertRaises(subprocess.CalledProcessError):
            release.prepare_release("v8.0.0-beta-2", self.root)
        self.assertEqual(
            self.command("--git-dir", str(self.origin), "tag", "--list", "v8.0.0-beta-2"), "",
        )
        self.assertEqual(self.command("--git-dir", str(self.origin), "rev-parse", "main"), current_main)


if __name__ == "__main__":
    unittest.main()
