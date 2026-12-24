"""Laptop / Jetson: host detection, the platforms.<name> overlay and its precedence, and nothing in the code that a Jetson's
Python 3.10 cannot run.   python -m unittest tests.test_hostinfo -v"""
import ast
import os
import re
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy import hostinfo  # noqa: E402
from autonomy.config import load_config, user_config_dir  # noqa: E402


def py_files():
    for root, dirs, files in os.walk(ROOT):
        dirs[:] = [d for d in dirs if d not in ("__pycache__", ".git", "recordings", "logs", "data", "models", "worlds", "build", "install") and not d.startswith(".venv")]   # colcon build / install: generated, symlinks to the sources
        for f in files:
            if f.endswith(".py"):
                yield os.path.join(root, f)


class HostTests(unittest.TestCase):
    def test_info_never_raises_and_names_this_computer(self):
        d = hostinfo.info()
        self.assertIn(d["name"], ("windows", "linux", "jetson", "mac"))
        self.assertTrue(d["cpus"])

    def test_no_python_newer_than_3_10_in_the_code(self):
        """JetPack 6 ships Python 3.10. Grammar newer than 3.10 is caught by ast feature_version; an f-string that reuses its own
        quote inside {} (allowed only from 3.12) is not, so the tokens are checked for that (needs a 3.12+ tokenizer)."""
        bad = []
        newer = re.compile(r"\b(tomllib|StrEnum|TaskGroup|ExceptionGroup|datetime\.UTC|itertools\.batched)\b")
        for p in py_files():
            src = open(p, encoding="utf-8").read()
            rel = os.path.relpath(p, ROOT)
            try:
                ast.parse(src, p, feature_version=(3, 10))
            except SyntaxError as e:
                bad.append(f"{rel}:{e.lineno} {e.msg}")
            for i, line in enumerate(src.splitlines(), 1):
                if newer.search(line.split("#", 1)[0]) and not p.endswith("test_hostinfo.py"):
                    bad.append(f"{rel}:{i}: {line.strip()[:100]}")
            bad += fstring_quote_reuse(src, rel)
        self.assertEqual(bad, [])


def fstring_quote_reuse(src, rel):
    import io
    import tokenize
    if not hasattr(tokenize, "FSTRING_START"):                    # Python < 3.12 parses such f-strings as errors anyway
        return []
    out, stack = [], []
    for tok in tokenize.generate_tokens(io.StringIO(src).readline):
        if tok.type == tokenize.FSTRING_START:
            q = tok.string.lstrip("rRfFbBuU")[:3]
            q = q if q in ('"""', "'''") else q[:1]
            if any(len(o) == 1 and o == q[:1] for o in stack):
                out.append(f"{rel}:{tok.start[0]}: nested f-string reuses the quote {q}")
            stack.append(q)
        elif tok.type == tokenize.FSTRING_END and stack:
            stack.pop()
        elif tok.type == tokenize.STRING and stack:
            q = tok.string.lstrip("rRbBuU")[:1]
            if any(len(o) == 1 and o == q for o in stack):
                out.append(f"{rel}:{tok.start[0]}: string inside an f-string reuses the quote {q} (Python 3.12+ only)")
    return out


class OverlayTests(IsolatedTest):
    def test_jetson_settings_apply_on_the_hardware_profile_only(self):
        cfg = load_config(profile="hardware", stage=1, overrides={"platform": {"force": "jetson"}})
        self.assertEqual(cfg["platform"]["host"], "jetson")
        self.assertEqual(cfg["yolo"]["engine"], "tensorrt")
        self.assertEqual(cfg["camera"]["backend"], "v4l2")
        w = load_config(profile="webots", stage=1, overrides={"platform": {"force": "jetson"}})
        self.assertNotEqual(w["yolo"].get("engine"), "tensorrt")
        self.assertNotIn("platforms", cfg)

    def test_the_users_dashboard_settings_still_win(self):
        with open(os.path.join(user_config_dir(), "user_overrides.yaml"), "w") as f:
            f.write("hardware:\n  platform: {force: jetson}\n  yolo: {imgsz: 512}\n")
        cfg = load_config(profile="hardware", stage=1)
        self.assertEqual(cfg["platform"]["host"], "jetson")
        self.assertEqual(cfg["yolo"]["imgsz"], 512)                   # the user's value, not the Jetson default 416
        self.assertEqual(cfg["yolo"]["engine"], "tensorrt")

    def test_auto_off_ignores_the_platforms(self):
        cfg = load_config(profile="hardware", stage=1, overrides={"platform": {"force": "jetson", "auto": False}})
        self.assertEqual(cfg["yolo"]["engine"], "off")


if __name__ == "__main__":
    unittest.main()
