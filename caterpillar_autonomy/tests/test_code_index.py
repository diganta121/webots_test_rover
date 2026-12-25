"""tools/code_index.py on a made-up small tree."""
import contextlib
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import code_index  # noqa: E402

CODE = '''class Rover:
    def drive_on(self, v, w=0.0):
        """Drive.

        More."""
        return v

def go(r):
    r.drive_on(
        1.0)
    f = r.drive_on
'''
YAML = '''terrain:          # ground
  route:
    mode: optimal   # "fastest" | optimal
    risk: {hard: 1.5, name: "a#b"}
profiles:
  hardware:
    terrain: {route: {mode: fastest}}
'''


class CodeIndexTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = self.tmp.name
        for path, text in (("a.py", CODE), ("build/b.py", CODE), ("broken.py", "def drive_on(:"), ("config/robot.yaml", YAML)):
            os.makedirs(os.path.dirname(os.path.join(self.root, path)), exist_ok=True)
            with open(os.path.join(self.root, path), "w") as fh:
                fh.write(text)

    def test_find_and_outline(self):
        self.assertEqual(list(code_index.find(self.root, ["drive"])), ["a.py:2-6  def Rover.drive_on(self, v, w=0.0)  # Drive."])
        self.assertEqual(code_index.outline(self.root, "a.py")[0], "1-6  class Rover")

    def test_callers(self):
        self.assertEqual(list(code_index.callers(self.root, "drive_on")), ["a.py:9  in go  (call)", "a.py:11  in go  (use)"])

    def test_keys(self):
        self.assertEqual(list(code_index.keys(self.root, "terrain.route.mode")),
                         ['3: terrain.route.mode = optimal  # "fastest" | optimal', "7: profiles.hardware.terrain.route.mode = fastest"])
        self.assertEqual(list(code_index.keys(self.root, "risk.name")), ['4: terrain.route.risk.name = "a#b"'])

    def test_output_is_capped(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code_index.main(["--file", "a.py", "--max", "1"], root=self.root)
        self.assertEqual(out.getvalue().splitlines()[-1], "... 2 more")


if __name__ == "__main__":
    unittest.main()
