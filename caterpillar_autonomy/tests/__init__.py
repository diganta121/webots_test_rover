"""Test package. Keeps every test away from your real settings and saved data:
config/user_overrides.yaml and data/ are replaced by throw-away folders for the test run."""
import os
import tempfile
import unittest

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="cat_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="cat_data_"))
os.environ.setdefault("CATERPILLAR_REC_DIR", tempfile.mkdtemp(prefix="cat_rec_"))


def reset_config_dir():
    """Settings saved by one test (dashboard sliders, flips) must not leak into the next one."""
    os.environ["CATERPILLAR_CONFIG_DIR"] = tempfile.mkdtemp(prefix="cat_cfg_")


class IsolatedTest(unittest.TestCase):
    def setUp(self):
        reset_config_dir()

    def tearDown(self):
        reset_config_dir()
