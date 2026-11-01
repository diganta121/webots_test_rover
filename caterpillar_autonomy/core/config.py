from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]

def load_config(path=None):
    p = Path(path) if path else ROOT / 'config' / 'robot.yaml'
    with p.open('r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f) or {}
    return cfg
