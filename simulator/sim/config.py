"""Đọc config/robot.yaml."""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config' / 'robot.yaml'


def load(path=CONFIG):
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)
