"""Settings stored in viewer/config.json. A missing or broken file falls back to defaults."""
from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, fields

DEFAULT_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config.json")


@dataclass
class Config:
    lidar_ip: str = "192.168.1.3"
    host_ip: str = "192.168.1.5"
    window_s: float = 1.0
    color_mode: str = "reflectivity"   # reflectivity | distance | height | single
    point_size: float = 2.0
    hide_tagged: bool = False
    record_dir: str = ""
    last_open_dir: str = ""

    @classmethod
    def load(cls, path: str = DEFAULT_PATH) -> "Config":
        try:
            with open(path, encoding="utf-8") as f:
                raw = json.load(f)
        except (OSError, ValueError):
            return cls()
        if not isinstance(raw, dict):
            return cls()
        known = {f.name: f for f in fields(cls)}
        cfg = cls()
        for k, v in raw.items():
            if k in known:
                default = getattr(cfg, k)
                try:
                    setattr(cfg, k, type(default)(v))
                except (TypeError, ValueError):
                    pass
        return cfg

    def save(self, path: str = DEFAULT_PATH) -> None:
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)
