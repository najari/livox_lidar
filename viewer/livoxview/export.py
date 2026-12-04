"""Binary PCD / PLY export of the visible point cloud (metres + reflectivity), and readers for tests."""
from __future__ import annotations

import numpy as np

_REC = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "u1")])


def _records(xyz: np.ndarray, refl: np.ndarray) -> np.ndarray:
    rec = np.empty(len(xyz), _REC)
    rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec["intensity"] = refl
    return rec


def write_pcd(path: str, xyz: np.ndarray, refl: np.ndarray) -> int:
    n = len(xyz)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 1\nTYPE F F F U\nCOUNT 1 1 1 1\n"
        f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n"
    )
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(_records(xyz, refl).tobytes())
    return n


def write_ply(path: str, xyz: np.ndarray, refl: np.ndarray) -> int:
    n = len(xyz)
    header = (
        "ply\nformat binary_little_endian 1.0\ncomment livoxview export, units: metres\n"
        f"element vertex {n}\nproperty float x\nproperty float y\nproperty float z\n"
        "property uchar intensity\nend_header\n"
    )
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(_records(xyz, refl).tobytes())
    return n


def _read_after(path: str, marker: bytes) -> tuple[bytes, bytes]:
    with open(path, "rb") as f:
        data = f.read()
    i = data.index(marker) + len(marker)
    return data[:i], data[i:]


def read_pcd(path: str) -> tuple[np.ndarray, np.ndarray]:
    _, body = _read_after(path, b"DATA binary\n")
    rec = np.frombuffer(body, _REC)
    return np.stack([rec["x"], rec["y"], rec["z"]], 1), rec["intensity"].copy()


def read_ply(path: str) -> tuple[np.ndarray, np.ndarray]:
    _, body = _read_after(path, b"end_header\n")
    rec = np.frombuffer(body, _REC)
    return np.stack([rec["x"], rec["y"], rec["z"]], 1), rec["intensity"].copy()


def export(path: str, xyz: np.ndarray, refl: np.ndarray) -> int:
    if path.lower().endswith(".ply"):
        return write_ply(path, xyz, refl)
    return write_pcd(path, xyz, refl)
