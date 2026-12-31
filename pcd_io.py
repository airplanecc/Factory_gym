"""Read the uncompressed binary XYZ fields in the supplied factory PCD."""
from pathlib import Path
import numpy as np


def read_pcd(path):
    header = {}
    with Path(path).open("rb") as stream:
        for raw in stream:
            line = raw.decode("ascii").strip().split()
            if not line or line[0].startswith("#"):
                continue
            header[line[0]] = line[1:]
            if line[0] == "DATA":
                break
        if header.get("DATA") != ["binary"]:
            raise ValueError("Expected an uncompressed binary PCD")
        fields = []
        for index, (name, size, kind, count) in enumerate(zip(
            header["FIELDS"], header["SIZE"], header["TYPE"], header["COUNT"]
        )):
            dtype = "<" + kind.lower() + size
            fields.append((f"padding_{index}" if name == "_" else name, dtype, (int(count),)))
        records = np.fromfile(stream, dtype=np.dtype(fields), count=int(header["POINTS"][0]))
    if len(records) != int(header["POINTS"][0]):
        raise ValueError("Truncated PCD payload")
    xyz = np.column_stack([records[axis][:, 0] for axis in "xyz"])
    return xyz[np.isfinite(xyz).all(axis=1)]
