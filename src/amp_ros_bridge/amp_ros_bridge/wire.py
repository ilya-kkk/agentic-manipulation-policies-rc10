"""TLF1 frames, the same layout as Apple AMP's robolab_harness.tlf.

Copied so the ROS bridge (Python 3.12) can answer the SDK without importing the
AMP package, which declares Python 3.11. The byte layout is unchanged.
"""
import json
import struct

import numpy as np

MAGIC = b"TLF1"
_PREFIX = struct.Struct("<4sI")


def encode(header, blobs=None):
    meta, parts, offset = {}, [], 0
    for name, blob in (blobs or {}).items():
        arr = np.ascontiguousarray(blob)
        arr = arr.astype(arr.dtype.newbyteorder("<"))
        data = arr.tobytes()
        meta[name] = {"offset": offset, "length": len(data), "encoding": "raw",
                      "dtype": arr.dtype.name, "shape": list(arr.shape)}
        parts.append(data)
        offset += len(data)
    head = json.dumps({**header, "blobs": meta}, separators=(",", ":")).encode()
    return b"".join([_PREFIX.pack(MAGIC, len(head)), head, *parts])
