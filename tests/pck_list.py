#!/usr/bin/env python3
"""Lists the files in a Godot 4 .pck (format versions 2 and 3). usage: pck_list.py <file.pck>"""
import struct, sys


def list_pck(path):
    with open(path, "rb") as f:
        data = f.read()
    assert data[:4] == b"GDPC", "not a pck"
    version, major, minor, patch, flags, file_base = struct.unpack_from("<IIIIIQ", data, 4)
    off = 4 + 4 * 5 + 8
    if version >= 3:
        (dir_offset,) = struct.unpack_from("<Q", data, off)
        off = dir_offset
    else:
        off += 16 * 4
    (count,) = struct.unpack_from("<I", data, off)
    off += 4
    names = []
    for _ in range(count):
        (n,) = struct.unpack_from("<I", data, off)
        off += 4
        names.append(data[off:off + n].rstrip(b"\0").decode())
        off += n + 8 + 8 + 16 + 4
    return names


if __name__ == "__main__":
    for n in list_pck(sys.argv[1]):
        print(n)
