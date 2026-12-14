"""独立 Zstd 帧。直接使用 Ubuntu 的 libzstd，避免依赖特定 h5py 插件。"""
import ctypes as c
import numpy as np

_lib = c.CDLL("libzstd.so.1")
for name, types in {
    "compressBound": [c.c_size_t],
    "compress": [c.c_void_p, c.c_size_t, c.c_void_p, c.c_size_t, c.c_int],
    "decompress": [c.c_void_p, c.c_size_t, c.c_void_p, c.c_size_t],
    "isError": [c.c_size_t],
}.items():
    fn = getattr(_lib, "ZSTD_" + name)
    fn.argtypes = types
    fn.restype = c.c_uint if name == "isError" else c.c_size_t


def encode(rgb):
    a = np.ascontiguousarray(rgb)
    if a.dtype != np.uint8 or a.ndim != 3 or a.shape[2] != 3:
        raise ValueError("V2 需要 RGB8")
    out = np.empty(_lib.ZSTD_compressBound(a.nbytes), np.uint8)
    size = _lib.ZSTD_compress(out.ctypes.data, out.size, a.ctypes.data, a.nbytes, 1)
    if _lib.ZSTD_isError(size):
        raise IOError("Zstd 编码失败")
    return out[:size]


def decode(group, index):
    if not 0 <= index < len(group["offsets"]) - 1:
        raise IndexError("缺失或越界的相机索引")
    lo, hi = group["offsets"][index:index+2]
    src = group["bytes"][lo:hi]
    rgb = np.empty(tuple(group.attrs["shape"]), np.uint8)
    size = _lib.ZSTD_decompress(rgb.ctypes.data, rgb.size, src.ctypes.data, src.size)
    if size != rgb.size or _lib.ZSTD_isError(size):
        raise IOError("Zstd 帧损坏")
    return rgb
