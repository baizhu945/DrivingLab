"""Deadline-limited reads from subprocess pipes on POSIX and Windows."""
import os
import selectors
import sys
import time

if sys.platform == "win32":
    import ctypes
    from ctypes import wintypes
    import msvcrt

    _peek_pipe = ctypes.WinDLL("kernel32", use_last_error=True).PeekNamedPipe
    _peek_pipe.argtypes = (wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD,
                           wintypes.LPDWORD, wintypes.LPDWORD, wintypes.LPDWORD)
    _peek_pipe.restype = wintypes.BOOL


def read_pipe(stream, size, deadline):
    fd = stream.fileno()
    if sys.platform == "win32":
        handle = msvcrt.get_osfhandle(fd)
        available = wintypes.DWORD()
        while time.monotonic() < deadline:
            if not _peek_pipe(handle, None, 0, None, ctypes.byref(available), None):
                error = ctypes.get_last_error()
                if error in (109, 233):  # Broken or disconnected pipe.
                    return b""
                raise ctypes.WinError(error)
            if available.value:
                return os.read(fd, min(size, available.value))
            time.sleep(.001)
    else:
        remaining = deadline - time.monotonic()
        if remaining > 0:
            with selectors.DefaultSelector() as selector:
                selector.register(fd, selectors.EVENT_READ)
                if selector.select(remaining):
                    return os.read(fd, size)
    raise TimeoutError("Pipe read timed out")
