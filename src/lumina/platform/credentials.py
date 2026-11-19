"""Read the user-provided Windows DPAPI credential store without logging secrets."""
from __future__ import annotations

import ctypes
from ctypes import wintypes
from dataclasses import dataclass, field
import json
import os
from pathlib import Path


@dataclass
class Login:
    username: str
    password: str = field(repr=False)


def decrypt_secure_string(ciphertext: str) -> str:
    if os.name != "nt":
        raise RuntimeError("The local credential store requires Windows DPAPI")
    try:
        raw = bytes.fromhex(ciphertext)
    except (TypeError, ValueError):
        raise ValueError("Invalid DPAPI credential format") from None
    if not raw or len(raw) > 65536:
        raise ValueError("Invalid DPAPI credential size")

    class Blob(ctypes.Structure):
        _fields_ = [("length", wintypes.DWORD), ("data", ctypes.POINTER(ctypes.c_ubyte))]

    buffer = ctypes.create_string_buffer(raw)
    source = Blob(len(raw), ctypes.cast(buffer, ctypes.POINTER(ctypes.c_ubyte)))
    destination = Blob()
    unprotect = ctypes.WinDLL("crypt32", use_last_error=True).CryptUnprotectData
    unprotect.argtypes = [ctypes.POINTER(Blob), ctypes.c_void_p, ctypes.c_void_p,
                          ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(Blob)]
    unprotect.restype = wintypes.BOOL
    free = ctypes.WinDLL("kernel32", use_last_error=True).LocalFree
    free.argtypes = [ctypes.c_void_p]
    free.restype = ctypes.c_void_p
    if not unprotect(ctypes.byref(source), None, None, None, None, 1, ctypes.byref(destination)):
        raise RuntimeError("DPAPI could not decrypt credentials for this Windows user")
    try:
        return ctypes.string_at(destination.data, destination.length).decode("utf-16-le")
    finally:
        ctypes.memset(destination.data, 0, destination.length)
        free(destination.data)


def read_store(path: Path) -> dict:
    value = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if value.get("schema_version") != 1 or value.get("protection") != "Windows DPAPI CurrentUser":
        raise ValueError("Unknown credential store schema")
    if not isinstance(value.get("boards"), dict):
        raise ValueError("Credential store has no board entries")
    return value


def read_login(path: Path, board: str) -> Login:
    if board not in ("brain", "motion_control"):
        raise ValueError("Unknown board role")
    entry = read_store(path)["boards"][board]
    if entry.get("username") != "run":
        raise ValueError("Account differs from the user-provided board account")
    password = decrypt_secure_string(entry.get("password_dpapi"))
    if not password:
        raise ValueError("Credential store contains an empty password")
    return Login(entry["username"], password)
