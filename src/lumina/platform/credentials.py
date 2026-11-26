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


def _dpapi(data: bytes, operation: str) -> bytes:
    if os.name != "nt":
        raise RuntimeError("The local credential store requires Windows DPAPI")
    if not data or len(data) > 65536:
        raise ValueError("Invalid DPAPI credential size")

    class Blob(ctypes.Structure):
        _fields_ = [("length", wintypes.DWORD), ("data", ctypes.POINTER(ctypes.c_ubyte))]

    buffer = ctypes.create_string_buffer(data)
    source = Blob(len(data), ctypes.cast(buffer, ctypes.POINTER(ctypes.c_ubyte)))
    destination = Blob()
    transform = getattr(ctypes.WinDLL("crypt32", use_last_error=True), operation)
    transform.argtypes = [ctypes.POINTER(Blob), ctypes.c_void_p, ctypes.c_void_p,
                          ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(Blob)]
    transform.restype = wintypes.BOOL
    free = ctypes.WinDLL("kernel32", use_last_error=True).LocalFree
    free.argtypes = [ctypes.c_void_p]
    free.restype = ctypes.c_void_p
    try:
        if not transform(ctypes.byref(source), None, None, None, None, 1, ctypes.byref(destination)):
            raise RuntimeError("Windows DPAPI 无法处理当前 Windows 用户的凭据")
        return ctypes.string_at(destination.data, destination.length)
    finally:
        ctypes.memset(buffer, 0, len(data))
        if destination.data:
            ctypes.memset(destination.data, 0, destination.length)
            free(destination.data)


def encrypt_secure_string(password: str) -> str:
    return _dpapi(password.encode("utf-16-le"), "CryptProtectData").hex()


def decrypt_secure_string(ciphertext: str) -> str:
    try:
        raw = bytes.fromhex(ciphertext)
    except (TypeError, ValueError):
        raise ValueError("Invalid DPAPI credential format") from None
    return _dpapi(raw, "CryptUnprotectData").decode("utf-16-le")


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
