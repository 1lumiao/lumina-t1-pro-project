"""Find the Tcl/Tk scripts shipped with the Windows interpreter in use."""
import os
from pathlib import Path
import sys
import tkinter as tk


def create_root():
    if sys.platform == "win32":
        base = Path(sys.base_prefix)
        for variable, folder, entry in (
                ("TCL_LIBRARY", f"tcl{tk.TclVersion}", "init.tcl"),
                ("TK_LIBRARY", f"tk{tk.TkVersion}", "tk.tcl")):
            if not os.environ.get(variable):
                for libraries in (base / "tcl", base / "Library" / "lib"):
                    library = libraries / folder
                    if (library / entry).is_file():
                        os.environ[variable] = library.as_posix()
                        break
    return tk.Tk()
