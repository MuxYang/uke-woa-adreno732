"""Compile selected kernel routines with host-side hardware and event models."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

SRC = Path(__file__).resolve().parents[1] / "src"


def routine(source: str, signature: str) -> str:
    definition = re.search("^" + re.escape(signature) + r"[^;{}]*\)\s*\{", source, re.MULTILINE)
    if definition is None:
        raise ValueError(f"Missing definition of {signature}")
    start = definition.start()
    end = source.index("\n}", start)
    return source[start:end + 2] + "\n"


def run_host_test(name: str, code: str) -> None:
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / name
        subprocess.run([os.environ.get("CC", "clang"), "-I", str(SRC), "-std=c11", "-O1",
                        "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-fno-sanitize-recover=all", "-x", "c", "-", "-o", exe],
                       text=True, input=code, check=True)
        subprocess.run([exe], check=True)
