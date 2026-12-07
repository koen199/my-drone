"""
Loads params.toml, the single source of every tunable constant, and generates the C header
the flight software is compiled with.

Every table except [sim.*] goes into the header; PARAMS_HASH there identifies the values, so
the simulator can refuse a DLL built from a different params.toml.

Standard library only: CMake runs this as a script to regenerate the header.

    python simulator/params.py --header control_system/modules/Inc/params.h
    python simulator/params.py --check     # exit 1 if the committed header is stale
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
import tomllib
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PARAMS_PATH = REPO_ROOT / "params.toml"
DEFAULT_HEADER_PATH = REPO_ROOT / "control_system" / "modules" / "Inc" / "params.h"

SIM_TABLE = "sim"   # Python only: not in the header, not in the hash

_IDENTIFIER = re.compile(r"^[a-z][a-z0-9_]*$")


def load_params(path: str | Path = DEFAULT_PARAMS_PATH) -> dict[str, Any]:
    with open(path, "rb") as f:
        return tomllib.load(f)


def flight_software_tables(params: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """The tables compiled into the flight software: everything except [sim.*]."""
    return {name: table for name, table in params.items() if name != SIM_TABLE}


def params_hash(params: dict[str, Any]) -> str:
    """Identifies the flight software values: 16 hex digits of a SHA-256."""
    canonical = json.dumps(flight_software_tables(params), sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canonical.encode()).hexdigest()[:16]


def plant(params: dict[str, Any]) -> dict[str, Any]:
    """The simulated airframe: [vehicle] with the [sim.plant] overrides applied."""
    overrides = params.get(SIM_TABLE, {}).get("plant", {})
    unknown = set(overrides) - set(params["vehicle"])
    if unknown:
        raise KeyError(f"[sim.plant] keys not in [vehicle]: {sorted(unknown)}")
    return {**params["vehicle"], **overrides}


def _c_float(x: float) -> str:
    if not math.isfinite(x):
        raise ValueError(f"not a finite float: {x}")
    text = f"{repr(float(x))}f"
    return f"({text})" if x < 0 else text


def _c_value(key: str, value: Any) -> str:
    if isinstance(value, bool):
        raise TypeError(f"{key}: booleans are not supported, use 0 / 1")
    if isinstance(value, int):
        return f"({value})" if value < 0 else str(value)
    if isinstance(value, float):
        return _c_float(value)
    if isinstance(value, list) and len(value) == 3 and all(
        isinstance(v, (int, float)) and not isinstance(v, bool) for v in value
    ):
        return "((vec3){" + ", ".join(_c_float(float(v)) for v in value) + "})"
    raise TypeError(f"{key}: only int, float and [x, y, z] can go into params.h, got {value!r}")


def render_header(params: dict[str, Any]) -> str:
    lines = [
        "//GENERATED from params.toml by simulator/params.py: do not edit, edit params.toml.",
        "//CMake regenerates it on every build where params.toml changed.",
        "#ifndef PARAMS_H",
        "#define PARAMS_H",
        "",
        "//vec3 values need vec3.h where they are used",
        f'#define PARAMS_HASH "{params_hash(params)}"',
    ]
    seen: dict[str, str] = {}
    for table_name, table in flight_software_tables(params).items():
        if not isinstance(table, dict):
            raise TypeError(f"top-level key {table_name!r} must be a [table]")
        lines += ["", f"//[{table_name}]"]
        for key, value in table.items():
            if not _IDENTIFIER.match(key):
                raise ValueError(f"[{table_name}] {key}: use lowercase letters, digits and _")
            macro = key.upper()
            if macro in seen:
                raise ValueError(f"{macro} is defined in both [{seen[macro]}] and [{table_name}]")
            seen[macro] = table_name
            lines.append(f"#define {macro} {_c_value(f'[{table_name}] {key}', value)}")
    lines += ["", "#endif", ""]
    return "\n".join(lines)


def write_header(params_path: Path, header_path: Path) -> bool:
    """Write the header if its content changed. Returns True if written."""
    text = render_header(load_params(params_path))
    if header_path.is_file() and header_path.read_text() == text:
        return False
    header_path.write_text(text, newline="\n")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate params.h from params.toml")
    parser.add_argument("--params", type=Path, default=DEFAULT_PARAMS_PATH)
    parser.add_argument("--header", type=Path, default=DEFAULT_HEADER_PATH)
    parser.add_argument("--check", action="store_true", help="exit 1 if the header is stale, write nothing")
    args = parser.parse_args()

    if args.check:
        expected = render_header(load_params(args.params))
        if not args.header.is_file() or args.header.read_text() != expected:
            print(f"{args.header} is stale: run python simulator/params.py", file=sys.stderr)
            return 1
        return 0

    if write_header(args.params, args.header):
        print(f"generated {args.header}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
