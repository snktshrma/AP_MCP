#!/usr/bin/env python3
"""Packs an ap_mcp executable into a Claude Desktop bundle (.mcpb).

Usage: mcpb/pack.py
       mcpb/pack.py <executable> <win32|darwin|linux> <output.mcpb>

With no arguments it packs target/release/ap_mcp for this platform into
target/ap_mcp-<platform>.mcpb, so `cargo build --release` then `mcpb/pack.py`
is all it takes. A bundle is a zip of manifest.json and the executable, so it
only runs on the platform the executable was built for.
"""

import json
import pathlib
import sys
import zipfile

PLATFORMS = ("win32", "darwin", "linux")
EXECUTABLE_MODE = 0o100755 << 16
PLAIN_MODE = 0o100644 << 16


def cargo_version(root: pathlib.Path) -> str:
    for line in (root / "Cargo.toml").read_text(encoding="utf-8").splitlines():
        if line.startswith("version = "):
            return line.split('"')[1]
    raise SystemExit("no version in Cargo.toml")


def add(bundle: zipfile.ZipFile, name: str, mode: int, content: bytes) -> None:
    entry = zipfile.ZipInfo(name)
    entry.external_attr = mode
    entry.compress_type = zipfile.ZIP_DEFLATED
    bundle.writestr(entry, content)


def main() -> None:
    here = pathlib.Path(__file__).resolve().parent
    target = here.parent / "target"
    if len(sys.argv) == 1 and sys.platform in PLATFORMS:
        platform = sys.platform
        name = "ap_mcp.exe" if platform == "win32" else "ap_mcp"
        executable = target / "release" / name
        output = target / f"ap_mcp-{platform}.mcpb"
    elif len(sys.argv) == 4 and sys.argv[2] in PLATFORMS:
        executable = pathlib.Path(sys.argv[1])
        platform = sys.argv[2]
        output = pathlib.Path(sys.argv[3])
    else:
        raise SystemExit(__doc__)
    if not executable.is_file():
        raise SystemExit(f"{executable} does not exist; run `cargo build --release` first")

    entry_point = "server/ap_mcp.exe" if platform == "win32" else "server/ap_mcp"
    manifest = json.loads((here / "manifest.json").read_text(encoding="utf-8"))
    manifest["version"] = cargo_version(here.parent)
    manifest["compatibility"]["platforms"] = [platform]
    manifest["server"]["entry_point"] = entry_point

    with zipfile.ZipFile(output, "w") as bundle:
        text = json.dumps(manifest, indent=2) + "\n"
        add(bundle, "manifest.json", PLAIN_MODE, text.encode())
        add(bundle, entry_point, EXECUTABLE_MODE, executable.read_bytes())
    print(f"wrote {output} for {platform}", file=sys.stderr)


if __name__ == "__main__":
    main()
