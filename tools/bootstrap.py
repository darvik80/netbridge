"""Fetch the pinned build toolchains into .toolchains and generate env scripts.

The download order for every tool is: a mirror (NETBRIDGE_MIRROR, a base URL),
then the local cache, then the upstream release. Every archive must match the
SHA-256 recorded in toolchains.json; a mismatching cache entry is re-fetched.

CLI:
  python tools/bootstrap.py                 # arm-none-eabi + openocd
  python tools/bootstrap.py --only openocd
  python tools/bootstrap.py --bundle        # pack the verified archives
  python tools/bootstrap.py --offline       # cache only (CI / air-gapped)
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import sys
import tarfile
import urllib.request
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
MANIFEST = HERE / "toolchains.json"


def log(msg: str) -> None:
    print(msg, flush=True)


def platform_key() -> str:
    if sys.platform.startswith("win"):
        return "win32"
    if sys.platform.startswith("linux"):
        return "linux"
    raise SystemExit(f"unsupported platform: {sys.platform}")


def load_manifest() -> dict:
    with open(MANIFEST, encoding="utf-8") as f:
        return json.load(f)


def sha256_of(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def download(url: str, dest: Path) -> None:
    log(f"  fetching {url}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".part")
    with urllib.request.urlopen(url, timeout=60) as r, open(tmp, "wb") as f:
        shutil.copyfileobj(r, f)
    tmp.replace(dest)


def obtain_archive(entry: dict, cache: Path, offline: bool) -> Path:
    name = entry["url"].rsplit("/", 1)[-1]
    dest = cache / name
    want = entry["sha256"].lower()

    def good(p: Path) -> bool:
        return p.is_file() and sha256_of(p) == want

    if good(dest):
        log(f"  cached {name}")
        return dest

    if offline:
        raise SystemExit(f"offline: {name} is not in {cache}")

    mirror = os.environ.get("NETBRIDGE_MIRROR")
    sources = []
    if mirror:
        sources.append(mirror.rstrip("/") + "/" + name)
    sources.append(entry["url"])
    for url in sources:
        download(url, dest)
        if good(dest):
            return dest
        log(f"  checksum mismatch from {url}, discarding")
        dest.unlink()
    raise SystemExit(f"could not fetch a verified {name}")


def _safe_members(names, root: Path):
    root = root.resolve()
    for n in names:
        p = (root / n).resolve()
        if root != p and root not in p.parents:
            raise SystemExit(f"archive escapes the target directory: {n}")


def extract(archive: Path, entry: dict, tool_dir: Path) -> None:
    staging = tool_dir.with_name(tool_dir.name + ".staging")
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir(parents=True)

    if entry["archive"] == "zip":
        with zipfile.ZipFile(archive) as z:
            _safe_members(z.namelist(), staging)
            z.extractall(staging)
    else:
        with tarfile.open(archive, "r:gz") as t:
            _safe_members(t.getnames(), staging)
            t.extractall(staging)

    roots = [p for p in staging.iterdir() if p.is_dir()]
    if len(roots) != 1:
        raise SystemExit(f"{archive.name}: expected one top-level directory")
    if tool_dir.exists():
        shutil.rmtree(tool_dir)
    roots[0].replace(tool_dir)
    shutil.rmtree(staging)


def tool_bin(tool_dir: Path) -> Path | None:
    for sub in ("bin", "bin/bin"):
        cand = tool_dir / sub
        if cand.is_dir():
            return cand
    return None


def ensure_tools(only: list[str] | None = None, offline: bool = False,
                 force: bool = False) -> dict[str, Path]:
    man = load_manifest()
    plat = platform_key()
    root = REPO / man.get("cache_dir", ".toolchains")
    cache = root / "downloads"
    cache.mkdir(parents=True, exist_ok=True)

    installed: dict[str, Path] = {}
    for name, tool in man["tools"].items():
        if only and name not in only:
            continue
        if plat not in tool["platforms"]:
            log(f"{name}: no {plat} build in the manifest, skipped")
            continue
        tool_dir = root / plat / name
        marker = tool_dir / ".netbridge-version"
        if not force and marker.is_file() and marker.read_text().strip() == tool["version"]:
            log(f"{name} {tool['version']}: present ({plat})")
        else:
            log(f"{name} {tool['version']}: installing for {plat}")
            archive = obtain_archive(tool["platforms"][plat], cache, offline)
            extract(archive, tool["platforms"][plat], tool_dir)
            marker.write_text(tool["version"] + "\n")
        if tool_bin(tool_dir) is None:
            raise SystemExit(f"{name}: archive has no bin/ directory")
        installed[name] = tool_dir
    write_env(man, root, plat)
    return installed


def write_env(man: dict, root: Path, plat: str) -> None:
    script = "env.ps1" if plat == "win32" else "env.sh"
    lines = ["# Generated by tools/bootstrap.py; run it to use the pinned tools."]
    path_entries = []
    for name, tool in man["tools"].items():
        d = root / plat / name
        if not d.is_dir():
            continue
        home = d.as_posix() if plat != "win32" else str(d)
        if plat == "win32":
            lines.append(f'$env:{tool["home_var"]} = "{home}"')
        else:
            lines.append(f'export {tool["home_var"]}="{home}"')
        path_entries.append(d / "bin")
    if path_entries:
        parts = [str(p) if plat == "win32" else p.as_posix() for p in path_entries]
        joined = (";" if plat == "win32" else ":").join(parts)
        if plat == "win32":
            lines.append(f'$env:PATH = "{joined};$env:PATH"')
        else:
            lines.append(f'export PATH="{joined}:$PATH"')
    (root / script).write_text("\n".join(lines) + "\n", encoding="utf-8")


def report_external(man: dict) -> None:
    for name, ext in man.get("external", {}).items():
        found = [f"{v} set" for v in ext.get("env", []) if os.environ.get(v)]
        for raw in ext.get("detect", []):
            p = Path(os.path.expandvars(raw)).expanduser()
            if p.exists():
                found.append(str(p))
        found = list(dict.fromkeys(found))
        if found:
            log(f"{name} {ext['version']}: {', '.join(found)}")
        else:
            log(f"{name} {ext['version']}: not detected - {ext['hint']}")


def bundle(man: dict, only: list[str] | None = None) -> Path:
    plat = platform_key()
    cache = REPO / man.get("cache_dir", ".toolchains") / "downloads"
    dist = HERE / "dist"
    dist.mkdir(parents=True, exist_ok=True)
    with open(MANIFEST, "rb") as f:
        tag = hashlib.sha256(f.read()).hexdigest()[:12]
    out = dist / f"netbridge-toolchains-{tag}.zip"
    with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED) as z:
        z.write(MANIFEST, "toolchains.json")
        for name, tool in man["tools"].items():
            if only and name not in only:
                continue
            entry = tool["platforms"].get(plat)
            if not entry:
                continue
            archive = cache / entry["url"].rsplit("/", 1)[-1]
            if not archive.is_file() or sha256_of(archive) != entry["sha256"]:
                raise SystemExit(f"bundle: {archive.name} is missing or unverified")
            z.write(archive, archive.name)
    log(f"bundle: {out}")
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--only", help="comma-separated tool names")
    ap.add_argument("--offline", action="store_true", help="use the cache only")
    ap.add_argument("--force", action="store_true", help="reinstall even if present")
    ap.add_argument("--bundle", action="store_true",
                    help="pack the verified archives for this platform")
    args = ap.parse_args()
    man = load_manifest()
    only = args.only.split(",") if args.only else None
    ensure_tools(only, args.offline, args.force)
    report_external(man)
    if args.bundle:
        bundle(man, only)
    return 0


if __name__ == "__main__":
    sys.exit(main())
