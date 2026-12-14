"""Build helper for the netbridge repository.

  python tools/build.py bootstrap          # pinned toolchains into .toolchains
  python tools/build.py tests              # host unit tests (build + ctest)
  python tools/build.py c3                 # ESP32-C3 image, UART and SPI
  python tools/build.py bw16               # BW16 image set (WSL on Windows)
  python tools/build.py all                # bootstrap + tests + both bridges

Transports can be limited with --transport uart|spi (default: both).

--docker runs the C3 and BW16 builds in Linux containers instead of the host:
the C3 builds use the espressif/idf image, BW16 uses docker/bw16.Dockerfile
with the caller's AmebaD SDK and asdk toolchain bind-mounted.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))

import bootstrap  # noqa: E402

IS_WINDOWS = sys.platform.startswith("win")
PLAT_TAG = "win" if IS_WINDOWS else "linux"

IDF_IMAGE = os.environ.get("NETBRIDGE_IDF_IMAGE", "espressif/idf:v5.5.1")
BW16_IMAGE = os.environ.get("NETBRIDGE_BW16_IMAGE", "netbridge/bw16-build")


def run(cmd, cwd: Path | None = None, env: dict | None = None) -> None:
    printable = cmd if isinstance(cmd, str) else " ".join(cmd)
    print(f"> {printable}", flush=True)
    subprocess.run(cmd, cwd=cwd, env=env, check=True)


def docker_ready() -> None:
    if not shutil.which("docker"):
        raise SystemExit("--docker needs the Docker CLI on PATH")


def docker_mount(host: Path, guest: str, read_only: bool = False) -> list[str]:
    host = host.expanduser()
    if not host.is_dir():
        raise SystemExit(f"docker: {host} is not a directory")
    if IS_WINDOWS and not host.drive:
        raise SystemExit(
            f"docker: {host} is not on a drive Docker Desktop can mount; "
            "set AMEBA_SDK/AMEBA_TOOLCHAIN to a Windows path")
    spec = f"{host.resolve().as_posix()}:{guest}" + (":ro" if read_only else "")
    return ["-v", spec]


def docker_as_user() -> list[str]:
    # Root-owned files in a bind mount are painful on Linux hosts.
    if IS_WINDOWS:
        return []
    return ["--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp"]


def _has_export(path: Path) -> bool:
    return (path / "export.bat").is_file() or (path / "export.sh").is_file()


def find_idf() -> Path | None:
    env = os.environ.get("IDF_PATH")
    if env and _has_export(Path(env)):
        return Path(env)

    home = Path(os.environ.get("USERPROFILE") or Path.home())
    record = home / ".espressif" / "idf-env.json"
    if record.is_file():
        try:
            data = json.loads(record.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        found = []
        items = data.get("idfInstalled", [])
        if isinstance(items, dict):
            items = items.values()
        for item in items:
            if not isinstance(item, dict):
                continue
            path = item.get("path")
            if path and _has_export(Path(path)):
                found.append((str(item.get("version", "")), Path(path)))
        if found:
            found.sort(key=lambda p: (not p[0].startswith("5.5"), p[0]))
            return found[0][1]
    return None


def run_tests(jobs: int) -> None:
    build = REPO / "build" / f"host-tests-{PLAT_TAG}"
    gen = []
    compilers = []
    if IS_WINDOWS:
        cxx = shutil.which("g++")
        cc = shutil.which("gcc")
        if not cxx or not cc:
            raise SystemExit("host tests on Windows need MinGW g++/gcc on PATH")
        compilers = [f"-DCMAKE_CXX_COMPILER={cxx}", f"-DCMAKE_C_COMPILER={cc}"]
        if shutil.which("ninja"):
            gen = ["-G", "Ninja"]
        else:
            make = shutil.which("mingw32-make") or shutil.which("make")
            if not make:
                raise SystemExit("host tests need ninja or make on PATH")
            gen = ["-G", "MinGW Makefiles", f"-DCMAKE_MAKE_PROGRAM={make}"]
    elif shutil.which("ninja"):
        gen = ["-G", "Ninja"]

    cache = build / "CMakeCache.txt"
    if cache.is_file():
        wanted = gen[1] if gen and gen[0] == "-G" else ""
        current = ""
        for line in cache.read_text(errors="replace").splitlines():
            if line.startswith("CMAKE_GENERATOR:INTERNAL="):
                current = line.split("=", 1)[1]
        if wanted and current and current != wanted:
            shutil.rmtree(build)

    run(["cmake", "-S", str(REPO), "-B", str(build), *gen, *compilers,
         "-DCMAKE_BUILD_TYPE=Release"], cwd=REPO)
    run(["cmake", "--build", str(build), "-j", str(jobs)], cwd=REPO)
    run(["ctest", "--test-dir", str(build), "--output-on-failure"], cwd=REPO)


def run_c3(transport: str, jobs: int, use_docker: bool = False) -> None:
    if use_docker:
        run_c3_docker(transport)
        return
    idf = find_idf()
    if idf is None:
        raise SystemExit(
            "ESP-IDF 5.5 is required for the ESP32-C3 image: install it with "
            "the Espressif installer or set IDF_PATH")
    app = REPO / "bridges" / "esp32c3" / "app"
    build = REPO / "build" / f"c3-{transport}-{PLAT_TAG}"
    args = f'-C "{app}" -B "{build}" -DNETLINK_TRANSPORT={transport} build'
    if IS_WINDOWS:
        # export.bat refuses to run while MSYSTEM is set; a small batch file
        # also keeps the idf.py quoting away from cmd's command-line rules.
        bat = build.with_suffix(".bat")
        bat.parent.mkdir(parents=True, exist_ok=True)
        bat.write_text(
            "@echo off\r\n"
            "set MSYSTEM=\r\n"
            f'call "{idf / "export.bat"}" >nul 2>&1\r\n'
            "if errorlevel 1 exit /b 1\r\n"
            f"idf.py {args}\r\n", encoding="ascii")
        run(["cmd", "/c", str(bat)], cwd=REPO)
    else:
        export = idf / "export.sh"
        cmd = f'. "{export}" >/dev/null 2>&1 && idf.py {args}'
        run(["bash", "-lc", cmd], cwd=REPO)
    log_image = build / "netbridge_esp32c3_app.bin"
    print(f"C3 {transport}: {log_image if log_image.is_file() else build}", flush=True)


def run_c3_docker(transport: str) -> None:
    build = f"build/c3-{transport}-docker"
    cmd = [
        "docker", "run", "--rm", *docker_as_user(),
        *docker_mount(REPO, "/work"),
        "-w", "/work", IDF_IMAGE,
        "idf.py", "-C", "bridges/esp32c3/app", "-B", build,
        f"-DNETLINK_TRANSPORT={transport}", "build",
    ]
    run(cmd, cwd=REPO)
    image = REPO / build / "netbridge_esp32c3_app.bin"
    print(f"C3 {transport}: {image if image.is_file() else build}", flush=True)


def wsl_path(p: Path) -> str:
    parts = p.resolve().parts
    drive = parts[0][0].lower()
    return f"/mnt/{drive}/" + "/".join(parts[1:]).replace("\\", "/")


def run_bw16(transport: str, use_docker: bool = False) -> None:
    if use_docker:
        run_bw16_docker(transport)
        return
    env_sdk = os.environ.get("AMEBA_SDK")
    env_tc = os.environ.get("AMEBA_TOOLCHAIN")
    if IS_WINDOWS:
        if not shutil.which("wsl"):
            raise SystemExit("BW16 builds inside WSL/Linux; install WSL or build on Linux")
        wd = wsl_path(REPO)
        assignments = f"BW16_TRANSPORT={transport}"
        if env_sdk and not env_sdk.startswith(("C:", "D:", "\\")):
            assignments += f" AMEBA_SDK={env_sdk}"
        if env_tc and not env_tc.startswith(("C:", "D:", "\\")):
            assignments += f" AMEBA_TOOLCHAIN={env_tc}"
        cmd = f'cd {wd} && {assignments} bash bridges/bw16/build.sh'
        run(["wsl", "-e", "bash", "-lc", cmd], cwd=REPO)
    else:
        env = dict(os.environ)
        env["BW16_TRANSPORT"] = transport
        if env_sdk:
            env["AMEBA_SDK"] = env_sdk
        if env_tc:
            env["AMEBA_TOOLCHAIN"] = env_tc
        run(["bash", str(REPO / "bridges" / "bw16" / "build.sh")], cwd=REPO, env=env)


def _ameba_paths() -> tuple[Path, Path]:
    sdk = Path(os.environ.get("AMEBA_SDK") or (Path.home() / "ameba" / "sdk"))
    tc = Path(os.environ.get("AMEBA_TOOLCHAIN")
              or (Path.home() / "ameba" / "tc" / "asdk-10.3.1" / "linux" / "newlib"))
    return sdk.expanduser(), tc.expanduser()


def run_bw16_docker(transport: str) -> None:
    sdk, tc = _ameba_paths()
    if subprocess.run(["docker", "image", "inspect", BW16_IMAGE],
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode != 0:
        run(["docker", "build", "-t", BW16_IMAGE, "-f",
             str(REPO / "docker" / "bw16.Dockerfile"),
             str(REPO / "docker")], cwd=REPO)
    cmd = [
        "docker", "run", "--rm", *docker_as_user(),
        "-e", f"BW16_TRANSPORT={transport}",
        "-e", "AMEBA_SDK=/ameba/sdk",
        "-e", "AMEBA_TOOLCHAIN=/ameba/tc",
        *docker_mount(REPO, "/work"),
        *docker_mount(sdk, "/ameba/sdk"),
        *docker_mount(tc, "/ameba/tc", read_only=True),
        "-w", "/work", BW16_IMAGE,
        "bash", "bridges/bw16/build.sh",
    ]
    run(cmd, cwd=REPO)


def keep_bw16_images(transport: str) -> None:
    out = REPO / "bridges" / "bw16" / "out"
    dest = out / transport
    bins = sorted(out.glob("*.bin"))
    if not bins:
        return
    dest.mkdir(exist_ok=True)
    for b in bins:
        shutil.copy2(b, dest / b.name)
    print(f"BW16 {transport}: {dest}", flush=True)


def transports(arg: str) -> list[str]:
    return ["uart", "spi"] if arg == "both" else [arg]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["bootstrap", "tests", "c3", "bw16", "all"])
    ap.add_argument("--transport", choices=["uart", "spi", "both"], default="both")
    ap.add_argument("--docker", action="store_true",
                    help="run the C3 and BW16 builds in Linux containers")
    ap.add_argument("--offline", action="store_true", help="toolchains from cache only")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    args = ap.parse_args()

    if args.docker and args.command in ("c3", "bw16", "all"):
        docker_ready()
    if args.command in ("bootstrap", "all"):
        bootstrap.ensure_tools(offline=args.offline)
    if args.command in ("tests", "all"):
        run_tests(args.jobs)
    if args.command in ("c3", "all"):
        for t in transports(args.transport):
            run_c3(t, args.jobs, args.docker)
    if args.command in ("bw16", "all"):
        for t in transports(args.transport):
            run_bw16(t, args.docker)
            keep_bw16_images(t)
    return 0


if __name__ == "__main__":
    sys.exit(main())
