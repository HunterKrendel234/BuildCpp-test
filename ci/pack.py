#!/usr/bin/env python3
"""Build or verify the isolated colcon prefixes of the RC2 bench update."""

import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path, PurePosixPath
import platform
import re
import shutil
import stat
import subprocess
import sys
import tarfile
import xml.etree.ElementTree as ET


OUT = Path("/out")
ARCHIVE = "clover-rc2-arm64.tar.gz"
ASSETS = (ARCHIVE, "manifest.json", "TESTS.md", "ROLLBACK.md")
PACKAGES = ("clover_msgs", "clover_core", "aruco_pose", "clover_peripherals", "clover_compat")
DEPS = (
    "libc6", "libstdc++6", "python3", "libopencv-dev", "libgeographiclib-dev",
    "ros-jazzy-rclcpp", "ros-jazzy-rclcpp-components", "ros-jazzy-rclpy",
    "ros-jazzy-cv-bridge", "ros-jazzy-image-geometry", "ros-jazzy-mavros", "ros-jazzy-mavros-msgs",
    "ros-jazzy-cyclonedds", "ros-jazzy-rmw-cyclonedds-cpp", "python3-deprecated", "python3-wrapt",
    "python3-opencv", "python3-numpy",
)
CAMERA_MODULES = {
    "image_geometry": "ros-jazzy-image-geometry",
    "deprecated": "python3-deprecated",
    "wrapt": "python3-wrapt",
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def identity():
    env = os.environ
    require(platform.machine() == "aarch64" and sys.version_info[:2] == (3, 12), "Wrong CPU or Python")
    release = platform.freedesktop_os_release()
    require((release["ID"], release["VERSION_ID"]) == ("ubuntu", "24.04"), "Expected Ubuntu Noble")
    require(env["ROS_DISTRO"] == "jazzy", "Expected ROS 2 Jazzy")
    require(set(os.listdir("/sys/class/net")) == {"lo"}, "This job requires isolated loopback")
    require(env["GITHUB_REPOSITORY"] == "HunterKrendel234/BuildCpp-test", "Wrong repository")
    require(re.fullmatch(r"[0-9a-f]{40}", env["GITHUB_SHA"]), "Invalid commit")
    versions = subprocess.check_output(
        ["dpkg-query", "-W", "-f=${Package} ${Version}\\n", *DEPS], text=True
    )
    dependencies = dict(line.split() for line in versions.splitlines())
    require(set(dependencies) == set(DEPS), "Missing binary dependency")
    require(dependencies["ros-jazzy-image-geometry"].startswith("4.1.0-"), "Review camera license version")
    return {
        "sha": env["GITHUB_SHA"], "repository": env["GITHUB_REPOSITORY"],
        "run_id": int(env["GITHUB_RUN_ID"]), "run_attempt": int(env["GITHUB_RUN_ATTEMPT"]),
        "architecture": "arm64", "os": "Ubuntu 24.04", "ros": "jazzy",
        "build_type": "Release", "dependencies": dependencies,
        "base": "CloverOS 1.9.1-rc2 with matching ABI, cv_bridge, OpenCV, NumPy and existing drivers. "
                "The clover_compat prefix includes the Python runtime of image_geometry, deprecated and wrapt.",
        "base_sha": "0bea67c2a5d84004eafb64fa09370d3c4a4d082c",
        "simulation_only": True, "archive": ARCHIVE,
    }


def package_info(prefix):
    name = prefix.name
    share = prefix / "share"
    require((share / "ament_index/resource_index/packages" / name).is_file(), f"Missing index for {name}")
    xml = ET.parse(share / name / "package.xml")
    require(xml.findtext("name") == name, f"Wrong package at {name}")
    require(xml.findtext("version") == "1.0.0" and xml.findtext("license") == "MIT",
            f"Unexpected RC2 metadata for {name}")
    return {"version": xml.findtext("version"), "license": xml.findtext("license")}


def excluded(path):
    return (any(part in {"__pycache__", "tests", "test"} for part in path.parts)
            or path.suffix in {".pyc", ".pyo"})


def check_path(path):
    require(path.parts and path.parts[0] in PACKAGES, "Unexpected archive prefix")
    require(all(re.fullmatch(r"[A-Za-z0-9_+.-]+", part) and part not in {
        "..", ".git", ".env", ".ssh", "log", "build", "config", "maps", "reference", "referenc"
    } for part in path.parts), f"Invalid package path {path}")
    require(not excluded(path) and path.suffix.lower() not in {
        ".ini", ".yaml", ".yml", ".key", ".pem", ".log", ".ulg", ".bag", ".db3", ".jpg", ".png"
    }, f"Unexpected resource {path}")


def check_link(root, path):
    target = os.readlink(root / path)
    require(not os.path.isabs(target) and "\\" not in target, f"Absolute link {path}")
    resolved = (root / path).resolve(strict=True)
    require(resolved.is_relative_to(root / path.parts[0]), f"External link {path}")


def portable(path, data):
    # Older ament generators record all isolated build-time prefixes in
    # this index. The overlay supplies its own prefixes at activation time.
    if path.parts[1:-1] == ("share", "ament_index", "resource_index", "parent_prefix_path"):
        if b"/src/ws/install/" in data:
            data = b"/opt/ros/jazzy"
    # Colcon's generated shell hooks contain a fallback install prefix used
    # only when the caller has not already set the relocated prefix.
    prefix = f"/src/ws/install/{path.parts[0]}".encode()
    if prefix in data and path.parts[1] == "share":
        if path.suffix in (".bash", ".sh", ".zsh"):
            data = data.replace(prefix, b"${COLCON_CURRENT_PREFIX:-${AMENT_CURRENT_PREFIX:-}}")
        elif path.suffix == ".ps1":
            data = data.replace(prefix, b"$env:COLCON_CURRENT_PREFIX")
        elif path.suffix == ".dsv":
            data = data.replace(b";" + prefix + b"/", b";")
        elif path.suffix == ".cmake":
            relative = os.path.relpath(path.parts[0], path.parent)
            data = data.replace(prefix, b"${CMAKE_CURRENT_LIST_DIR}/" + relative.encode())
    require(not any(item in data for item in (
        b"/src/ws/", b"/home/runner/", b"/github/workspace", b"BEGIN OPENSSH PRIVATE KEY",
        b"github_pat_", b"ghp_",
    )), f"Unexpected build path or credential in {path}")
    if data.startswith(b"\x7fELF"):
        # ELF64, little endian, EM_AARCH64.
        require(data[4:6] == b"\x02\x01" and data[18:20] == b"\xb7\x00", f"Wrong ELF target {path}")
    else:
        require(not re.search(rb"(?<![\w.])(?:\d{1,3}\.){3}\d{1,3}(?![\w.])", data), f"Address in {path}")
    return data


def camera_dependencies(prefix, *, verify=False):
    """Include just the Python camera dependencies missing from stock RC2."""
    site = prefix / "lib/python3.12/site-packages"
    require((site / "rospy/__init__.py").is_file(), "Missing Python installation")
    notices = prefix / "share/clover_compat/third_party"
    files = {}
    for module, package in CAMERA_MODULES.items():
        spec = importlib.util.find_spec(module)
        require(spec and spec.origin, f"Missing {module}")
        source = Path(spec.origin).parent
        owned = set(subprocess.check_output(["dpkg-query", "-L", package], text=True).splitlines())
        require(str(source / "__init__.py") in owned, f"Unexpected Python source for {module}")
        for item in source.iterdir():
            if item.suffix not in {".py", ".so"}:
                continue
            require(item.is_file() and not item.is_symlink() and str(item) in owned, "Unexpected module file")
            files[site / module / item.name] = item
        copyright_path = Path("/usr/share/doc") / package / "copyright"
        if module != "image_geometry":
            files[notices / module / "copyright"] = copyright_path
    for name in ("LICENSE-Apache", "LICENSE-BSD"):
        files[notices / "image_geometry" / name] = Path("/deps") / name
    for target, original in files.items():
        if not verify:
            require(not target.exists(), "Camera overlay collision")
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(original, target)
        require(target.is_file() and digest(target) == digest(original), "Camera dependency mismatch")


def pack():
    manifest = identity()
    require(Path.cwd() == Path("/src/ws") and not any(OUT.iterdir()), "Check build root and output")
    install = Path.cwd() / "install"
    camera_dependencies(install / "clover_compat")
    packages = {}
    with tarfile.open(OUT / ARCHIVE, "w:gz") as archive:
        for name in PACKAGES:
            prefix = install / name
            require(prefix.is_dir() and not prefix.is_symlink(), f"Invalid prefix {name}")
            if name in ("clover_msgs", "clover_core", "aruco_pose"):
                cache = Path("build", name, "CMakeCache.txt").read_text()
                require("CMAKE_BUILD_TYPE:STRING=Release" in cache.splitlines(), f"Build type of {name}")
            info = packages[name] = package_info(prefix)
            info["files"] = 0
            for entry in [prefix, *sorted(prefix.rglob("*"))]:
                path = entry.relative_to(install)
                if excluded(path):
                    continue
                check_path(path)
                member = archive.gettarinfo(str(entry), path.as_posix())
                require(member and (member.isfile() or member.isdir() or member.issym()), f"File type {path}")
                member.uid = member.gid = member.mtime = 0
                member.uname = member.gname = ""
                member.mode &= 0o777
                if member.issym():
                    check_link(install, path)
                if member.isfile():
                    data = portable(path, entry.read_bytes())
                    member.size = len(data)
                    archive.addfile(member, io.BytesIO(data))
                    info["files"] += 1
                else:
                    archive.addfile(member)
    manifest["packages"] = packages
    manifest["archive_sha256"] = digest(OUT / ARCHIVE)
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    (OUT / "TESTS.md").write_text(
        "# RC2 ARM64 bench prerelease\n\n"
        "Build gate passed on Ubuntu 24.04 with ROS 2 Jazzy in Release mode. "
        "The suite covers colcon package tests, Python private names and historical service imports, "
        "Show, graph and QoS, legacy service requests in memory, "
        "VPE anchor agreement, relative motion and recovery, "
        "first-frame delivery, detector cadence, inconsistent marker IDs, positive corner "
        "depth after tilt correction, delayed detection with IMU history and reset, "
        "battery freshness, Flow, vision timing and simulated OFFBOARD. "
        "Publication also requires loading the relocated components in a fresh container.\n\n"
        "Both source workspaces exercise the Show transport, reconnect handling and three "
        "pinned public v0.24 examples using in-memory service clients. Neither the Show "
        "package nor the examples are distributed in this overlay. "
        "The camera Python modules in the compatibility prefix are checked against the installed distribution. "
        "Stock ROS 2 Jazzy cv_bridge, python3-opencv and python3-numpy are required. "
        "Simulation only. No real sensors, estimator fusion, Show GUI or flight validated. "
        "A rejected command can leave the prior goal active. "
        "A caller timeout cannot recall a request already delivered to the server.\n"
    )
    (OUT / "ROLLBACK.md").write_text(
        "# Deployment and rollback\n\n"
        "Bench only. Verify checksums and compare manifest dependencies with the RC2 installation. "
        "Keep the original install tree, camera calibration, maps and configuration links intact. "
        "Extract into a separate empty directory. Extraction alone does not activate this update. "
        "Use an approved temporary service environment only after explicit installation consent. "
        "Source the base workspace, then each share/<package>/package.bash, starting with clover_msgs.\n\n"
        "To revert, restore the saved service environment and original configuration links. "
        "Restart only clover.service under safe bench conditions. Verify active package prefixes, "
        "loaded libraries, configuration and map against the original snapshot. "
        "Keep the backup until recovery is confirmed.\n"
    )
    (OUT / "SHA256SUMS").write_text("".join(f"{digest(OUT / name)}  {name}\n" for name in ASSETS))


def verify(root):
    require(root.is_dir() and not any(root.iterdir()), "Expected an empty extraction directory")
    require({p.name for p in OUT.iterdir()} == {*ASSETS, "SHA256SUMS"}, "Unexpected release files")
    require(all(p.is_file() and not p.is_symlink() for p in OUT.iterdir()), "Invalid asset")
    expected = "".join(f"{digest(OUT / name)}  {name}\n" for name in ASSETS)
    require((OUT / "SHA256SUMS").read_text() == expected, "Checksum mismatch")
    manifest = json.loads((OUT / "manifest.json").read_text())
    require(all(manifest[key] == value for key, value in identity().items()), "Build identity or ABI mismatch")
    require(manifest["archive_sha256"] == digest(OUT / ARCHIVE), "Archive digest mismatch")
    require(set(manifest["packages"]) == set(PACKAGES), "Wrong package set")
    counts = dict.fromkeys(PACKAGES, 0)
    seen = set()
    with tarfile.open(OUT / ARCHIVE, "r:gz") as archive:
        for member in archive:
            path = PurePosixPath(member.name)
            check_path(path)
            require(member.name == path.as_posix() and path not in seen, "Noncanonical or duplicate member")
            require(member.isfile() or member.isdir() or member.issym(), f"Unexpected type {path}")
            require(not member.mode & (stat.S_ISUID | stat.S_ISGID), f"Invalid permissions {path}")
            if member.issym():
                require(not os.path.isabs(member.linkname), f"Invalid link {path}")
                target = (root / path.parent / member.linkname).resolve()
                require(target.is_relative_to(root / path.parts[0]), f"Link escapes package {path}")
            elif member.isfile():
                counts[path.parts[0]] += 1
            seen.add(path)
        archive.extractall(root, filter="data")
    camera_dependencies(root / "clover_compat", verify=True)
    for path in seen:
        item = root / path
        if item.is_symlink():
            check_link(root, path)
        elif item.is_file():
            data = item.read_bytes()
            require(portable(path, data) == data, f"Non-relocatable file {path}")
    for name in PACKAGES:
        require(manifest["packages"][name] == dict(package_info(root / name), files=counts[name]),
                f"Metadata mismatch for {name}")


if __name__ == "__main__":
    if len(sys.argv) == 1:
        pack()
    elif len(sys.argv) == 3 and sys.argv[1] == "--verify":
        verify(Path(sys.argv[2]).resolve(strict=True))
    else:
        raise SystemExit("usage: pack.py [--verify EMPTY_DIRECTORY]")
