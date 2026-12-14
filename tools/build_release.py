"""Build the release images from the committed source.

    python3 tools/build_release.py v1.0.0

HEAD is built in a clean copy with sdkconfig.defaults alone, never your sdkconfig.m5stack-tab5: the
camera's network and API login stay empty (they are set on the Tab5), so no login ends up in a release.
HTTPS and the port are fixed when the firmware is built, so there are two images:

    MagicPilot_LIVE_R5II-<version>-https-443.bin   the camera's HTTPS: Enable, port 443
    MagicPilot_LIVE_R5II-<version>-http-8080.bin   the camera's HTTPS: Disable, port 8080

Each is the merged image (bootloader at 0x2000, partition table at 0x8000, app at 0x10000), written at
offset 0x0. They go to release/<version>/ with SHA256SUMS.txt. Uncommitted changes are left out.
Without a version argument, `git describe` is used.
"""

import hashlib
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
ENV = "m5stack-tab5"
NAME = "MagicPilot_LIVE_R5II"
VARIANTS = [("https-443", "y", 443), ("http-8080", "n", 8080)]
LOGIN_KEYS = ("CAM_WIFI_SSID", "CAM_WIFI_PASSWORD", "CAM_CCAPI_USER", "CAM_CCAPI_PASSWORD")


def git(*args, **kw):
    return subprocess.check_output(["git", "-C", str(PROJECT_DIR), *args], **kw)


def find_platformio():
    for candidate in (shutil.which("pio"), Path.home() / ".platformio" / "penv" / "bin" / "pio"):
        if candidate and Path(candidate).exists():
            return str(candidate)
    sys.exit("PlatformIO not found: install PlatformIO Core or the VS Code extension")


def sdkconfig_values(path):
    values = {}
    if path.exists():
        for line in path.read_text().splitlines():
            m = re.match(r'CONFIG_([A-Z0-9_]+)=(.*)$', line)
            if m:
                values[m.group(1)] = m.group(2)
    return values


def own_logins():
    """The logins in your own sdkconfig, to make sure none of them is in an image."""
    values = sdkconfig_values(PROJECT_DIR / ("sdkconfig." + ENV))
    found = []
    for key in LOGIN_KEYS:
        value = values.get(key, '""').strip('"')
        if len(value) >= 4:
            found.append(value)
    return found


def in_committed_source(text):
    """True if the text is in the committed source anyway (a digit row of the on-screen keyboard, say)."""
    return subprocess.run(["git", "-C", str(PROJECT_DIR), "grep", "-q", "-F", "-e", text, "HEAD", "--"],
                          capture_output=True).returncode == 0


def build(pio, version, variant, https, port, work):
    src = work / variant
    src.mkdir()
    archive = subprocess.Popen(["git", "-C", str(PROJECT_DIR), "archive", "--format=tar", "HEAD"],
                               stdout=subprocess.PIPE)
    subprocess.check_call(["tar", "-x", "-C", str(src)], stdin=archive.stdout)
    if archive.wait():
        sys.exit("git archive failed")
    # The components the component manager fetched already (else it fetches them, per dependencies.lock)
    if (PROJECT_DIR / "managed_components").is_dir():
        shutil.copytree(PROJECT_DIR / "managed_components", src / "managed_components", symlinks=True)
    with open(src / "sdkconfig.defaults", "a") as f:
        f.write("\n# Release image %s\nCONFIG_CAM_CCAPI_HTTPS=%s\nCONFIG_CAM_CCAPI_PORT=%d\n" % (variant, https, port))

    env = dict(os.environ, MAGICPILOT_VERSION=version)
    subprocess.check_call([pio, "run", "-d", str(src), "-e", ENV], env=env)

    config = sdkconfig_values(src / ("sdkconfig." + ENV))
    for key in LOGIN_KEYS + ("CAM_CCAPI_HOST",):
        if config.get(key) != '""':
            sys.exit("%s: %s is not empty in the release build" % (variant, key))
    if config.get("CAM_CCAPI_PORT") != str(port) or (config.get("CAM_CCAPI_HTTPS") == "y") != (https == "y"):
        sys.exit("%s: HTTPS or the port did not end up as intended" % variant)
    return src / ".pio" / "build" / ENV / "firmware.factory.bin"


def main():
    version = sys.argv[1] if len(sys.argv) > 1 else git("describe", "--tags", "--always", text=True).strip()
    if git("status", "--porcelain", "--untracked-files=no", text=True).strip():
        print("Note: uncommitted changes are not in the release (it is built from HEAD).")
    pio = find_platformio()
    logins = own_logins()
    out_dir = PROJECT_DIR / "release" / version
    out_dir.mkdir(parents=True, exist_ok=True)
    sums = []
    work = Path(tempfile.mkdtemp(prefix="magicpilot-release-"))
    try:
        for variant, https, port in VARIANTS:
            image = build(pio, version, variant, https, port, work).read_bytes()
            for login in logins:
                if login.encode() in image and not in_committed_source(login):
                    sys.exit("%s: one of your logins is in the image; nothing written for it" % variant)
            name = "%s-%s-%s.bin" % (NAME, version, variant)
            (out_dir / name).write_bytes(image)
            sums.append("%s  %s\n" % (hashlib.sha256(image).hexdigest(), name))
            print("%s: %s (%.2f MB)" % (variant, name, len(image) / 1e6))
    finally:
        shutil.rmtree(work, ignore_errors=True)
    (out_dir / "SHA256SUMS.txt").write_text("".join(sums))
    print("Release files in %s" % out_dir.relative_to(PROJECT_DIR))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except subprocess.CalledProcessError as error:
        print("Build failed; no release files written for it.", file=sys.stderr)
        sys.exit(error.returncode)
