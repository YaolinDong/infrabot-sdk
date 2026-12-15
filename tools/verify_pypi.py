# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Yaolin Dong
"""Check the published Python files against the build, then import a clean PyPI install."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile
import time
import urllib.error
import urllib.request
import venv


def build_hashes(version, directory):
    prefix = f"infrabot_sdk-{version}"
    files = [directory / (prefix + ".tar.gz"), *sorted(directory.glob(prefix + "-*.whl"))]
    if len(files) < 2 or not files[0].is_file():
        raise ValueError(f"Expected a source distribution and wheels for {version} in {directory}")
    return {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in files}


def verify_release(version, expected):
    url = f"https://pypi.org/pypi/infrabot-sdk/{version}/json"
    for attempt in range(10):
        if attempt:
            time.sleep(10)
        try:
            with urllib.request.urlopen(url, timeout=15) as response:
                release = json.load(response)
        except urllib.error.HTTPError as error:
            if error.code != 404 and error.code < 500:
                raise
            pending = f"HTTP {error.code}"
        except (urllib.error.URLError, TimeoutError) as error:
            pending = str(error)
        else:
            if release["info"]["version"] != version:
                raise ValueError("Unexpected PyPI version")
            published = {f["filename"]: f for f in release["urls"]}
            for name in expected.keys() & published.keys():
                if published[name]["yanked"] or published[name]["digests"]["sha256"] != expected[name]:
                    raise ValueError(f"Yanked file or SHA-256 mismatch on PyPI: {name}")
            missing = expected.keys() - published.keys()
            if not missing:
                print(f"PyPI {version}: all {len(expected)} build artifacts match", flush=True)
                return
            pending = ", ".join(sorted(missing))
        print(f"Waiting for PyPI {version}: {pending}", flush=True)
    raise RuntimeError(f"PyPI did not serve all expected files for {version}: {pending}")


def install_wheel(version, expected):
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        venv.create(root / "venv", with_pip=True)
        python = root / "venv/bin/python"
        hashes = " ".join(f"--hash=sha256:{digest}" for name, digest in expected.items()
                          if name.endswith(".whl"))
        requirements = root / "requirements.txt"
        requirements.write_text(f"infrabot-sdk=={version} {hashes}\n", encoding="ascii")
        subprocess.run([python, "-I", "-m", "pip", "--isolated", "--disable-pip-version-check",
                        "install", "--index-url", "https://pypi.org/simple", "--only-binary=:all:",
                        "--no-cache-dir", "--no-deps", "--require-hashes", "-r", requirements],
                       cwd=root, check=True)
        subprocess.run([python, "-I", "-c", """
from importlib.metadata import version
import sys
from infrabot import Robot, Tool
assert version('infrabot-sdk') == sys.argv[1]
assert len(Robot.forward([0.0] * 7)) == 12 and callable(Tool.read_active)
print('Installed wheel and offline API check passed')
""", version], cwd=root, check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", args.version):
        parser.error("expected a release version X.Y.Z")
    expected = build_hashes(args.version, args.directory)
    verify_release(args.version, expected)
    install_wheel(args.version, expected)
