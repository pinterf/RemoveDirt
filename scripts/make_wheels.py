# Packs the built plugin files into Python wheels, for VapourSynth only: "pip install <wheel>" puts the plugin into
# <site-packages>/vapoursynth/plugins, where VapourSynth R74 and newer load it from.
#
#   python -I scripts/make_wheels.py <release folder, e.g. build/release/1.2> [output folder]
#
# Nothing is compiled: the wheels hold the released files, unchanged. One wheel per platform; a platform without
# a file in the release folder is skipped. No wheels per instruction set: SSE2 and AVX2 are in the one file, the plugin selects
# them at run time. The Python version does not matter ("py3-none"): the plugin has no Python code.
# Only the standard library of Python is used.
import base64
import hashlib
import os
import re
import sys
import zipfile

NAME = "vapoursynth-removedirt"
# file in the release folder, platform tag of the wheel
PLATFORMS = [
    ("x64/ClangCL/RemoveDirt.dll", "win_amd64"),
    ("macOS/universal/libremovedirt.dylib", "macosx_10_15_universal2"),
    ("Linux/x86_64/libremovedirt.so", "manylinux_2_27_x86_64"),
    ("Linux/aarch64/libremovedirt.so", "manylinux_2_27_aarch64"),
]

METADATA = """Metadata-Version: 2.4
Name: {name}
Version: {version}
Summary: RemoveDirt: temporal cleaner for film, removes dirt without damaging motion, for VapourSynth
Author: Rainer Wittmann
Maintainer: pinterf
License-Expression: GPL-2.0-or-later
License-File: LICENSE
Project-URL: Repository, https://github.com/pinterf/RemoveDirt
Project-URL: Issues, https://github.com/pinterf/RemoveDirt/issues
Classifier: Environment :: Plugins
Classifier: Operating System :: MacOS
Classifier: Operating System :: Microsoft :: Windows
Classifier: Operating System :: POSIX :: Linux
Classifier: Programming Language :: C++
Classifier: Topic :: Multimedia :: Video
Requires-Python: >=3.8
Requires-Dist: VapourSynth>=74
Description-Content-Type: text/markdown

# RemoveDirt for VapourSynth

`RestoreMotionBlocks` finds the blocks in motion and restores them from the original clip after a temporal cleaner, `SCSelect` selects a
clip at scene changes and global motion.

```python
import vapoursynth as vs
clip = vs.core.removedirt.RestoreMotionBlocks(cleaned, clip)
```

`RestoreMotionBlocks`: 8 to 16 bit Gray and YUV 4:2:0, 4:2:2, 4:4:4. `SCSelect`: also RGB and 32 bit float.
SSE2, AVX2 and NEON are selected at run time.
Documentation, source and the AviSynth builds: https://github.com/pinterf/RemoveDirt
"""


def read_version(root):
    """VER_FILEVERSION 1,2,0,0 -> 1.2, as in build_release.bat"""
    with open(os.path.join(root, "RemoveDirt", "RemoveDirt.rc"), encoding="ascii") as f:
        parts = re.search(r"#define VER_FILEVERSION\s+([\d,]+)", f.read()).group(1).split(",")
    while len(parts) > 2 and parts[-1] == "0":
        parts.pop()
    return ".".join(parts)


def check_plugin(path, data, version, tag):
    """The file has to be the plugin of this version, and a Linux one must not need a newer glibc than its tag says"""
    if b"VapourSynthPluginInit2" not in data:
        sys.exit("%s: not a VapourSynth plugin" % path)
    if tag == "win_amd64" and version.encode("utf-16-le") not in data:
        sys.exit("%s: its version is not %s" % (path, version))
    glibc = re.match(r"manylinux_2_(\d+)_", tag)
    if glibc:
        needed = max(int(v) for v in re.findall(rb"GLIBC_2\.(\d+)", data))
        # with a digit: a symbol version. A static libstdc++ contains the text GLIBCXX_TUNABLES
        if needed > int(glibc.group(1)) or re.search(rb"GLIBCXX_\d", data):
            sys.exit("%s: needs glibc 2.%d or libstdc++, not possible for %s" % (path, needed, tag))


def write_wheel(out_dir, version, tag, plugin_name, plugin, license_text):
    dist = "%s-%s" % (NAME.replace("-", "_"), version)
    info = dist + ".dist-info/"
    files = [
        ("vapoursynth/plugins/" + plugin_name, plugin),
        (info + "licenses/LICENSE", license_text),
        (info + "METADATA", METADATA.format(name=NAME, version=version).encode()),
        (info + "WHEEL", ("Wheel-Version: 1.0\nGenerator: RemoveDirt make_wheels.py\nRoot-Is-Purelib: false\n"
                          "Tag: py3-none-%s\n" % tag).encode()),
    ]
    record = ""
    for name, data in files:
        digest = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode()
        record += "%s,sha256=%s,%d\n" % (name, digest, len(data))
    files.append((info + "RECORD", (record + info + "RECORD,,\n").encode()))

    path = os.path.join(out_dir, "%s-py3-none-%s.whl" % (dist, tag))
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as wheel:
        for name, data in files:
            entry = zipfile.ZipInfo(name)  # with a fixed date: the same input gives the same wheel
            entry.compress_type = zipfile.ZIP_DEFLATED
            entry.create_system = 3  # Unix, for the file mode
            entry.external_attr = (0o100755 if name.endswith((".so", ".dylib")) else 0o100644) << 16
            wheel.writestr(entry, data)
    return path


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit("usage: make_wheels.py <release folder> [output folder]")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    release = sys.argv[1]
    out_dir = sys.argv[2] if len(sys.argv) == 3 else os.path.join(release, "wheels")
    version = read_version(root)
    with open(os.path.join(root, "LICENSE"), "rb") as f:
        license_text = f.read()
    count = 0
    for file, tag in PLATFORMS:
        path = os.path.join(release, *file.split("/"))
        if not os.path.exists(path):
            print("skipped, not found: " + path)
            continue
        with open(path, "rb") as f:
            data = f.read()
        check_plugin(path, data, version, tag)
        os.makedirs(out_dir, exist_ok=True)
        print(write_wheel(out_dir, version, tag, os.path.basename(file), data, license_text))
        count += 1
    if not count:
        sys.exit("no plugin file found in " + release)


main()
