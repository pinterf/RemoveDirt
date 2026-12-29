#!/bin/sh
# Prepares the test on GitHub's macOS and Windows ARM64 machines (see README.md here): a new, separate git
# repository in a temporary folder with one commit: the workflow, the built plugins, the two ARM64 test
# programs (built here, llvm-mingw), the expected hash and a snapshot of the source.
# Nothing in this repository is changed. The push is left to you (printed at the end).
#
#   sh tests/ci/make_test_branch.sh <release folder, e.g. build/release/1.2>
#
#   LLVM_MINGW_ROOT   llvm-mingw installation
#   RD_CI_TEST_DIR  the new repository (default: rd-ci-test in the temporary folder)
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
rel=${1:?usage: make_test_branch.sh <release folder>}
dst=${RD_CI_TEST_DIR:-${TMPDIR:-${TEMP:-/tmp}}/rd-ci-test}
clang=${LLVM_MINGW_ROOT:-C:/avsplus_build_deps/llvm-mingw-20261020-ucrt-x86_64}/bin/aarch64-w64-mingw32-clang++.exe

dylib=$rel/macOS/universal/libremovedirt.dylib
dll=$rel/ARM64/llvm-mingw/RemoveDirt.dll
for f in "$dylib" "$dll" "$clang"; do [ -f "$f" ] || { echo "not found: $f"; exit 1; }; done
[ ! -e "$dst" ] || { echo "$dst exists: remove it or give another folder"; exit 1; }

mkdir -p "$dst/.github/workflows" "$dst/dist/macOS" "$dst/dist/ARM64" "$dst/src"
cp "$here/ci-test.yml" "$dst/.github/workflows/"
cp "$dylib" "$dst/dist/macOS/"
cp "$dll" "$dst/dist/ARM64/"
python -I "$root/scripts/make_wheels.py" "$rel" "$dst/dist/wheels"
# diff on the test machines needs LF
tr -d '\r' < "$here/expected_core.txt" > "$dst/expected_core.txt"

cd "$root"
"$clang" -std=c++17 -O2 -static -Wall -DNEON_INTRINSICS -IRemoveDirt tests/core_test.cpp \
  RemoveDirt/rd_core.cpp RemoveDirt/rd_cpu.cpp RemoveDirt/rd_kernels_neon.cpp -o "$dst/dist/ARM64/core_test.exe"
# the C code only: the reference
"$clang" -std=c++17 -O2 -static -Wall -IRemoveDirt -IRemoveDirt/include tests/plugin_test.cpp \
  RemoveDirt/rd_core.cpp RemoveDirt/rd_cpu.cpp -o "$dst/dist/ARM64/plugin_test.exe"

# the source: the tracked files as they are now, committed or not; untracked files (notes) stay here
git ls-files -z | tar --null -T - -cf - | tar -xf - -C "$dst/src"
[ -f "$dst/src/tests/plugin_test.cpp" ] || { echo "source snapshot is not complete"; exit 1; }
rev=$(git rev-parse --short HEAD)

cd "$dst"
git init -q -b ci-test
# binary: the files are tested as they are
echo '* -text' > .gitattributes
git add -A
git -c user.name="ci-test" -c user.email="ci-test@localhost" commit -q -m "Platform test, source $rev"
git ls-files | grep -v '^src/'
echo
echo "Push it (starts the test):"
echo "  git -C \"$dst\" push https://github.com/pinterf/RemoveDirt.git ci-test"
echo "Afterwards remove the branch, and the folder:"
echo "  git push https://github.com/pinterf/RemoveDirt.git --delete ci-test"
