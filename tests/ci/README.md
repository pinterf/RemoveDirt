# Test on GitHub's macOS and Windows ARM64 machines

The macOS and Windows ARM64 plugins are cross-compiled on x64 Windows and cannot run there. Before a release they are run once on real
machines: GitHub Actions, in a throwaway branch `ci-test` of `pinterf/RemoveDirt`. The same approach as in RemoveGrainHD.

The branch has one commit without a common history with `master`. GitHub runs the workflow which is on the pushed branch, so `master` is not
touched.

1. Build the release: `build_release.bat`
2. Make the branch (Git Bash): `sh tests/ci/make_test_branch.sh build/release/1.2`. It creates a separate repository in the temporary folder
   and prints the commands of the next steps.
3. Push it. The token needs the `workflow` scope (`gh auth refresh -h github.com -s workflow`).
4. Look at the Actions tab, or `gh run list -R pinterf/RemoveDirt -b ci-test`, `gh run view --log`.
5. Remove the branch and the folder.

The wait for a macOS machine can be long. A job cancelled after 15 minutes without any step had no machine, it is not a failed test:
`gh run rerun <run id>`.

AviSynth+ on Apple silicon: the test packages r5164 to r5193 abort at any script error, so `ci-test.yml` builds AviSynth+ from its source
(`AVS_SOURCE`) there. Not needed with a newer package.

## What is checked

`macos-15` (Apple silicon), `macos-15-intel`, and `macos-15` again with the x86_64 code under Rosetta 2:

* the dylib of the release: architectures, signature, imports, minimum macOS version
* a native build of the source with Apple clang
* `tests/core_test.cpp`: the processing against a simple reference, SIMD against C
* `tests/plugin_test.cpp`: the release dylib and the native one in AviSynth+ and VapourSynth (Python package; not under Rosetta)
* `tests/wheel_test.py`: the Python wheel, installed with pip together with VapourSynth

`windows-11-arm`: `core_test`, and `plugin_test` in AviSynth+ with the DLL of the release. There is no VapourSynth for it.

The output of `core_test` must be the same on every platform: the hash is compared to `expected_core.txt`, which comes from x64 Windows. When
the output of the filter or the test program changes, update it: `core_test | grep hash`. `plugin_test` needs no hash, it compares the plugin
with the C code.
