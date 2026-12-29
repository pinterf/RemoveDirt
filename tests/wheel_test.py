# Test of an installed wheel (scripts/make_wheels.py): VapourSynth has to find the plugin by itself, all filters have to run.
#
#   python -m venv t
#   t/bin/python -m pip install <wheel>        (Windows: t\\Scripts\\python)
#   t/bin/python tests/wheel_test.py
#
# The exit code has to be 0: a plugin can also crash when VapourSynth unloads it, after the last line of the output.
# plugin_test does not see that, it leaves with _Exit. The output of the filters is their business.
import sys

import vapoursynth as vs

core = vs.core
plugin = core.removedirt
print("Python %d.%d, VapourSynth R%d," % (*sys.version_info[:2], vs.__version__[0]), plugin.plugin_path)

assert sorted(function.name for function in plugin.functions()) == ["RestoreMotionBlocks", "SCSelect"]
for fmt in (vs.GRAY8, vs.YUV420P8, vs.YUV422P10, vs.YUV444P16, vs.RGBS):
    clip = core.std.BlankClip(format=fmt, width=636, height=476, length=5, color=[0.2] * 3 if fmt == vs.RGBS else None)
    other = core.std.BlankClip(clip, color=[0.4] * 3 if fmt == vs.RGBS else None)
    if fmt != vs.RGBS:
        for frame in plugin.RestoreMotionBlocks(clip, other, alternative=other).frames():
            pass
    for frame in plugin.SCSelect(clip, clip, other, clip).frames():
        pass
print("OK")
