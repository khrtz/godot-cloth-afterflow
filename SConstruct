#!/usr/bin/env python
# Builds the GDExtension (addons/afterflow/bin/) and, with `tests=yes`, the core unit tests.
#
#   scons target=template_debug          # editor and debug runs
#   scons target=template_release        # exported games
#   scons tests=yes target=template_release && build/tests/af_core_tests
import os

tests = ARGUMENTS.get("tests", "no") in ("yes", "1", "true")
env = SConscript("thirdparty/godot-cpp/SConstruct", {"api_version": "4.7"})
env.Append(CPPPATH=["src/", "thirdparty/"])
# the solver is float arithmetic in tight loops: let the compiler reorder it (results stay the same
# from run to run with one binary; they may differ between compilers). Only for the solver's own files.
core_env = env.Clone()
if env.get("is_msvc", False):
    core_env.Append(CCFLAGS=["/fp:fast"])
else:
    core_env.Append(CCFLAGS=["-ffast-math", "-fno-finite-math-only"])

core_sources = Glob("src/core/*.cpp")
godot_sources = Glob("src/godot/*.cpp")

out = "addons/afterflow/bin/libafterflow{}{}".format(env["suffix"], env["SHLIBSUFFIX"])
if env["platform"] == "macos":
    out = "addons/afterflow/bin/libafterflow.{}.{}.framework/libafterflow.{}.{}".format(
        env["platform"], env["target"], env["platform"], env["target"])
core_objs = [core_env.SharedObject(s) for s in core_sources]
library = env.SharedLibrary(out, source=core_objs + godot_sources)
env.NoCache(library)
Default(library)

if tests:
    tenv = core_env.Clone()
    tenv.Append(CPPDEFINES=["AF_CORE_TESTS"])
    cobjs = [tenv.Object("build/tests/" + os.path.splitext(os.path.basename(str(s)))[0] + tenv["OBJSUFFIX"], s) for s in core_sources]
    tobjs = [tenv.Object("build/tests/" + n + tenv["OBJSUFFIX"], "tests/core/" + n + ".cpp") for n in ("test_solver", "test_cloth", "test_reference")]
    prog = tenv.Program("build/tests/af_core_tests", cobjs + tobjs)
    Default(prog)
    bobjs = cobjs + [tenv.Object("build/tests/bench_core" + tenv["OBJSUFFIX"], "tests/core/bench_core.cpp")]
    bench = tenv.Program("build/tests/af_core_bench", bobjs)
    Default(bench)
    if ARGUMENTS.get("profile_core", "no") == "yes":
        penv = tenv.Clone()
        penv.Append(CPPDEFINES=["AF_PROFILE"])
        pobjs = [penv.Object("build/prof/" + os.path.splitext(os.path.basename(str(s)))[0] + penv["OBJSUFFIX"], s) for s in core_sources]
        pobjs += [penv.Object("build/prof/bench_core" + penv["OBJSUFFIX"], "tests/core/bench_core.cpp")]
        Default(penv.Program("build/prof/af_core_bench_prof", pobjs))
