#!/usr/bin/env python
# Builds the GDExtension (addons/secondary_motion/bin/) and, with `tests=yes`, the core unit tests.
#
#   scons target=template_debug          # editor and debug runs
#   scons target=template_release        # exported games
#   scons tests=yes target=template_release && build/tests/sm_core_tests
import os

tests = ARGUMENTS.get("tests", "no") in ("yes", "1", "true")
env = SConscript("thirdparty/godot-cpp/SConstruct", {"api_version": "4.7"})
env.Append(CPPPATH=["src/", "thirdparty/"])

core_sources = Glob("src/core/*.cpp")
godot_sources = Glob("src/godot/*.cpp")

out = "addons/secondary_motion/bin/libsecondary_motion{}{}".format(env["suffix"], env["SHLIBSUFFIX"])
if env["platform"] == "macos":
    out = "addons/secondary_motion/bin/libsecondary_motion.{}.{}.framework/libsecondary_motion.{}.{}".format(
        env["platform"], env["target"], env["platform"], env["target"])
library = env.SharedLibrary(out, source=core_sources + godot_sources)
env.NoCache(library)
Default(library)

if tests:
    tenv = env.Clone()
    tenv.Append(CPPDEFINES=["SM_CORE_TESTS"])
    objs = [tenv.Object("build/tests/" + os.path.splitext(os.path.basename(str(s)))[0] + tenv["OBJSUFFIX"], s) for s in core_sources]
    objs += [tenv.Object("build/tests/test_solver" + tenv["OBJSUFFIX"], "tests/core/test_solver.cpp")]
    prog = tenv.Program("build/tests/sm_core_tests", objs)
    Default(prog)
    bobjs = [o for o in objs[:-1]] + [tenv.Object("build/tests/bench_core" + tenv["OBJSUFFIX"], "tests/core/bench_core.cpp")]
    bench = tenv.Program("build/tests/sm_core_bench", bobjs)
    Default(bench)
    if ARGUMENTS.get("profile_core", "no") == "yes":
        penv = tenv.Clone()
        penv.Append(CPPDEFINES=["SM_PROFILE"])
        pobjs = [penv.Object("build/prof/" + os.path.splitext(os.path.basename(str(s)))[0] + penv["OBJSUFFIX"], s) for s in core_sources]
        pobjs += [penv.Object("build/prof/bench_core" + penv["OBJSUFFIX"], "tests/core/bench_core.cpp")]
        Default(penv.Program("build/prof/sm_core_bench_prof", pobjs))
