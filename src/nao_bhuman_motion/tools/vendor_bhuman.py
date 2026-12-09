#!/usr/bin/env python3
"""Copy the part of B-Human that the Motion thread needs into third_party/bhuman.

Reads the Motion thread's providers from a B-Human threads.cfg, finds the
module that declares each one, and follows #include "..." transitively inside
B-Human's Src/ tree. Every header whose sibling .cpp exists pulls that .cpp in
too. The files reached are copied to third_party/bhuman/Src, together with
B-Human's license, and the .cpp list is written to cmake/bhuman_sources.cmake.

Usage (from this package's directory):
  git clone --depth 1 --branch coderelease2025 \
      https://github.com/bhuman/BHumanCodeRelease.git /tmp/bhuman
  python3 tools/vendor_bhuman.py /tmp/bhuman

Re-run it after changing the lists below or the B-Human version, and commit
third_party/bhuman and cmake/bhuman_sources.cmake. Do not edit the vendored
files by hand: put changes in this package's own sources instead.
"""

import argparse
import glob
import os
import re
import shutil
import subprocess
import sys

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEST = os.path.join(PKG_DIR, "third_party", "bhuman")

# Providers of the NAO Motion thread that are NOT taken from B-Human:
#  - NaoProvider talks to LoLA directly; nao_lola / nao_webots do that in ROS.
#  - NaoQiImageDetector only checks for NaoQi's image process.
#  - JointAnglePredictor needs onnxruntime + HDF5; this package provides a
#    stub instead (JointAnglePred.isValid = false, which B-Human handles).
EXCLUDED_PROVIDERS = {
    "NaoProvider",
    "NaoQiImageDetector",
    "JointAnglePredictor",
}

# Extra B-Human files to start from (relative to Src/): representations the
# ROS side will write into the blackboard.
EXTRA_SEEDS = [
    "Representations/MotionControl/MotionRequest.h",
    "Representations/MotionControl/HeadMotionRequest.h",
    "Representations/MotionControl/ArmMotionRequest.h",
    "Representations/Infrastructure/GameState.h",
    "Representations/Infrastructure/FrameInfo.h",
    "Representations/Infrastructure/SensorData/JointSensorData.h",
    "Representations/Infrastructure/SensorData/RawInertialSensorData.h",
    "Representations/Infrastructure/SensorData/FsrSensorData.h",
    "Representations/Infrastructure/SensorData/KeyStates.h",
    "Representations/Infrastructure/SensorData/SystemSensorData.h",
    "Representations/Sensing/JointAnglePred.h",
    # What B-Human's threads use to order and run modules.
    "Libs/Framework/Configuration.h",
    "Libs/Framework/ModuleGraphCreator.h",
    "Libs/Framework/ModuleGraphRunner.h",
    # B-Human's precompiled headers (Make/CMake/MathBase.cmake and
    # B-Human.cmake). Its code relies on them, see CMakeLists.txt.
    "Libs/MathBase/BHMath.h",
    "Libs/MathBase/Eigen.h",
    "Libs/MathBase/RingBufferWithSum.h",
    "Libs/Debugging/DebugDrawings.h",
    "Libs/Framework/Module.h",
    "Libs/Math/Eigen.h",
    "Libs/Math/Boundary.h",
    "Libs/Math/Geometry.h",
    "Libs/Math/Pose3f.h",
    "Libs/Streaming/MessageQueue.h",
    "Tools/Math/Transformation.h",
]

# Configuration copied from B-Human's Config/ (glob patterns, files only).
# Robots/Default holds the NAO parameters of every Motion module and the
# calibration defaults; K1/T1 subfolders are Booster-only and not copied.
# Scenarios/Default/threads.cfg is replaced by config/motion_threads.cfg.
CONFIG_ITEMS = [
    "settings.cfg",
    "Robots/Default/*.cfg",
    "Locations/Default/*.cfg",
    "Scenarios/Default/*.cfg",
    "KickEngine/*.kmc",
]
CONFIG_EXCLUDE = {"Scenarios/Default/threads.cfg"}

# Directories under B-Human's Util/ searched for #include <...>; files found
# there are vendored too (keeping their path below Util/).
UTIL_INCLUDE_DIRS = [
    "Util/GameController/include",
]

# Files never followed (relative to Src/). Their headers may still be used.
SKIP_FILES = {
    # Only the camera threads' providers; its header just declares the
    # Lower*/Upper* aliases MotionEngine needs.
    "Modules/Infrastructure/InterThreadProviders/PerceptionProviders.cpp",
}

# Platform implementations for other operating systems or for B-Human's
# own NAO image.
SKIP_PREFIXES = ("Libs/Platform/Windows/", "Libs/Platform/macOS/", "Libs/Platform/Nao/")

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*"([^"]+)"', re.M)
# Headers named in macros, e.g. #define EIGEN_MATRIXBASE_PLUGIN "MathBase/...h"
DEFINE_INCLUDE_RE = re.compile(r'^\s*#\s*define\s+\w+\s+"([^"]+\.h)"', re.M)
ANGLE_INCLUDE_RE = re.compile(r'^\s*#\s*include\s*<([^>]+)>', re.M)
MODULE_RE = re.compile(r'\bMODULE\(\s*(\w+)\s*,')


# Changes to B-Human's sources so they also build with g++ 11, the compiler of
# ROS 2 Humble (Ubuntu 22.04). B-Human builds with clang, which accepts them.
# Each patch must find its text; a new B-Human release that changed it stops
# the script, so the patch can be checked by hand.


def patch_range(text):
    # Explicit specializations marked constexpr that call non-constexpr Angle
    # operators: g++ 11 rejects them, later g++ and clang accept them.
    old = ("constexpr Angle Rangea::getSize() const", "constexpr Angle Rangea::getCenter() const")
    for o in old:
        if o not in text:
            raise SystemExit("patch Math/Range.h: '%s' not found" % o)
        text = text.replace(o, "inline " + o[len("constexpr "):])
    return text


def patch_field_dimensions(text):
    # STREAMABLE structs declared inside FieldDimensions::read(): g++ 11 does
    # not accept their registration functions (no linkage) as template
    # arguments. Moved to namespace scope, unchanged otherwise.
    start = text.find("      STREAMABLE(Dimensions,")
    end_marker = "}) dimsOpt;\n"
    end = text.find(end_marker, start)
    func = text.find("void FieldDimensions::read(In& stream)")
    if start < 0 or end < 0 or func < 0 or func > start:
        raise SystemExit("patch FieldDimensions.cpp: local STREAMABLEs not found")
    end += len(end_marker)
    block = text[start:end].replace("}) dims;\n", "});\n").replace("}) dimsOpt;\n", "});\n")
    block = "\n".join(line[6:] if line.startswith("      ") else line for line in block.split("\n"))
    local = ("      FieldDimensionsJson::Dimensions dims;\n"
             "      FieldDimensionsJson::DimensionsOpt dimsOpt;\n")
    text = text[:start] + local + text[end:]
    moved = ("// Patched by tools/vendor_bhuman.py: moved out of FieldDimensions::read() for g++ 11.\n"
             "namespace FieldDimensionsJson\n{\n" + block + "}\n\n")
    return text[:func] + moved + text[func:]


PATCHES = {
    "Libs/Math/Range.h": patch_range,
    "Representations/Configuration/FieldDimensions.cpp": patch_field_dimensions,
}


def apply_patches(dest_src):
    for rel, patch in PATCHES.items():
        path = os.path.join(dest_src, rel)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="utf-8") as fh:
            text = fh.read()
        with open(path, "w", encoding="utf-8", newline="") as fh:
            fh.write(patch(text))
        print("patched %s" % rel)


def motion_providers(threads_cfg):
    text = open(threads_cfg, encoding="utf-8").read()
    start = text.index("name = Motion;")
    end = text.index("];", start)
    return sorted(set(re.findall(r"provider\s*=\s*(\w+)\s*;", text[start:end])))


def module_files(src):
    """Map module name -> header path (relative to src)."""
    result = {}
    for root, _, files in os.walk(os.path.join(src, "Modules")):
        for f in files:
            if f.endswith(".h"):
                path = os.path.join(root, f)
                for name in MODULE_RE.findall(open(path, encoding="utf-8", errors="replace").read()):
                    result[name] = os.path.relpath(path, src).replace(os.sep, "/")
    return result


def resolve(src, including_file, inc):
    candidates = [
        os.path.join(os.path.dirname(os.path.join(src, including_file)), inc),
        os.path.join(src, inc),
        os.path.join(src, "Libs", inc),
    ]
    for c in candidates:
        if os.path.isfile(c):
            return os.path.relpath(os.path.normpath(c), src).replace(os.sep, "/")
    return None


MAKE_MODULE_RE = re.compile(r'\bMAKE_MODULE\(\s*(\w+)')


def closure(src, seeds, wanted_modules):
    """Returns (files below Src/, parent map, unresolved includes, files below Util/)."""
    util_root = os.path.join(os.path.dirname(src), "")
    todo = [(s, None) for s in seeds]
    seen, parent, external, util_files = set(), {}, {}, set()
    while todo:
        f, by = todo.pop()
        if f in seen or f in SKIP_FILES or f.startswith(SKIP_PREFIXES):
            continue
        seen.add(f)
        parent[f] = by
        if f.endswith(".h"):
            cpp = f[:-2] + ".cpp"
            if os.path.isfile(os.path.join(src, cpp)):
                todo.append((cpp, f))
        if f.startswith("Modules/"):
            # Module folders split classes over several .cpp files without
            # matching headers (e.g. KeyframePhaseBalancerImpl.cpp implements
            # KeyframePhaseBase), so take every .cpp of the folder -- except
            # those that make a module we do not use (e.g. RLWalkingEngine,
            # Booster only, next to WalkingEngine).
            d = os.path.dirname(f)
            for n in os.listdir(os.path.join(src, d)):
                if n.endswith(".cpp"):
                    text = open(os.path.join(src, d, n), encoding="utf-8", errors="replace").read()
                    made = set(MAKE_MODULE_RE.findall(text))
                    if not made or made & wanted_modules:
                        todo.append((d + "/" + n, f))
        text = open(os.path.join(src, f), encoding="utf-8", errors="replace").read()
        for inc in INCLUDE_RE.findall(text) + DEFINE_INCLUDE_RE.findall(text):
            r = resolve(src, f, inc)
            if r:
                todo.append((r, f))
            else:
                external.setdefault(inc, f)
        for inc in ANGLE_INCLUDE_RE.findall(text):
            for d in UTIL_INCLUDE_DIRS:
                if os.path.isfile(os.path.join(util_root, d, inc)):
                    util_files.add(d + "/" + inc)
    return seen, parent, external, util_files


def git_describe(path):
    try:
        return subprocess.check_output(["git", "-C", path, "describe", "--tags", "--always"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bhuman", help="path to a BHumanCodeRelease checkout (coderelease2025)")
    ap.add_argument("--threads", default=None, help="threads.cfg to read (default: Config/Scenarios/Default)")
    ap.add_argument("--why", nargs="*", default=[], help="print the include chain that reaches these files")
    ap.add_argument("--dry-run", action="store_true", help="only print what would be vendored")
    args = ap.parse_args()

    src = os.path.join(args.bhuman, "Src")
    threads = args.threads or os.path.join(args.bhuman, "Config", "Scenarios", "Default", "threads.cfg")

    providers = [p for p in motion_providers(threads) if p not in EXCLUDED_PROVIDERS]
    modules = module_files(src)
    missing = [p for p in providers if p not in modules]
    if missing:
        sys.exit("Providers without a MODULE declaration: %s" % ", ".join(missing))

    files, parent, external, util_files = closure(src, [modules[p] for p in providers] + EXTRA_SEEDS, set(providers))

    for target in args.why:
        chain, f = [], target
        while f:
            chain.append(f)
            f = parent.get(f)
        print("why %s:\n  " % target + "\n  <- ".join(chain) if target in parent else "%s not reached" % target)

    # Linux platform implementations are selected by #ifdef, not reached by a
    # plain include of the generic header.
    platform_dir = os.path.join(src, "Libs", "Platform", "Linux")
    for f in sorted(os.listdir(platform_dir)):
        files.add("Libs/Platform/Linux/" + f)

    sources = sorted(f for f in files if f.endswith(".cpp"))
    print("%d providers, %d files, %d .cpp" % (len(providers), len(files), len(sources)))
    if external:
        print("Quoted includes not found inside Src/:")
        for inc, by in sorted(external.items()):
            print("  %-55s (first from %s)" % (inc, by))
    if args.dry_run:
        return

    if os.path.isdir(DEST):
        # Delete files first; folders that Windows/OneDrive/WSL keep open are
        # left in place (empty) instead of aborting.
        for root, _, names in os.walk(DEST):
            for n in names:
                os.remove(os.path.join(root, n))
        shutil.rmtree(DEST, ignore_errors=True)
    for f in sorted(files):
        target = os.path.join(DEST, "Src", f)
        os.makedirs(os.path.dirname(target), exist_ok=True)
        shutil.copy2(os.path.join(src, f), target)
    apply_patches(os.path.join(DEST, "Src"))
    for f in sorted(util_files):
        target = os.path.join(DEST, f)
        os.makedirs(os.path.dirname(target), exist_ok=True)
        shutil.copy2(os.path.join(args.bhuman, f), target)
    config_count = 0
    for pattern in CONFIG_ITEMS:
        for path in sorted(glob.glob(os.path.join(args.bhuman, "Config", pattern))):
            rel = os.path.relpath(path, os.path.join(args.bhuman, "Config")).replace(os.sep, "/")
            if not os.path.isfile(path) or rel in CONFIG_EXCLUDE:
                continue
            target = os.path.join(DEST, "Config", rel)
            os.makedirs(os.path.dirname(target), exist_ok=True)
            shutil.copy2(path, target)
            config_count += 1
    print("%d configuration files" % config_count)
    for f in ("License.md", "LicenseNaoDevils.txt", "CITATION.cff"):
        if os.path.isfile(os.path.join(args.bhuman, f)):
            shutil.copy2(os.path.join(args.bhuman, f), os.path.join(DEST, f))
    with open(os.path.join(DEST, "VERSION"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write("B-Human code release: %s\n" % git_describe(args.bhuman))
        fh.write("Vendored by tools/vendor_bhuman.py -- do not edit these files by hand.\n")
        fh.write("Patched for g++ 11: %s\n" % ", ".join(sorted(PATCHES)))

    out = os.path.join(PKG_DIR, "cmake", "bhuman_sources.cmake")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("# Generated by tools/vendor_bhuman.py -- do not edit by hand.\n")
        fh.write("# Motion-thread providers taken from B-Human:\n")
        for p in providers:
            fh.write("#   %s\n" % p)
        fh.write("set(BHUMAN_MOTION_SOURCES\n")
        for s in sources:
            fh.write('    "${BHUMAN_SRC_DIR}/%s"\n' % s)
        fh.write(")\n")
    print("Vendored into %s, source list in %s" % (DEST, out))


if __name__ == "__main__":
    main()
