"""Random include graphs: bundle.py output against the real C preprocessor.

Each case writes a small tree of headers (#pragma once, whole-file guards,
partial guards and unguarded X-macro headers; quoted includes through the
header's own folder, ../ and the -I root, angle includes through -I) with
macro definitions, #undef and nested conditions. The original source is
preprocessed with -I, the bundled source without it; the token streams must
be equal. In graphs without conditions every guarded header must be expanded
at most once.
"""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.cp_tools.bundle import Bundler, BundleError  # noqa: E402
from tools.cp_tools.random_data import Random  # noqa: E402

GUARDS = ("once", "classic", "partial", "none")
# Spellings of a quoted include that bundle.py must still recognise.
INCLUDE_FORMS = ('#include "{}"', '  #  include "{}"  // note', '#include "{}" /* note */')


def condition(rng, macros):
    a, b = rng.choice(macros), rng.choice(macros)
    return rng.choice((f"#ifdef {a}", f"#ifndef {a}", f"#if defined({a}) && !defined({b})",
                       f"#if defined({a}) || V_{b} > 1", "#if 0", "#if 1"))


def make_case(rng, plain):
    """plain: no conditions and no partial guards, so every include is unconditional."""
    count = rng.integer(1, 7)
    folders = ["a", "b", "a/c"]
    guards = [g for g in GUARDS if not plain or g != "partial"]
    files = [(f"{rng.choice(folders)}/h{i}.hpp", rng.choice(guards)) for i in range(count)]
    macros = [f"M{k}" for k in range(4)]
    guarded = {i for i, (_, guard) in enumerate(files) if guard in ("once", "classic")}

    def reference(src, dst):
        """A quoted/angle include of files[dst] written from folder src (None: main.cpp)."""
        target = files[dst][0]
        forms = [f'#include <{target}>', f'#include "{target}"']
        if src is not None:
            # Relative to the including header's folder (e.g. h1.hpp, c/h2.hpp, ../../b/h3.hpp).
            forms.append(f'#include "{os.path.relpath(target, Path(files[src][0]).parent)}"')
        line = rng.choice(forms)
        if line.startswith('#include "') and rng.below(3) == 0:
            name = line[len('#include "'):-1]
            line = rng.choice(INCLUDE_FORMS).format(name)
        return line

    def body(src, depth=0):
        lines = []
        for _ in range(rng.integer(1, 6)):
            kind = rng.below(7)
            if kind == 0:
                lines.append(f"#define {rng.choice(macros)}")
            elif kind == 1:
                lines.append(f"#define V_{rng.choice(macros)} {rng.integer(0, 3)}")
            elif kind == 2:
                lines.append(f"#undef {rng.choice(macros)}")
            elif kind in (3, 4):
                # Forward edges, plus back edges s -> t only when every header in [t, s] is guarded:
                # then every cycle consists of guarded headers (bundle rejects unguarded cycles).
                low = 0 if src is None else src + 1
                targets = list(range(low, count))
                if src is not None:
                    targets += [t for t in range(src + 1) if all(k in guarded for k in range(t, src + 1))]
                if targets:
                    lines.append(reference(src, rng.choice(targets)))
            elif kind == 5 and depth < 2 and not plain:
                lines.append(condition(rng, macros))
                lines.extend(body(src, depth + 1))
                if rng.below(2):
                    lines.append("#else")
                    lines.extend(body(src, depth + 1))
                lines.append("#endif")
            else:
                tag = "main" if src is None else f"h{src}"
                lines.append(f"tok_{tag}_{rng.integer(0, 99)} V_{rng.choice(macros)} {rng.choice(macros)}")
        return lines

    texts = {}
    for i, (name, guard) in enumerate(files):
        inner = body(i)
        if guard == "once":
            text = ["// leading comment", "#pragma once", *inner]
        elif guard == "classic":
            text = ["/* leading comment */", f"#ifndef H{i}_GUARD", f"#define H{i}_GUARD", *inner, "#endif  // guard"]
        elif guard == "partial":
            text = [f"#ifndef H{i}_GUARD", f"#define H{i}_GUARD", *inner, "#endif", f"trail_h{i}"]
        else:
            text = inner
        texts[name] = "\n".join(text) + "\n"
    texts["main.cpp"] = "\n".join(body(None)) + "\n"
    return texts


def preprocess(compiler, source, cwd, include):
    result = subprocess.run([*compiler, "-E", "-P", "-x", "c++", *include, source], cwd=cwd,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if result.returncode:
        raise RuntimeError(f"preprocessor failed:\n{result.stderr}")
    return result.stdout.split()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--cases", type=int, default=300)
    parser.add_argument("--seed", type=int, default=2026)
    args = parser.parse_args()
    compiler = shlex.split(args.compiler)
    rng = Random(args.seed)
    stats = {"repeated": 0, "cycles": 0, "plain": 0}
    with tempfile.TemporaryDirectory(prefix="cp-bundle-random-") as folder:
        for case in range(args.cases):
            work = Path(folder) / f"case{case}"
            plain = rng.below(4) == 0
            texts = make_case(rng, plain)
            for name, text in texts.items():
                path = work / ("inc" if name != "main.cpp" else "") / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text)
            previous = Path.cwd()
            os.chdir(work)
            try:
                bundler = Bundler([work, work / "inc"])
                flat = bundler.expand(work / "main.cpp")
            except BundleError as exc:
                raise AssertionError(f"case {case}: unexpected BundleError {exc}\n{texts}") from exc
            finally:
                os.chdir(previous)
            (work / "flat.cpp").write_text(flat)
            original = preprocess(compiler, "main.cpp", work, ["-I", "inc"])
            bundled = preprocess(compiler, "flat.cpp", work, [])
            assert original == bundled, f"case {case}: token streams differ\n{texts}\n--- flat ---\n{flat}"
            if plain:
                # Every include is unconditional: a guarded header is expanded once at most.
                stats["plain"] += 1
                for name in texts:
                    if name != "main.cpp" and ("#pragma once" in texts[name] or "_GUARD" in texts[name]):
                        assert flat.count(f"// begin: {Path(name).name}\n") <= 1, \
                            f"case {case}: {name} expanded twice\n{texts}\n--- flat ---\n{flat}"
            stats["cycles"] += "// guarded cycle:" in flat
            stats["repeated"] += any(flat.count(f"// begin: {Path(n).name}\n") > 1 for n in texts if n != "main.cpp")
    print(f"bundle random: {args.cases} include graphs equal to the preprocessor "
          f"({stats['cycles']} with guarded cycles, {stats['repeated']} with repeated headers; "
          f"{stats['plain']} unconditional graphs expand each guarded header once)", flush=True)


if __name__ == "__main__":
    main()
