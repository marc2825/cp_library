"""Record which C++ headers each verification runner compiled and ran.

`python3 -m tools.cp_tools.evidence <runner>... | --all` runs each runner with a
compiler wrapper. For every compile whose source file lives in the repository
(tests and examples, not the generated multi-translation-unit files or the
stdin-only standalone-include checks), the wrapper asks the compiler for the
included files (`-M`). When the runner passes, the receipt
`catalog/test_evidence/<runner>.json` stores the SHA-256 of the runner, its
`verify/<runner>/` files and every repository file those compiles used. The
feature catalog marks a C++ header `partially_tested` only while a receipt
that used it still matches every recorded hash.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

from .repository import ROOT, runners, write_json

__all__ = ["record_runner"]

EVIDENCE_DIR = ROOT / "catalog/test_evidence"
# Runners that compile no C++ (Python tools have their own receipt in catalog/test_evidence.json).
PYTHON_ONLY = {"generation", "development_records"}

_WRAPPER = r'''#!/usr/bin/env python3
import json, os, shlex, subprocess, sys, uuid
real = shlex.split(os.environ["CP_EVIDENCE_CXX"])
out = os.environ["CP_EVIDENCE_DEPS"]
repo = os.environ["CP_EVIDENCE_REPO"]
args = sys.argv[1:]
data = sys.stdin.buffer.read() if "-" in args else b""
sources = [a for a in args if a.endswith((".cpp", ".cc", ".cxx")) and not a.startswith("-")]
inside = [os.path.abspath(s) for s in sources if os.path.abspath(s).startswith(repo + os.sep)]
if inside and "-fsyntax-only" not in args and "-E" not in args:
    probe, skip = [], False
    for a in args:
        if skip:
            skip = False
            continue
        if a == "-o":
            skip = True
            continue
        if a.startswith(("-l", "-L", "-Wl,")) or a in ("-no-pie", "-pie", "-static"):
            continue
        probe.append(a)
    deps = subprocess.run(real + probe + ["-M"], input=data, capture_output=True)
    if deps.returncode == 0:
        text = deps.stdout.decode(errors="replace").replace("\\\n", " ")
        files = []
        for line in text.splitlines():
            if ":" in line:
                files += line.split(":", 1)[1].split()
        files = sorted({os.path.abspath(f) for f in files})
        with open(os.path.join(out, uuid.uuid4().hex + ".json"), "w") as fh:
            json.dump(files, fh)
sys.exit(subprocess.run(real + args, input=data).returncode)
'''


def _tracked(repo):
    """Files git tracks; untracked/ignored files (local Boost copies, build output) do not exist in CI."""
    listed = subprocess.run(["git", "ls-files", "-z"], cwd=repo, capture_output=True, check=True).stdout
    return {(repo / name).resolve() for name in listed.decode().split("\0") if name}


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def record_runner(name, compiler="g++", timeout=3600):
    """Run one runner through the wrapper and write its receipt; returns the receipt or None."""
    available = runners(ROOT)
    if name not in available:
        raise ValueError(f"unknown runner: {name}")
    repo = ROOT.parent.resolve()
    receipt_path = EVIDENCE_DIR / f"{name}.json"
    receipt_path.unlink(missing_ok=True)  # a failed run must not leave an old receipt
    with tempfile.TemporaryDirectory(prefix="cp-evidence-") as folder:
        folder = Path(folder)
        wrapper = folder / "cxx"
        wrapper.write_text(_WRAPPER)
        wrapper.chmod(0o755)
        deps = folder / "deps"
        deps.mkdir()
        env = dict(os.environ, CP_EVIDENCE_CXX=compiler, CP_EVIDENCE_DEPS=str(deps), CP_EVIDENCE_REPO=str(repo))
        script = ROOT / available[name]
        before = _sha(script)
        result = subprocess.run([sys.executable, str(script), "--compiler", str(wrapper)], cwd=ROOT, env=env,
                                capture_output=True, text=True, timeout=timeout)
        if result.returncode:
            raise RuntimeError(f"{name} failed; no receipt recorded\n{result.stdout[-2000:]}{result.stderr[-2000:]}")
        used = set()
        for path in deps.glob("*.json"):
            used.update(json.loads(path.read_text()))
    tracked = _tracked(repo)
    files = {Path(p).resolve() for p in used} & tracked
    files.add(script.resolve())
    if (ROOT / "verify" / name).is_dir():
        files.update(p.resolve() for p in (ROOT / "verify" / name).rglob("*") if p.resolve() in tracked)
    if _sha(script) != before:
        raise RuntimeError(f"{name}: runner changed during the run; no receipt recorded")
    sources = {p.relative_to(repo).as_posix(): _sha(p) for p in sorted(files)}
    headers = sorted(s for s in sources if s.startswith("ai_generated/") and s.endswith((".hpp", ".h")))
    receipt = {"schema_version": 1, "status": "passed", "runner": name,
               "command": f"python3 -m tools.cp_tools.evidence {name}",
               "headers": headers, "sources": sources,
               "scope": "Headers compiled into this runner's repository tests and examples, which then passed; partial coverage"}
    if not headers:
        return None
    write_json(receipt_path, receipt)
    return receipt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runner", nargs="*", help="runner names (verify/run_<name>.py)")
    parser.add_argument("--all", action="store_true", help="every runner that compiles C++")
    parser.add_argument("--compiler", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--no-catalog", action="store_true", help="do not regenerate the feature catalog")
    args = parser.parse_args(argv)
    names = sorted(set(runners(ROOT)) - PYTHON_ONLY) if args.all else args.runner
    if not names:
        parser.error("give runner names or --all")
    failed = []
    for name in names:
        try:
            receipt = record_runner(name, args.compiler)
            print(f"{name}: " + (f"{len(receipt['headers'])} headers" if receipt else "no repository C++ compiles; no receipt"), flush=True)
        except Exception as error:  # keep recording the others, report at the end
            failed.append(name)
            print(f"{name}: FAILED ({str(error).splitlines()[0]})", flush=True)
    if not args.no_catalog:
        from .feature_catalog import main as catalog_main
        catalog_main(["catalog", "--update"])
    if failed:
        print("failed: " + " ".join(failed), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
