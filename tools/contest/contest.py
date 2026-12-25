#!/usr/bin/env python3
"""Runs hermes on the public ISPD contest cases, scores the results with the
contests' own scripts and shows them next to the published results.

    contest.py list
    contest.py fetch ispd05/adaptec2 ispd08            # download cases and scripts
    contest.py run   ispd05/adaptec2 --hermes build/hermes
    contest.py run   ispd06 --profile default          # hermes' own defaults
    contest.py score ispd05/adaptec2 solution.pl       # any placer's result
    contest.py report                                  # everything scored so far

Suites: ispd05 (placement, wirelength), ispd06 (placement, wirelength and
density), ispd08 (global routing). Files go to ~/.hermes/contest, or
$HERMES_CONTEST_DIR, or --dir; nothing is written into the source tree.
Python standard library and perl only.
"""

import argparse
import gzip
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
import urllib.request
import zipfile
from collections import defaultdict
from pathlib import Path

try:
    import fcntl
except ImportError:  # Windows
    fcntl = None

WEB = "https://www.ispd.cc/contests/"
P05 = WEB + "05/ispd05-contest/"
P06 = WEB + "06/contest/"
R07 = WEB + "07/rcontest/benchmark/"
R08 = WEB + "08/benchmark/"

# The scoring scripts as they were read and checked; any other content is refused.
SCRIPTS = {
    "ispd05": [
        (P05 + "hpwl.pl.gz", "6f89fefe65ebe9f1ee962e6944583b0cc735241799473450e532dac055044821"),
        (P05 + "legal2.pl.gz", "d6219d3811c6e5ffb2265d81f08e17441bc574a008ca527aaffda520cb594028"),
    ],
    "ispd06": [
        (P06 + "hpwl.gz", "d812905134a1fb96265269cff69f264cbb90bf8a56c09c9ba929f4f1bb7293c8"),
        (P06 + "check_legality.gz", "c707bca851359bbdcd284b53dbb5b191b79a2862eef723a9a17b366468216dcf"),
        (P06 + "check_density_target.gz", "399643717f7aff468c01362f11f82e501c4b4196ca1a77ec2866e721aeb5937c"),
        (P06 + "check_density_target_for_nw1.gz", "8efde1c6e6c617f82356b0669b7c111fe39370fd6d0a48d3a19e5adaa4cad036"),
        (P06 + "transformed.list", "a387c3971a9ea13adfb03fbea730dc777cc5a7632d0fa015cede300a3f37c326"),
    ],
    "ispd08": [(WEB + "08/eval2008.zip", "a33fb66740ca89c53feef208e16a05f6f228d52ca31e4e5ea3c74a991d6cf58c")],
}

CASES = {
    "ispd05": {c: P05 + ("" if c in ("adaptec1", "adaptec3") else "benchmarks/") + c + ".tar.gz"
               for c in ("adaptec1", "adaptec2", "adaptec3", "adaptec4", "bigblue1", "bigblue2", "bigblue3", "bigblue4")},
    "ispd06": {c: P06 + c + ".tar.gz" for c in ["adaptec5"] + ["newblue%d" % i for i in range(1, 8)]},
    "ispd08": {
        "adaptec1": R07 + "adaptec1.capo70.3d.35.50.90.gr.gz",
        "adaptec2": R07 + "adaptec2.mpl60.3d.35.20.100.gr.gz",
        "adaptec3": R07 + "adaptec3.dragon70.3d.30.50.90.gr.gz",
        "adaptec4": R07 + "adaptec4.aplace60.3d.30.50.90.gr.gz",
        "adaptec5": R07 + "adaptec5.mfar50.3d.50.20.100.gr.gz",
        "bigblue1": R08 + "bigblue1.capo60.3d.50.10.100.gr.gz",
        "bigblue2": R08 + "bigblue2.mpl60.3d.40.60.60.gr.gz",
        "bigblue3": R08 + "bigblue3.aplace70.3d.50.10.90.m8.gr.gz",
        "bigblue4": R08 + "bigblue4.fastplace70.3d.80.20.80.gr.gz",
        "newblue1": R07 + "newblue1.ntup50.3d.30.50.90.gr.gz",
        "newblue2": R07 + "newblue2.fastplace90.3d.50.20.100.gr.gz",
        "newblue3": R07 + "newblue3.kraftwerk80.3d.40.50.90.gr.gz",
        "newblue4": R08 + "newblue4.mpl50.3d.40.10.95.gr.gz",
        "newblue5": R08 + "newblue5.ntup50.3d.40.10.100.gr.gz",
        "newblue6": R08 + "newblue6.mfar80.3d.60.10.100.gr.gz",
        "newblue7": R08 + "newblue7.kraftwerk70.3d.80.20.82.m8.gr.gz",
    },
}

# ISPD 2006 density targets.
TARGET = {"adaptec5": 0.5, "newblue1": 0.8, "newblue2": 0.9, "newblue3": 0.8,
          "newblue4": 0.5, "newblue5": 0.5, "newblue6": 0.8, "newblue7": 0.8}

# What hermes runs with, besides the density. "contest": what the contest
# scores and nothing else, the same for every case. "default": untouched.
PLACE_CONTEST = {
    "pl.user.padding_sites": "0",
    # Not timing_interval=0: with both feedback loops off the placer never
    # restarts its momentum and global placement diverges (adaptec2, 2026-12).
    "pl.user.timing_weight": "0",
    "pl.user.routability_interval": "0",
    "pl.user.detailed_placement": "true",
}

LEGAL_ROWS = 100  # Rows the legality script checks at a time (memory).


class ContestError(Exception):
    pass


# --- Files -------------------------------------------------------------------

def download(url, dest, sha=None, archives=None):
    """Fetches url to dest unless it is there; archives: a folder that may already hold it."""
    if not dest.exists():
        dest.parent.mkdir(parents=True, exist_ok=True)
        part = dest.with_name(dest.name + ".part")
        name = url.rsplit("/", 1)[1]
        have = next(iter(sorted(Path(archives).rglob(name))), None) if archives else None
        if have:
            print("copy  %s" % have)
            shutil.copyfile(have, part)
        else:
            print("fetch %s" % url)
            with urllib.request.urlopen(url, timeout=120) as r, open(part, "wb") as f:
                shutil.copyfileobj(r, f)
        part.replace(dest)
    if sha and hashlib.sha256(dest.read_bytes()).hexdigest() != sha:
        raise ContestError("%s is not the script that was checked (sha256 differs); not running it" % dest)
    return dest


def gunzip(src, dest):
    if not dest.exists():
        part = dest.with_name(dest.name + ".part")
        with gzip.open(src, "rb") as i, open(part, "wb") as o:
            shutil.copyfileobj(i, o)
        part.replace(dest)
    return dest


def fetch_scripts(root, suite):
    """Folder with the suite's scoring scripts, unpacked."""
    d = root / "scripts" / suite
    for url, sha in SCRIPTS[suite]:
        f = download(url, d / url.rsplit("/", 1)[1], sha)
        if f.suffix == ".gz":
            gunzip(f, f.with_suffix(""))
        elif f.suffix == ".zip" and not (d / "eval2008.pl").exists():
            with zipfile.ZipFile(f) as z:
                (d / "eval2008.pl").write_bytes(z.read("eval2008/eval2008.pl"))
    return d


def fetch_case(root, suite, case, archives=None):
    """Folder with the case's files, unpacked."""
    d = root / "cases" / suite / case
    url = CASES[suite][case]
    f = download(url, d / url.rsplit("/", 1)[1], archives=archives)
    if suite == "ispd08":
        gunzip(f, d / (case + ".gr"))
        return d
    if (d / (case + ".aux")).exists():
        return d
    with tarfile.open(f) as t:
        for m in t:
            name = os.path.basename(m.name)  # Only plain files, all into the case's folder.
            if not m.isfile() or not name.startswith(case + "."):
                continue
            with t.extractfile(m) as i:
                src = gzip.open(i, "rb") if name.endswith(".gz") else i
                out = d / (name[:-3] if name.endswith(".gz") else name)
                part = out.with_name(out.name + ".part")
                with open(part, "wb") as o:
                    shutil.copyfileobj(src, o)
                part.replace(out)
    if not (d / (case + ".aux")).exists():
        raise ContestError("%s has no %s.aux" % (f, case))
    return d


# --- Scoring -------------------------------------------------------------------

def perl(script, args, cwd):
    r = subprocess.run(["perl", str(script)] + [str(a) for a in args], cwd=cwd, stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, universal_newlines=True, errors="replace")
    return r.returncode, r.stdout


def find(pattern, text, what):
    m = re.search(pattern, text)
    if not m:
        raise ContestError("%s: no result from the contest's script:\n%s" % (what, text[-1500:]))
    return m


def bookshelf_lines(path):
    with open(path) as f:
        for line in f:
            w = line.split()
            if w and w[0] not in ("#", "UCLA") and not w[0].startswith("#"):
                yield w


def strict_legality(d, case, sol):
    """Overlaps, rows and die limits, checked exactly.

    The contest's script can miss overlaps: a row range left over from the
    previous object is used for objects that start at or below the first row
    it looks at. Returns {error: count}.
    """
    rows = {}
    height = y = None
    for w in bookshelf_lines(d / (case + ".scl")):
        if w[0] == "Coordinate":
            y = float(w[2])
        elif w[0] == "Height":
            height = float(w[2])
        elif w[0] == "Sitespacing":
            step = float(w[2])
        elif w[0] == "SubrowOrigin":
            rows.setdefault(y, []).append((float(w[2]), float(w[2]) + step * float(w[5])))
    base = min(rows)
    size = {}
    for w in bookshelf_lines(d / (case + ".nodes")):
        if w[0] not in ("NumNodes", "NumTerminals"):
            size[w[0]] = (float(w[1]), float(w[2]), len(w) > 3 and w[3].startswith("terminal"))
    fixed_at = {w[0]: (float(w[1]), float(w[2])) for w in bookshelf_lines(d / (case + ".pl")) if size[w[0]][2]}
    err = defaultdict(int)
    spans = defaultdict(list)
    seen = 0
    for w in bookshelf_lines(sol):
        x, y = float(w[1]), float(w[2])
        dx, dy, fixed = size[w[0]]
        seen += 1
        if fixed:
            err["fixed cell moved"] += fixed_at[w[0]] != (x, y)
            lo, hi = int((y - base) // height), int(-((base - y - dy) // height))
        else:
            r = (y - base) / height
            err["off row"] += r != int(r)
            lo, hi = int(r), int(-((base - y - dy) // height))
            for k in range(lo, hi):
                if not any(a <= x and x + dx <= b for a, b in rows.get(base + k * height, ())):
                    err["outside the rows"] += 1
                    break
        for k in range(lo, hi):
            spans[k].append((x, x + dx, fixed))
    err["cells without a location"] += len(size) - seen
    for v in spans.values():
        v.sort()
        end, end_fixed = float("-inf"), True      # Furthest right edge so far.
        move_end = float("-inf")                  # The same for movable cells only.
        for a, b, fixed in v:
            if a < (move_end if fixed else end) and b > a:
                err["overlaps"] += 1
            end = max(end, b)
            if not fixed:
                move_end = max(move_end, b)
    return {k: n for k, n in err.items() if n}


def without_extra_fixed(d, case, sol, dest):
    """Copies a .pl without "/FIXED" on nodes that the case calls movable.

    hermes fixes movable macros once they are legal, and its .pl says so; the
    contest's script would take that for a fixed block that moved.
    """
    fixed = {w[0] for w in bookshelf_lines(d / (case + ".nodes")) if len(w) > 3 and w[3].startswith("terminal")}
    with open(sol) as i, open(dest, "w") as o:
        for line in i:
            if "/FIXED" in line and line.split()[0] not in fixed:
                line = line.replace("/FIXED", "")
            o.write(line)
    return dest


def score_placement(root, suite, case, sol):
    d, s = fetch_case(root, suite, case), fetch_scripts(root, suite)
    nodes, pl, scl, nets = (d / (case + e) for e in (".nodes", ".pl", ".scl", ".nets"))
    six = suite == "ispd06"
    with tempfile.TemporaryDirectory(prefix="contest_") as tmp:
        sol = without_extra_fixed(d, case, sol, Path(tmp) / "solution.pl")
        out, strict = run_placement_scripts(s, d, case, sol, six, Path(tmp), (nodes, pl, scl, nets))
    return placement_result(case, six, out, strict)


def run_placement_scripts(s, d, case, sol, six, tmp, files):
    nodes, pl, scl, nets = files
    jobs = {
        "hpwl": (s / ("hpwl" if six else "hpwl.pl"), [nodes, pl, sol, nets]),
        "legal": (s / ("check_legality" if six else "legal2.pl"), [nodes, pl, sol, scl, LEGAL_ROWS]),
    }
    if six:
        nw1 = case == "newblue1"
        jobs["density"] = (s / ("check_density_target_for_nw1" if nw1 else "check_density_target"),
                           [nodes, sol, scl, TARGET[case]])
    out = {}

    def work(name, script, args):
        cwd = tmp / name  # The scripts write to, and one reads from, the current folder.
        cwd.mkdir()
        if name == "density" and case == "newblue1":
            shutil.copy(s / "transformed.list", cwd)
        out[name] = perl(script, args, cwd)

    threads = [threading.Thread(target=work, args=(k,) + v) for k, v in jobs.items()]
    for t in threads:
        t.start()
    strict = strict_legality(d, case, sol)
    for t in threads:
        t.join()
    return out, strict


def placement_result(case, six, out, strict):
    r = {"hpwl": float(find(r"Total HPWL: ([\d.e+]+)", out["hpwl"][1], "wirelength").group(1))}
    summary = find(r"ERROR SUMMARY.*\nType\s+Occurrences\n0\t(\d+)\n1\t(\d+)\n2\t(\d+)\n3\t(\d+)", out["legal"][1], "legality")
    r["official_errors"] = [int(x) for x in summary.groups()]
    r["strict_errors"] = strict
    r["legal"] = not strict
    r["score"] = r["hpwl"]
    if six:
        code, text = out["density"]
        m = re.search(r"Scaled Overflow per bin: ([\d.e+-]+)", text)
        if m:
            r["density_penalty_percent"] = float(m.group(1))
        elif "Illegal division by zero" in text and "Congestion map construction is done" in text:
            r["density_penalty_percent"] = 0.0  # The script divides by the number of bins over the target.
        else:
            find("(?!)", text, "density")
        r["density_target"] = TARGET[case]
        r["score"] = r["hpwl"] * (1 + r["density_penalty_percent"] / 100)
    return r


def score_routing(root, suite, case, sol):
    d, s = fetch_case(root, suite, case), fetch_scripts(root, suite)
    with tempfile.TemporaryDirectory(prefix="contest_") as tmp:
        # Short names: the script puts them into shell commands and Perl code.
        os.symlink((d / (case + ".gr")).resolve(), Path(tmp) / "in.gr")
        os.symlink(Path(sol).resolve(), Path(tmp) / "routes.txt")
        code, text = perl(s / "eval2008.pl", ["-H", "in.gr", "routes.txt"], tmp)
    m = re.search(r"in\.gr, routes\.txt\s+(\d+)\s+(\d+)\s+(\d+)", text)
    problems = re.findall(r"(?:ERROR|net \S+ pin).*", text)
    if not m:
        raise ContestError("the contest's script gave no result:\n" + text[-1500:])
    return {"total_overflow": int(m.group(1)), "max_overflow": int(m.group(2)), "wirelength": int(m.group(3)),
            "legal": code == 0 and not problems, "problems": len(problems), "first_problems": problems[:3]}


def score(root, suite, case, sol):
    return (score_routing if suite == "ispd08" else score_placement)(root, suite, case, sol)


# --- Running hermes ------------------------------------------------------------

def run_hermes(args, root, suite, case):
    d = fetch_case(root, suite, case, args.archives)
    out = root / "runs" / suite / case / args.name
    out.mkdir(parents=True, exist_ok=True)
    opts = {"track.user.enabled": "false"}
    if suite != "ispd08" and args.profile == "contest":
        opts.update(PLACE_CONTEST)
        opts["pl.user.density"] = str(TARGET.get(case, 1.0))
    for s in args.set:
        k, _, v = s.partition("=")
        opts[k] = v
    hermes = shutil.which(args.hermes) or args.hermes
    cmd = [str(Path(hermes).resolve())]
    if suite == "ispd08":
        sol = out / "routes.txt"
        cmd += [str(d / (case + ".gr"))]
        steps = "global_route; results; save_routes \"%s\"" % sol
    else:
        sol = out / (case + ".pl")
        cmd += [str(d / (case + ".aux"))]
        steps = "place; results; save \"%s\"" % sol
    cmd += ["--no-gui"]
    if args.threads:
        cmd += ["--threads", str(args.threads)]
    for k, v in opts.items():
        cmd += ["--set", "%s=%s" % (k, v)]
    cmd += ["-c", steps]
    if sol.exists():
        sol.unlink()  # Never score an older run's result.
    log = out / "hermes.log"
    t0 = time.time()
    with open(log, "w") as f:
        # An empty working folder: no hermes.cfg from the caller's.
        p = subprocess.Popen(cmd, cwd=out, stdin=subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT)
        _, status, usage = os.wait4(p.pid, 0)
        p.returncode = os.waitstatus_to_exitcode(status) if hasattr(os, "waitstatus_to_exitcode") else status
    wall = time.time() - t0
    if p.returncode or not sol.exists():
        raise ContestError("hermes failed on %s/%s, see %s" % (suite, case, log))
    rss = usage.ru_maxrss * (1 if sys.platform == "darwin" else 1024)
    return sol, {"wall_s": round(wall, 2), "cpu_s": round(usage.ru_utime + usage.ru_stime, 2),
                 "peak_mb": round(rss / 1e6), "threads": args.threads or "all", "options": opts}


# --- Results -------------------------------------------------------------------

def results_path(root):
    return root / "results.json"


def load_results(root):
    p = results_path(root)
    return json.loads(p.read_text()) if p.exists() else {}


def store(root, suite, case, name, result):
    with open(root / "results.lock", "w") as lock:
        if fcntl:
            fcntl.flock(lock, fcntl.LOCK_EX)  # Another contest.py may be storing its result.
        all_results = load_results(root)
        all_results.setdefault(suite, {}).setdefault(case, {})[name] = result
        part = results_path(root).with_suffix(".part")
        part.write_text(json.dumps(all_results, indent=1, sort_keys=True) + "\n")
        part.replace(results_path(root))


def published():
    return json.loads((Path(__file__).resolve().parent / "published.json").read_text())


def case_table(suite, case, ours):
    """Lines for one case: published results and hermes' runs, best first."""
    pub = published()[suite]
    rows = []
    lines = ["%s/%s" % (suite, case)]
    if suite == "ispd08":
        for t in pub["tables"]:
            for who, v in t["cases"].get(case, {}).items():
                rows.append((tuple(v[:3]), who, "%d s" % v[3], t["name"], True))
        for name, r in ours.items():
            rows.append(((r["total_overflow"], r["max_overflow"], r["wirelength"]), "hermes " + name,
                         "%.0f s" % r["run"]["wall_s"] if "run" in r else "-",
                         "this machine" if r["legal"] else "NOT VALID (%d problems)" % r["problems"], False))
        rows.sort(key=lambda r: r[0])
        lines.append("  %-26s %10s %8s %12s %9s  %s" % ("router", "overflow", "max", "wirelength", "time", ""))
        for (tof, mof, wl), who, tm, src, _ in rows:
            lines.append("%s %-26s %10d %8d %12d %9s  %s" % (" " if _ else ">", who, tof, mof, wl, tm, src))
        return lines
    unit = pub["unit"]
    for t in pub["tables"]:
        for who, v in t["cases"].get(case, {}).items():
            rows.append((v, who, "", t["name"], True))
    best = min(r[0] for r in rows) if rows else None
    for name, r in ours.items():
        extra = "density penalty %.2f%%  " % r["density_penalty_percent"] if "density_penalty_percent" in r else ""
        extra += "%.0f s" % r["run"]["wall_s"] if "run" in r else ""
        if any(r["official_errors"]):
            extra += "  the contest's script counts %d legality errors" % sum(r["official_errors"])
        rows.append((r["score"] / unit, "hermes " + name, extra,
                     "" if r["legal"] else "NOT LEGAL: %s" % r["strict_errors"], False))
    rows.sort(key=lambda r: r[0])
    lines.append("  %-26s %10s %9s" % ("placer", "score/1e6", "vs best"))
    for v, who, extra, src, is_pub in rows:
        lines.append("%s %-26s %10.2f %9s  %s" % (" " if is_pub else ">", who, v,
                                                  "%+.1f%%" % (100 * (v / best - 1)) if best else "-",
                                                  "  ".join(x for x in (src, extra) if x)))
    return lines


def report(root, wanted=None):
    res = load_results(root)
    for suite in sorted(res):
        cases = [c for c in CASES[suite] if c in res[suite] and (not wanted or (suite, c) in wanted)]
        for c in cases:
            print("\n".join(case_table(suite, c, res[suite][c])) + "\n")
        if cases:
            for t in published()[suite]["tables"]:
                print("%s: %s\n  %s" % (t["name"], t["note"], t["source"]))
            print("Published times are from other machines; they say nothing about hermes' speed.\n")


# --- Command line ----------------------------------------------------------------

def parse_cases(items):
    out = []
    for it in items:
        suite, _, case = it.partition("/")
        if suite not in CASES or (case and case not in CASES[suite]):
            raise ContestError("unknown case '%s' (see 'contest.py list')" % it)
        out += [(suite, case)] if case else [(suite, c) for c in CASES[suite]]
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", default=os.environ.get("HERMES_CONTEST_DIR", str(Path.home() / ".hermes" / "contest")),
                    help="where downloads, runs and results go")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="suites and cases")
    for name, text in (("fetch", "download cases and scoring scripts"), ("run", "run hermes, score, compare")):
        p = sub.add_parser(name, help=text)
        p.add_argument("cases", nargs="+", metavar="SUITE[/CASE]")
        p.add_argument("--archives", help="folder that may already hold the contest's archives")
        if name == "run":
            p.add_argument("--hermes", default="hermes", help="the hermes program")
            p.add_argument("--profile", choices=("contest", "default"), default="contest",
                           help="contest: density target of the contest, no padding, wirelength only; default: hermes as it is")
            p.add_argument("--name", help="name of the run in the results (default: the profile)")
            p.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="a hermes option")
            p.add_argument("--threads", type=int, default=0)
    p = sub.add_parser("score", help="score a finished placement (.pl) or routes file")
    p.add_argument("case", metavar="SUITE/CASE")
    p.add_argument("solution")
    p.add_argument("--name", help="also keep it in the results under this name")
    p = sub.add_parser("report", help="all results so far next to the published ones")
    p.add_argument("cases", nargs="*", metavar="SUITE[/CASE]")
    args = ap.parse_args(argv)
    root = Path(args.dir).expanduser().resolve()

    if args.cmd == "list":
        for suite, cases in CASES.items():
            print("%s: %s" % (suite, " ".join(cases)))
    elif args.cmd == "fetch":
        for suite, case in parse_cases(args.cases):
            fetch_scripts(root, suite)
            print(fetch_case(root, suite, case, args.archives))
    elif args.cmd == "run":
        args.name = args.name or args.profile
        if not re.fullmatch(r"[\w.+-]+", args.name) or args.name.startswith("."):
            raise ContestError("--name may have letters, digits, '_', '.', '+' and '-'")
        failed = 0
        for suite, case in parse_cases(args.cases):
            try:
                fetch_scripts(root, suite)
                sol, info = run_hermes(args, root, suite, case)
                r = score(root, suite, case, sol)
                r["run"] = info
                store(root, suite, case, args.name, r)
                print("\n".join(case_table(suite, case, load_results(root)[suite][case])) + "\n", flush=True)
            except ContestError as e:
                failed += 1
                print("contest.py: %s" % e, file=sys.stderr, flush=True)
        return 1 if failed else 0
    elif args.cmd == "score":
        (suite, case), = parse_cases([args.case]) if "/" in args.case else [(None, None)]
        if not suite:
            raise ContestError("score needs SUITE/CASE")
        r = score(root, suite, case, args.solution)
        print(json.dumps(r, indent=1))
        if args.name:
            store(root, suite, case, args.name, r)
    else:
        report(root, set(parse_cases(args.cases)) if args.cases else None)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ContestError, OSError) as e:
        sys.exit("contest.py: %s" % e)
