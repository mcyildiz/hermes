"""The contest tool's own checks (tools/contest/contest.py); no downloads."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools" / "contest"))
import contest  # noqa: E402


def case(tmp_path):
    """Two rows of 100 sites, 12 high, from y = 10. A 24-high macro m."""
    (tmp_path / "t.scl").write_text("UCLA scl 1.0\nNumRows : 2\n" + "".join(
        "CoreRow Horizontal\n Coordinate : %d\n Height : 12\n Sitewidth : 1\n Sitespacing : 1\n"
        " Siteorient : 1\n Sitesymmetry : 1\n SubrowOrigin : 0 NumSites : 100\nEnd\n" % y for y in (10, 22)))
    (tmp_path / "t.nodes").write_text(
        "UCLA nodes 1.0\nNumNodes : 4\nNumTerminals : 1\n a 4 12\n b 6 12\n m 40 24\n f 10 12 terminal\n")
    (tmp_path / "t.pl").write_text("UCLA pl 1.0\na 0 0 : N\nb 0 0 : N\nm 0 0 : N\nf 90 10 : N /FIXED\n")
    return tmp_path


def check(d, a="0 10", b="4 10", m="20 10", f="90 10"):
    sol = d / "sol.pl"
    lines = ["%s %s : N" % x for x in zip("abmf", (a, b, m, f)) if x[1]]
    sol.write_text("UCLA pl 1.0\n" + "\n".join(lines) + "\n")
    return contest.strict_legality(d, "t", sol)


def test_strict_legality(tmp_path):
    d = case(tmp_path)
    assert check(d) == {}
    assert check(d, b="3 10") == {"overlaps": 1}
    assert check(d, a="30 22") == {"overlaps": 1}       # Second row of the macro.
    assert check(d, b="86 10") == {"overlaps": 1}       # Over the fixed cell.
    assert check(d, a="0 11") .get("off row") == 1
    assert check(d, a="97 22") == {"outside the rows": 1}
    assert check(d, m="20 22") == {"outside the rows": 1}  # Its top is above the last row.
    assert check(d, f="89 10") == {"fixed cell moved": 1}
    assert check(d, a=None) == {"cells without a location": 1}


def test_movable_macros_are_not_fixed(tmp_path):
    d = case(tmp_path)
    sol = d / "sol.pl"
    sol.write_text("UCLA pl 1.0\nm 20 10 : N /FIXED\nf 90 10 : N /FIXED\n")
    lines = contest.without_extra_fixed(d, "t", sol, d / "out.pl").read_text().splitlines()
    assert "/FIXED" not in lines[1] and "/FIXED" in lines[2]


def test_density_score():
    legal = "ERROR SUMMARY\nType\tOccurrences\n0\t0\n1\t0\n2\t0\n3\t0\n"
    out = {"hpwl": (0, "Total HPWL: 2.0e+06"), "legal": (0, legal),
           "density": (0, "Scaled Overflow per bin: 5.0")}
    r = contest.placement_result("adaptec5", True, out, {})
    assert r["legal"] and abs(r["score"] - 2.1e6) < 1
    # The official script divides by zero when no bin is over the target.
    out["density"] = (255, "Congestion map construction is done\nIllegal division by zero at x line 1.")
    r = contest.placement_result("adaptec5", True, out, {})
    assert r["score"] == 2.0e6 and r["density_penalty_percent"] == 0
    assert not contest.placement_result("adaptec5", True, out, {"overlaps": 1})["legal"]
