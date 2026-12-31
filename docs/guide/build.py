#!/usr/bin/env python3
"""Builds the user guide page: guide.md + the commands and options hermes itself lists.

    docs/guide/build.py build/hermes out.html        (needs: pip install markdown)
"""
import datetime, html, re, subprocess, sys, tempfile, pathlib
import markdown

here = pathlib.Path(__file__).resolve().parent
hermes, out = pathlib.Path(sys.argv[1]).resolve(), pathlib.Path(sys.argv[2])
run = lambda *a, **k: subprocess.run([str(hermes), *a], capture_output=True, text=True, **k).stdout
esc = html.escape
commit = subprocess.run(["git", "log", "-1", "--format=%h", "--", "../../src", "../../gui", "../../apps", "../../include"], cwd=here, capture_output=True, text=True).stdout.strip()
version = run("--version").strip().splitlines()[0].replace("hermes ", "") + (f" ({commit})" if commit else "")

# GUI-only commands are not in the headless help; their text is in gui/app/app.cpp.
GUI_ONLY = {
    "ndr": ["ndr [on|off]", "Show only wires of nets with a non-default routing rule (at any zoom). Only in the GUI."],
    "panel": ["panel layers|inspector|console|stats on|off", "Show or hide a panel. Only in the GUI."],
    "select_box": ["select_box <x0> <y0> <x1> <y1> [add]", "Select what is shown and can be picked in a box (um), as Option/Alt-drag does. Only in the GUI."],
    "click": ["click <x> <y> [add]", "Click the design at x, y (um): selects what is there; add: as with Shift, adds it or takes it out. Only in the GUI."],
}
GROUPS = {
    "Steps": "place global_place legalize incremental_place fix_dense_spots global_route timing optimize layer_adherence qor flow run region",
    "Design and files": "open synth save write save_routes report results info layer_info via_types generate_vias",
    "Select and edit": "select selection find clear move delete wire_status undo",
    "View": "zoom layer layers heatmap heatmaps ndr panel select_box click screenshot settle",
    "Options": "options set reset read_options write_options",
    "Session and scripts": "help source echo wait cancel threads quit",
}
ALSO = {"wire_status": "fix freeze lock keep wires routes detailed global", "delete": "remove wires rip up unroute", "global_route": "router wires", "timing": "sta slack wns tns", "undo": "revert",
        "place": "placer placement", "optimize": "sizing buffering", "layer_adherence": "layers kept report", "save": "write export",
        "select": "multiple wildcard", "region": "box area", "qor": "quality congestion", "cancel": "stop abort", "quit": "exit close"}

def commands():
    got = {}
    with tempfile.TemporaryDirectory() as tmp:
        text = run("--no-gui", "--set", "track.user.enabled=false", "-c", "help", cwd=tmp)
        names = [l.split()[0] for l in text.splitlines() if re.match(r"[a-z_]+ .*", l) and not l.startswith("hermes>")]
        for name in names:
            t = run("--no-gui", "--set", "track.user.enabled=false", "-c", f"help {name}", cwd=tmp)
            lines = [l for l in t.splitlines() if l and not l.startswith(("hermes>", "[INFO"))]
            got[name] = lines
    return got

def options():
    with tempfile.TemporaryDirectory() as tmp:
        run("config", f"{tmp}/a.cfg", "--debug")
        text = pathlib.Path(f"{tmp}/a.cfg").read_text()
    area, desc, rows = "", [], []
    for l in text.splitlines():
        if m := re.match(r"# --- (.*?) -+$", l): area, desc = m[1], []
        elif m := re.match(r"# ([a-z]+(?:\.[a-z0-9_]+){2,}) = (.*)$", l): rows.append((area, m[1], m[2], " ".join(desc))); desc = []
        elif l.startswith("# "): desc.append(l[2:])
        elif not l.strip(): desc = []
    return rows

md = (here / "guide.md").read_text()
body = markdown.markdown(md, extensions=["tables", "fenced_code", "attr_list", "sane_lists"])
body = body.replace("<table>", '<div class="scroll"><table>').replace("</table>", "</table></div>")
flow = [("open", "LEF/DEF, Bookshelf or .hdb"), ("place", "Spread, legalize, shorten wires"), ("global_route", "Wires on layers and tracks"),
        ("timing", "Slack on the real routes"), ("optimize", "Size, buffer, assign layers"), ("save", "Design, reports, routes")]
fig = '<ol class="flow">' + "".join(f'<li{" class=o" if n == "optimize" else ""}><b>{n}</b>{t}</li>' for n, t in flow) + "</ol>"
body = body.replace("<p>The GUI opens with the design loaded.", fig + "<p>The GUI opens with the design loaded.", 1)

cmds = commands() | GUI_ONLY
known = {n for g in GROUPS.values() for n in g.split()}
if cmds.keys() - known: print("commands in no group:", sorted(cmds.keys() - known))
if known - cmds.keys(): print("not in this hermes:", sorted(known - cmds.keys()))
parts = ['<h2 id="command-list" k="all commands list reference">Command reference</h2><p>Every console command, with the help text of the program. '
         'Those that change the design wait for a running step, or are refused while one runs. Coordinates are microns.</p>']
for g, names in GROUPS.items():
    parts.append(f'<h3 id="cmds-{g.split()[0].lower()}">{g}</h3>')
    for n in names.split():
        if n not in cmds: continue
        usage, help_ = cmds[n][0], " ".join(l.strip() for l in cmds[n][1:])
        parts.append(f'<div class="item" id="cmd-{n.replace("_", "-")}" data-n="{n}" data-k="command" data-a="{ALSO.get(n, "")}"><h4>{esc(usage)}</h4><p>{esc(help_)}</p></div>')
opts = options()
parts.append('<h2 id="option-list" k="all options list reference defaults hermes.cfg">Option reference</h2><p>All user and debug options with their defaults. '
             'Set them in <code>hermes.cfg</code>, with <code>--set</code>, or with <code>set</code> in a session. See <a href="#options-how">Options</a>.</p>')
last = None
for area, name, val, desc in opts:
    if area != last: parts.append(f'<h3 id="opts-{re.sub("[^a-z]+", "-", area.lower()).strip("-")}">{esc(area)}</h3>'); last = area
    dbg = ".debug." in name
    parts.append(f'<div class="item" id="opt-{re.sub("[^a-z0-9]+", "-", name)}" data-n="{name}" data-k="{"debug option" if dbg else "option"}" data-a="{esc(name.replace(".", " ").replace("_", " "))}">'
                 f'<h4>{name} <em>= {esc(val)}</em></h4><p>{esc(desc)}{" <small>(debug)</small>" if dbg else ""}</p></div>')
body += "".join(parts)
nav = "".join(f'<a href="#{i}">{t}</a>' for i, t in re.findall(r'<h2 id="([\w-]+)"[^>]*>(.*?)</h2>', body))
page = (here / "template.html").read_text()
for k, v in {"@NAV@": nav, "@BODY@": body, "@VER@": esc(version), "@DATE@": datetime.date.today().strftime("%-d %B %Y")}.items(): page = page.replace(k, v)
ids = re.findall(r'\bid="([\w-]+)"', page); bad = {h for h in re.findall(r'href="#([\w-]+)"', page)} - set(ids)
assert not bad and len(ids) == len(set(ids)), (bad, [i for i in set(ids) if ids.count(i) > 1])
out.write_text(page); print(f"{out}: {len(cmds)} commands, {len(opts)} options, {len(page) // 1024} KB")
