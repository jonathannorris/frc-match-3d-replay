#!/usr/bin/env python3
"""Build the compact replay file of a match, for the stand-alone page (index.html), from the match's site files.

    python3 build_data.py --fetch 2026onwat_qm5           # download a match from frcscout.app, then build it
    python3 build_data.py 2026onwat_qm5 --check           # build one that is already in data/site
    python3 build_data.py 2026onwat_qm27 --site data/sample    # the sample match
    python3 build_data.py --site ../frc-vision-scout/data/dashboard --all     # every match of your own export

Reads:   <site>/<match>/frames.json, meta.json, <site>/field.json and <site>/replay3d/team_types.json (default <site>: data/site)
Writes:  data/<match>.json, data/field.json; with --fetch also the files above in data/site

Which robots are low enough for the trench (team_types.json) is worked out by the main project over all matches
(frc-vision-scout, src/frc_vision_scout/robot_sizes.py). A team that is not in the file is drawn tall.

Standard library only. Positions stay in field metres (WPILib blue-origin frame, see field_geometry.py),
written as centimetre integers; the per-frame robot tracks are delta-encoded.

What goes in (all measured by the pipeline, nothing invented here):
  tracks     per robot and video frame from tracks_f0: x, y (cm, deltas), estimated (coasted) runs, speed (10 Hz),
             and, when the export has id_state, how sure the name is (ids: run-length pairs, C / P / U / -)
  shooting   per robot: frame runs inside a detected launch burst
  launches   detected flights that leave a robot or a human player: launch / end frame, source, whether the
             software attributed it to that source alone, target (h = own hub, p = pass, u = unknown), fitted
             launch and landing point, confidence. Flights the pipeline calls hub exits or flagged as
             "robots disabled" are left out (they are not launches).
  overlay    the broadcast score bar as change points (clock, phase, shift, scores, fuel counters, hub arrows)
  headings   per robot, where the export has them: measured headings on their own frame grid
  fuel       per robot running fuel estimate [frame, est, low, high] as change points
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "data"
SRC = OUT / "site"        # --site sets another folder
SITE = "https://frcscout.app/data/"
MATCH = re.compile(r"\d{4}[a-z0-9]+_[a-z0-9]+")
SLOTS = ["R1", "R2", "R3", "B1", "B2", "B3"]
OVERLAY_KEYS = ["timer_s", "phase", "shift_num", "shift_timer_s", "red_score", "blue_score", "red_fuel",
                "blue_fuel", "red_fuel_target", "blue_fuel_target", "red_arrow", "blue_arrow"]
TGT = {"own_hub": "h", "pass": "p", "unknown": "u"}
LANE_M = 1.40            # robot centre within this of the guardrail = under the arm (arm span 50.34 in = 1.28 m)
DET_MIN = 0.6            # share of detected frames in the crossing +-5 frames


def red_on_right(frames: dict, meta: dict) -> bool:
    """Whether the video shows red on its right: js/sitedata.js redOnRight, the same rule and the same numbers."""
    pts = [(x, u) for t in (frames.get("tracks") or {}).values()
           for x, u in list(zip(t.get("x") or [], t.get("u") or []))[::5] if x is not None and u is not None]
    n = len(pts)
    if n >= 200:
        sx, su = sum(x for x, _ in pts), sum(u for _, u in pts)
        vx, vu = n * sum(x * x for x, _ in pts) - sx * sx, n * sum(u * u for _, u in pts) - su * su
        if vx > 0 and vu > 0:
            r = (n * sum(x * u for x, u in pts) - sx * su) / math.sqrt(vx * vu)
            if abs(r) >= 0.5:
                return r > 0
    return (meta.get("broadcast") or {}).get("bar_swap") is True


def trench_passes(field: dict, x: list, y: list, st: str, a: int, b: int) -> list[tuple]:
    """Trench passes in frames a..b-1 of one track: (first frame index, frames under, detected share, lane)."""
    W = field["width"]
    out = []
    for e in field["elements"]:
        if e["kind"] != "trench":
            continue
        xs = [p[0] for p in e["poly"]]
        far = min(p[1] for p in e["poly"]) < 0.1
        x0, x1 = min(xs), max(xs)
        def lane(v: float) -> bool:
            return v < LANE_M if far else v > W - LANE_M
        i = a
        while i < b:
            if not (x0 <= x[i] <= x1):
                i += 1
                continue
            j = i
            while j + 1 < b and x0 <= x[j + 1] <= x1:
                j += 1
            if i - 1 >= a and j + 1 < b:
                xa, xb = x[i - 1], x[j + 1]
                through = (xa < x0 and xb > x1) or (xa > x1 and xb < x0)
                if through and all(lane(y[k]) for k in range(i - 1, j + 2)):
                    w0, w1 = max(a, i - 5), min(b, j + 6)
                    det = sum(1 for k in range(w0, w1) if st[k] == "d") / (w1 - w0)
                    if det >= DET_MIN:
                        out.append((i, j - i + 1, round(det, 2), "far" if far else "near"))
            i = j + 1
    return out


def fetch(match: str) -> None:
    """The match's two files, the field and the robot sizes from the public site into SRC."""
    for name in (f"{match}/frames.json", f"{match}/meta.json", "field.json", "replay3d/team_types.json"):
        ask = urllib.request.Request(SITE + name, headers={"User-Agent": "frc-match-3d-replay"})
        with urllib.request.urlopen(ask, timeout=120) as answer:
            body = answer.read()
        (SRC / name).parent.mkdir(parents=True, exist_ok=True)
        (SRC / name).write_bytes(body)
        print(f"{SRC / name}: {len(body) / 1024:.0f} kB")


def runs(s: str, ch: str, offset: int = 0) -> list[list[int]]:
    """[[start, endExclusive], ...] of the runs of character ch in s (indices + offset)."""
    out, a = [], -1
    for i, c in enumerate(s):
        if c == ch and a < 0:
            a = i
        elif c != ch and a >= 0:
            out.append([a + offset, i + offset])
            a = -1
    if a >= 0:
        out.append([a + offset, len(s) + offset])
    return out


def rle(s: str) -> list[list]:
    """[[char, length], ...]: the runs of s in order ("" gives [])."""
    out: list[list] = []
    for c in s:
        if out and out[-1][0] == c:
            out[-1][1] += 1
        else:
            out.append([c, 1])
    return out


def deltas(vals: list[float]) -> list[int]:
    out, prev = [], 0
    for v in vals:
        c = int(round(v * 100))
        out.append(c - prev)
        prev = c
    return out


def alliance_of(src: str) -> str:
    if src.startswith("HP_"):
        return src[3:]
    return "red" if src[0] == "R" else "blue"


def build(match: str, types: dict | None = None) -> dict:
    d = SRC / match
    fr = json.loads((d / "frames.json").read_text())
    me = json.loads((d / "meta.json").read_text())
    f0 = fr["tracks_f0"]
    field = json.loads((SRC / "field.json").read_text())
    tt = (types or {}).get("teams", {})
    out: dict = {
        "v": 1, "id": match, "event": me.get("event_key"), "fps": fr["fps"], "frames": fr["frames"], "f0": f0,
        "label": (me.get("tba") or {}).get("label") or match.split("_")[-1],
        "events": me.get("events", {}), "final": me.get("final"), "shifts": [[s["frame"], s["shift"]] for s in me.get("shift_changes", [])],
    }
    # the match window (meta.match_window): where the match ends and how the score bar was read up to the buzzer; the
    # replay shows the match's final values from that last frame on. Only added when the site has it (as sitedata.js)
    if me.get("match_window"):
        out["match_window"] = me["match_window"]
    # measured headings (frames.json headings), as they are; only added when the export has them (as sitedata.js)
    if fr.get("headings"):
        out["headings"] = fr["headings"]
    # the side the video is filmed from (only written when red is on the right)
    if red_on_right(fr, me):
        out["red_right"] = True
    tba = me.get("tba") or {}
    off = {}
    for al in ("red", "blue"):
        t = tba.get(al) or {}
        o = (me.get("official") or {}).get(al) or {}
        off[al] = {"score": t.get("score"), "auto_fuel": o.get("auto"), "teleop_fuel": o.get("teleop"),
                   "fuel": (t.get("hub") or {}).get("totalCount")}
    out["official"] = off
    out["robots"] = {}
    for s in SLOTS:
        r = (me.get("robots") or {}).get(s) or {}
        chk = ((me.get("identity_check") or {}).get(r.get("alliance") or "") or {}).get("needs_check", False)
        ty = tt.get(str(r.get("team"))) or {}
        out["robots"][s] = {"team": r.get("team"), "alliance": r.get("alliance") or ("red" if s[0] == "R" else "blue"),
                            "id": r.get("identity_method") or ("bumper_read" if r.get("team") else None),
                            "check": bool(chk), "type": ty.get("type", "tall"),
                            "type_ev": [ty.get("matches_with_pass", 0), ty.get("matches", 0)]}
    # ---- tracks
    tr = {}
    for s in SLOTS:
        t = fr["tracks"][s]
        n = len(t["x"])
        xs, ys = list(t["x"]), list(t["y"])
        # hold the last value over any null (none in the files checked; kept safe)
        for arr in (xs, ys):
            last = next((v for v in arr if v is not None), 0.0)
            for i, v in enumerate(arr):
                if v is None:
                    arr[i] = last
                else:
                    last = v
        sp = [int(round((v or 0) * 100)) for v in t["sp"][::3]]
        status = t["status"]
        # seen in an alliance camera (tracks[slot].pos_state, indexed like status; "v" counts as seen): as sitedata.js,
        # the estimated runs come from pos_state when the export has it, and the "v" runs are carried as view
        pos = t.get("pos_state")
        pos = pos if isinstance(pos, str) and len(pos) == len(status) else None
        tr[s] = {"n": n, "x": deltas(xs), "y": deltas(ys), "est": runs(pos or status, "c", f0),
                 "gap": runs(status, "-", f0), "sp": sp}
        if pos:
            tr[s]["view"] = runs(pos, "v", f0)
        # how sure the name is, per frame (tracks[slot].id_state, indexed like status): run-length pairs of the raw
        # string, as sitedata.js. Only added when the export has it
        ids = t.get("id_state")
        if isinstance(ids, str) and len(ids) == len(status):
            tr[s]["ids"] = rle(ids)
        ev = me.get("events") or {}
        a = max(1, (ev.get("match_start") or f0) - f0)
        b = min(n - 1, (ev.get("match_end") or (f0 + n)) - f0 + 1)
        out["robots"][s]["trench_passes"] = [[i + f0, k] for i, k, _, _ in trench_passes(field, xs, ys, status, a, b)]
    out["tracks"] = tr
    out["shooting"] = {s: runs(fr["shooting"][s], "1") for s in SLOTS} if fr.get("shooting") else {}
    # ---- launches
    F = fr["launches"]["fields"]
    rows = []
    skipped = {}
    for r in fr["launches"]["rows"]:
        o = dict(zip(F, r))
        why = o.get("unassigned_reason") or ""
        best = o.get("best_slot") or ""
        if why in ("hub_exit", "robots_disabled") or best.startswith("HUBX") or not best:
            skipped[why or best or "none"] = skipped.get(why or best or "none", 0) + 1
            continue
        src = o["slot"] or best
        att = 1 if (o["slot"] or why == "human_player") else 0
        def cm(v):
            return None if v is None or (isinstance(v, float) and math.isnan(v)) else int(round(v * 100))
        rows.append([o["launch_frame"], o["end_frame"], src, att, TGT.get(o["target"], "u"),
                     cm(o["launch_x"]), cm(o["launch_y"]), cm(o["land_x"]), cm(o["land_y"]), round(o["conf"] or 0, 2)])
    rows.sort(key=lambda r: r[0])
    out["launches"] = {"fields": ["launch_frame", "end_frame", "src", "attributed", "target", "launch_x_cm",
                                  "launch_y_cm", "land_x_cm", "land_y_cm", "conf"], "rows": rows,
                       "left_out": skipped}
    out["overlay"] = {k: fr["overlay"][k] for k in OVERLAY_KEYS if k in fr.get("overlay", {})}
    out["fuel"] = {}
    for s in SLOTS:
        st = (fr.get("fuel") or {}).get(s) or []
        out["fuel"][s] = [[f, *v] if v else [f, None, None, None] for f, v in st]
    return out


def check(m: dict) -> list[str]:
    """Data-path sanity: robots inside the field, launches near their robot, hub shots by alliance."""
    field = json.loads((SRC / "field.json").read_text())
    L, W = field["length"], field["width"]
    msgs = []
    pos = {}
    for s, t in m["tracks"].items():
        x = y = 0
        xs, ys = [], []
        for dx, dy in zip(t["x"], t["y"]):
            x += dx; y += dy
            xs.append(x / 100); ys.append(y / 100)
        pos[s] = (xs, ys)
        out = sum(1 for a, b in zip(xs, ys) if not (-0.1 <= a <= L + 0.1 and -0.1 <= b <= W + 0.1))
        msgs.append(f"{s} team {m['robots'][s]['team']}: x {min(xs):.2f}-{max(xs):.2f} y {min(ys):.2f}-{max(ys):.2f}, "
                    f"{out} frames outside the field, estimated frames {sum(b - a for a, b in t['est'])}/{t['n']}")
    f0 = m["f0"]
    dist = {True: [], False: []}
    tg = {}
    for r in m["launches"]["rows"]:
        lf, ef, src, att, tgt = r[:5]
        al = alliance_of(src)
        tg[(al, "HP" if src.startswith("HP") else "robot", tgt)] = tg.get((al, "HP" if src.startswith("HP") else "robot", tgt), 0) + 1
        if src in pos and r[5] is not None:
            i = lf - f0
            if 0 <= i < len(pos[src][0]):
                dist[bool(att)].append(math.hypot(pos[src][0][i] - r[5] / 100, pos[src][1][i] - r[6] / 100))
    for k, v in dist.items():
        v.sort()
        if v:
            msgs.append(f"fitted launch point vs {'attributed' if k else 'most likely (unattributed)'} robot: n={len(v)} "
                        f"median {v[len(v) // 2]:.2f} m, p90 {v[int(len(v) * 0.9)]:.2f} m, max {v[-1]:.2f} m "
                        f"(the replay launches from the robot itself)")
    msgs.append("launches by (alliance, source, target): " + ", ".join(f"{k}={v}" for k, v in sorted(tg.items())))
    msgs.append(f"left out (not launches): {m['launches']['left_out']}")
    return msgs


def main() -> int:
    global SRC
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("matches", nargs="*", help="Blue Alliance match keys, e.g. 2026onwat_qm27")
    ap.add_argument("--fetch", action="store_true", help="download the named matches from frcscout.app first")
    ap.add_argument("--all", action="store_true", help="every match folder in the site folder")
    ap.add_argument("--check", action="store_true", help="print data-path sanity checks")
    ap.add_argument("--site", type=Path, default=SRC, help="folder with the site's match files (default: data/site)")
    ap.add_argument("--out", type=Path, default=OUT, help="output folder (default: data/ next to this script)")
    a = ap.parse_args()
    out_dir = a.out
    if a.fetch and a.site != SRC:
        ap.error("--fetch writes to data/site only; leave --site out")
    SRC = a.site
    bad = [m for m in a.matches if not MATCH.fullmatch(m)]
    if bad:
        ap.error(f"not a match key: {', '.join(bad)}")
    for m in a.matches if a.fetch else []:
        fetch(m)
    matches = sorted(p.name for p in SRC.iterdir() if (p / "frames.json").exists()) if a.all else a.matches
    if not matches:
        ap.error("name a match (e.g. 2026onwat_qm27) or use --all")
    out_dir.mkdir(parents=True, exist_ok=True)
    types_path = SRC / "replay3d" / "team_types.json"
    types = json.loads(types_path.read_text()) if types_path.exists() else {}
    fld = json.loads((SRC / "field.json").read_text())
    fld.pop("style", None)
    (out_dir / "field.json").write_text(json.dumps(fld, separators=(",", ":")))
    for mid in matches:
        m = build(mid, types)
        p = out_dir / f"{mid}.json"
        p.write_text(json.dumps(m, separators=(",", ":")))
        print(f"{p}: {p.stat().st_size / 1024:.0f} kB, {len(m['launches']['rows'])} launches")
        if a.check:
            for line in check(m):
                print("  " + line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
