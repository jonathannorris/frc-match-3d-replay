"""Which reading of a robot's type counts (build_teamlooks.py): python3 tests/types_test.py, with the main project beside this one."""
import json
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import build_teamlooks as b  # noqa: E402


def entry(kind, by="pipeline", sure="high"):
    return {"1": {"": {"type": kind, "by": by, "confidence": sure}}}


CASES = [  # photos, match video, described, the season's word, drawn as
    (entry("wide_net", "claude"), entry("turret"), False, "fixed", "wide_net"),
    ({}, entry("turret"), False, "fixed", "plain"),
    ({}, entry("turret"), False, "wide", "wide_clear"),
    ({}, entry("twin"), False, "turns", "twin"),
    ({}, entry("single"), False, "turns", "turret"),
    ({}, {}, False, "turns", "turret"),
    ({}, {}, False, None, "plain"),
    (entry("turret", "owner"), {}, False, "fixed", "turret"),
    (entry("turret", "owner"), {}, True, "fixed", "turret"),
    ({}, entry("wide_net"), True, "turns", None),
]
for photos, video, described, says, want in CASES:
    got = b.choose("1", "", [photos, video], described, says)
    assert (got and got[0]) == want, (photos, video, described, says, want, got)
# an unsure photo of one event does not hide the team's own photo, which backs a medium reading of the video
twin, seen = {"type": "twin", "by": "pipeline", "confidence": "medium"}, {"type": "twin", "by": "claude", "confidence": "medium"}
with tempfile.TemporaryDirectory() as d:
    (Path(d) / b.TYPE_FILES[0]).write_text(json.dumps({"1": {"default": seen, "events": {"2026x": {**seen, "confidence": "low"}}}}))
    (Path(d) / b.TYPE_FILES[1]).write_text(json.dumps({"1": {"default": twin, "events": {"2026x": twin}}}))
    assert b.choose("1", "2026x", b.type_files(Path(d)), False)[0] == "twin"
print(len(CASES) + 1, "cases fine")
