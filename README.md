# FRC match 3D replay

A 3D replay of FIRST Robotics Competition matches (2026, REBUILT) that runs in the browser, on a phone too. The robots drive where the
broadcast video saw them; the fuel they score and pass is simulated around that. It is the 3D field view of [frcscout.app](https://frcscout.app).

<p>
  <img src="docs/images/red2-station.jpg" width="32%" alt="The replay from the Red 2 driver station during teleop, fuel flying into the red hub">
  <img src="docs/images/follow-robot.jpg" width="32%" alt="The replay following one red robot, with the score bar and a card with its speed and estimated fuel">
  <img src="docs/images/top-down.jpg" width="32%" alt="The replay seen from above during autonomous, with the fuel spread over the middle of the field">
</p>

*Qualification 75 at the Ontario provincials: from a driver station, following a robot, and from above.*

The match data comes from [FRC Vision Scout](https://github.com/jonathannorris/frc-vision-scout), which finds the robots and the fuel in
the video. This repository only draws it, and grew inside that one until 29 December 2026.

## Try it

A sample match is included (Qualification 27 at Waterloo). Nothing to install, but the page needs an internet connection for three.js:

```sh
python3 -m http.server 8790 --bind 127.0.0.1     # then open http://127.0.0.1:8790/
```

Any other match on the site, by its Blue Alliance key:

```sh
python3 build_data.py --fetch 2026onwat_qm5      # then open http://127.0.0.1:8790/?match=2026onwat_qm5
```

## Put it in a page

Plain ES modules, no build step. Give `mount()` an empty element with a size, and the match's files:

```js
import { mount } from "./js/replay.js";

const replay = await mount(document.getElementById("field"), {
  matchId: "2026onwat_qm27",
  siteData: { frames: "data/sample/2026onwat_qm27/frames.json", meta: "data/sample/2026onwat_qm27/meta.json" },
  field: "data/sample/field.json",
  teamTypes: "data/sample/replay3d/team_types.json",
});
replay.seek(42);            // seconds from the start of the match
replay.select("R2");        // follow a robot
```

It lives in its own shadow root, so the page's styles do not reach it. It can keep its own time or follow a video player
(`clock: "host"`). All options and calls are described above `mount()` in [`js/replay.js`](js/replay.js).

When a robot is not seen for more than 1 s and up to 10 s, its faint dashed ghost moves along an estimated path to where it
is seen again: through the trench (low robots) or over the bump, clear of hubs, towers, posts and walls, and no faster than
robots drive and turn. Without a known name at both ends or a clear way it waits where it was last seen. This is drawing
only: the card still says “not seen”, and the fuel simulation stays the same. `gapPaths: false` in `mount()` or `#paths=0`
on the stand-alone page turns it off.

The tracks of many matches begin up to 1.5 s after the robots set off. The replay puts that time back in front: each robot
starts at its alliance's starting line, as the rules ask, and drives to the place where it is first measured. A robot that
is not seen at the start waits at the line. The card says “estimated” for those moments; nothing measured is changed, except
that a robot standing a little off the line is moved onto it until it drives off.

## What is measured, and what is not

| | |
|---|---|
| Measured from the video | robot positions, scoring attempts and passes the software saw, the score bar |
| Inferred | which way a robot faces (where the data has no measured heading), and whether it fits under the trench |
| Simulated | all fuel: on the floor, in the robots, in the air and through the hubs |
| Resemblance only | the robots' looks: 67 teams from a description of their robot, others by kind of robot, the rest plain |

Team numbers and robot looks were read by software and by Claude, an AI model, not checked by a person one by one.

[How it is made](https://claude.ai/artifact/AghFgbcMYTcJBcuiqyyt3w) explains it all with drawings (source: [`docs/index.html`](docs/index.html)).

## What is here

| Path | |
|---|---|
| `js/` | the replay: `replay.js` (the component), `sitedata.js` (reads the site's match files), `sim.js` and `physics.js` (the fuel, in the worker `sim-worker.js`), `gappath.js` (estimated paths of robots not seen), `field.js`, `robots.js`, `people.js`, `look.js` (the drawing), `controls.js` (the camera), `teamlooks.js` (written by `build_teamlooks.py`), `three.js` (the one outside file), `main.js` (the stand-alone page only) |
| `index.html` | the replay alone on a page |
| `embed-test/` | a page with hostile styles that tests the replay inside another site |
| `build_data.py` | packs a match into one small file for `index.html`; `--fetch` downloads it first |
| `build_teamlooks.py` | writes `js/teamlooks.js` from the robot descriptions in the main project |
| `data/` | the sample match |
| `screenshots/` | pictures from the development; most show an older look |

Comments that name `experiments/` or `dashboard/` mean folders of the main project.

## Tests

```sh
node --test tests/           # Node 22 or later
```

The replay's own checks run in a browser: serve this folder as above and open
<http://127.0.0.1:8790/embed-test/?run=selftest>. The last line must say 0 failed. They need these matches; fetch them once:

```sh
python3 build_data.py --fetch 2026chcmp_f1m1 2026nytr_qm11 2026oncmp2_qm6 2026oncmp2_qm75 2026oncmp2_qm96 \
  2026onnob_qm34 2026ontor_qm34 2026onwat_qm27 2026onwat_qm5 2026onwel_f1m2
```

## Bring a change to the website

The site keeps a copy in the main project's `dashboard/js/replay3d/`. Commit here first, then run `python3 dashboard/copy_replay3d.py` there,
with the two folders next to each other. The site's security policy allows one outside script, the pinned three.js file in `js/three.js`.

## Licence

[MIT](LICENSE). three.js (MIT) is loaded from jsDelivr and is not included. Not affiliated with or endorsed by FIRST; FIRST's artwork, photos and
CAD files are not in this repository.
