# Where a robot stands when the match starts

The tracks begin at `match_start`. At many events that frame is late: the score bar's clock changes up to 1.5 s, perhaps more,
after the robots set off. `js/start.js` (`withStart`, `startPlace`) fills in the start. Any other view can use the same rule.

1. Rule G303 of the 2026 game manual: a robot starts with its bumpers over its alliance's starting line and off the bump.
   The line is the field side of its alliance zone.
2. First sighting: the first frame that is neither estimated nor missing.
3. **Seen standing at the first frame:** it stays. If it is 0.4 to 5.6 ft (0.12 to 1.7 m) off a legal place, or on the bump, it is moved
   onto the line; the shift fades out over its first metres.
4. **Seen moving, or first seen within 1 s:** up to 1.5 s are put in front. It waits at the line and drives to its first
   measured place, through the trench or over the bump, at no more than 18 ft/s (5.5 m/s). Where no such way fits, nothing is filled in.
5. **Not seen for over 1 s:** it waits at the line as a ghost ("not seen"). Any way it is shown to take is the estimated path
   that every unseen robot gets.
6. Two robots of an alliance never start in one place. A low robot may start in the trench, a tall one may not.
7. From the first measured motion on, everything stays as measured. `track.start` counts the filled-in frames.

## Counts

1 January 2027, up to 6 matches of each of 213 events, 1,262 matches, 7,509 robots:

| Start | Robots |
|---|---|
| filled-in drive from the line (4) | 2,999 |
| at the line as measured | 2,049 |
| ghost at the line (5) | 1,530 |
| standing, moved onto the line (3) | 720 |
| left as measured, away from the line | 211 |

The raw tracks, in another sample of 7,403 robots from the same events: 18 % stand more than 1.8 ft (0.55 m) past their line at the first frame.
The filled-in places are estimates. No person has checked them; a few matches were compared with the video by Claude.
