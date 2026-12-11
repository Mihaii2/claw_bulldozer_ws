# Skills

A skill is one self-contained robot behaviour (e.g. "approach the blue bottle") with a
name, a description, a JSON parameter schema and a structured result. The cockpit runs
them today; a future planner can pick from the same list (`GET /api/skills`).

## Approach object

Cockpit card **Approach object**: type the target ("blue bottle") and click **Start approach**.
It starts YOLOE on the phone camera with that prompt, sets the ToF `LIMIT`, then:

1. **acquire**: stopped until the target is seen in 3 of 5 frames.
2. **align**: turn, brake, wait for fresh frames, re-measure. Big errors use a short
   `spin_duty` burst; small ones use creep spin pulses (the size of one pulse is learned
   during the run).
3. **approach**: forward at `approach_duty` until the box bottom passes `slow_down_line`.
   Heading is corrected while rolling with `FWD_LEFT`/`FWD_RIGHT` arcs (teleop W+A / W+D:
   one track drives, the other coasts), also right after the target is found. Each
   `steer.period_s`, a share of the time proportional to the error is spent arcing; the
   share adapts during the run (weaker after an overshoot, stronger when corrections are
   slow, shown as `arc_gain`). Spinning in place only happens when the target is beyond
   `steer.stop_to_align` far away (purple lines on the feed, near the frame edge) or
   `steer.stop_to_align_near` once past the slow-down line (amber lines), so the scoop
   doesn't sweep into the object. The final creep steers the same way in whole creep pulses.
   `steer.enabled: false` restores stop-and-turn for every correction.
   The ToF is ignored here: far away it only sees the floor (~220-300 mm).
4. **final**: creep. The floor reading is measured at the start (robot stopped, target
   far); the ToF locks onto the object only when it reads `floor_margin_mm` closer than
   that. Stops when the ToF reads `<= limit_mm`, or, if the ToF never locked on, when the
   box bottom passes `arrived_line`.
5. **arrived**: holds STOP, waits `arrive_settle_s`, reports final ToF and coast distance.

While it runs, the phone feed shows the center line, the aligned band (green), the
start-correcting band (amber), the slow-down and arrived lines, and the locked box.

**Modes.** *Approve each step* (default): before every phone tilt, turn, straight drive
segment and creep segment the robot stops and the card shows the next step. **Space** (or
the orange button) approves exactly that step once; the step then runs until the next
decision point. The shown step updates live; an approval only applies to the step on
screen. While waiting, the timeout and lost-target timers are paused; if the target is not
visible there is nothing to approve. *Auto*: no approvals. In Auto, **Space** or **Pause**
brakes immediately and switches to Approve at the current decision point. Switching modes
mid-run is allowed.

It stops (STOP sent, your previous `LIMIT` restored) on: any manual drive/arm input,
Esc, the card's STOP, changing the ToF limit, closing the cockpit tab
(1.5 s heartbeat), robot disconnect, or any failure below. The arm is never moved.

| Result reason | Meaning |
|---|---|
| `arrived` | Success. `stop_source` is `tof` or `camera`. |
| `target_not_found` | No stable detection within `acquire_timeout_s`. |
| `target_lost` | Target gone for `lost_grace_s` (and the ToF was not locked on). |
| `stalled` | Driving forward but nothing got closer for `stall_s`. |
| `blocked` | ToF `<= limit_mm` but the camera says the target is not there. |
| `align_failed` | Not centered after `max_attempts` turns. |
| `turning_wrong_way` | Error grew after two turns: flip `align.invert_turn`. |
| `camera_stale` / `tof_stale` | Sensor data stopped for `sensor_fail_s`. |
| `vision_error`, `timeout`, `robot_disconnected`, `internal_error` | As named. |

### Settings: `config/approach.json`

Re-read at every start, so edit, save and click Start again. Missing keys use
defaults; typos and contradictions (e.g. `slow_down_line >= arrived_line`, `limit_mm + 100 > floor_mm`)
refuse to start with a message naming the setting. Image values are fractions of the
phone frame as shown in the cockpit (0 = top/left, 1 = bottom/right).

The phone feed always shows the current lines from this file (refreshed twice a second,
no run needed): white centre line, green aligned band, amber correcting band, amber
`slow_down_line`, red `arrived_line`. Edit, save, and watch them move.

Main knobs: `image.center_x`, `image.slow_down_line`, `image.arrived_line`,
`align.invert_turn`, `drive.approach_duty`, `tof.limit_mm`. Keep the phone tilt the same
between runs; the lines are only valid for the tilt you tuned them at.

### First run checklist

1. Clear floor, target ~1 m ahead and slightly off-center, hand ready on Esc.
2. Watch the first turn. If it turns away, you get `turning_wrong_way`: set `align.invert_turn: true`.
3. If the robot always ends up slightly to one side, adjust `image.center_x`.
4. Move `slow_down_line` / `arrived_line` until the slow-down happens early enough and the
   camera stop lands where you want it for small objects.

Every run writes `skill_results/<UTC time>_approach/events.jsonl` (config used, every
25 Hz tick with command and progress, final result) for tuning and replay.

## Teach and replay (recorded motions)

**Teach (record)** card: type a name (`pickup_bottle`), click **Record**, do the motion
with the keyboard (arm, cup, claw, phone tilt, driving), click **Stop & save**.
Saved to `src/bulldozer/recordings/<name>.json` (tracked in Git on purpose).

Recorded: the firmware's `/bulldozer/joint_state` (~10 Hz, commanded positions after its
collision limits), every manual drive command, the ToF reading and `LIMIT` at the start.
Pauses of 0.5 s split it into steps (e.g. "arm 40→4 %, claw 90→48°", "FORWARD:100 1.4 s").

**Skills → Replay recording → Start replay**:
1. moves to the recorded start pose at teleop speed (skipped if already there),
2. plays each step at the original speed using absolute `ARM:`/`CUP:`/`CLAW:`/`CAM:`
   targets, re-sending the recorded drive commands for their recorded durations,
3. waits until `joint_state` matches each step's end pose (`pose_not_reached` if the
   firmware limits keep a joint elsewhere).

Approve mode approves each step; Pause resumes mid-step without repeating drive time.
The ToF `LIMIT` from the recording is applied during the replay. Arm/cup/claw are exact;
driving replays durations only, so start from the same distance (e.g. after `approach`).
Needs the firmware with `ARM:`/`CUP:`/`CLAW:` commands.

## Search (look around 360°)

**Skills → Search for → Start search** spins in place in steps until the phone camera
sees the object, then stops (result `found`, with where it is in the frame). It looks once
before the first spin, so an object already in view costs no turning. At each stop it
brakes, waits `settle_s`, and checks `look_frames` fresh frames; `look_hits` detections
count as found (one false detection is not enough). After `spins` steps: `not_found`.

Settings in `config/search.json`: `spins` (steps for a full turn), `spin_ms` (burst per
step), `spin_duty` (255: full torque is the most consistent for turning in place),
`direction`, and the look settings. The detector and phone tilt come from `approach.json`.
There is no odometry: tune `spins` × `spin_ms` once by searching for something absent
(e.g. "unicorn") and checking that it ends facing the start. Keep each step smaller than
the phone's field of view (about half of it is safe) so nothing falls between two looks.

## Move arms & cup out of view (`clear_view`)

Moves phone tilt, arm, cup and claw together, at teleop speed, to the pose `clear_view`
in `config/poses.json` (cam 30°, arm 100 %, cup 45°, claw 101.8°), then waits until the
firmware reports it. Does nothing if already there; `pose_not_reached` if firmware limits
block a joint. Add more named poses to the same file.

## Drive primitive (`drive`, for agents)

One short timed move, then brake: forward / arcs ≤ 1000 ms (creep or slow), backward
≤ 500 ms (creep or slow), spins ≤ 500 ms (creep, slow or fast). Slow = 155 straight, 166
spins; fast = 255. The ToF hard stop stays active. Try it under Skills → Agent primitives.

## Pickup

**Skills → Start pickup** replays the recording named in `config/pickup.json`
(currently `pickup_5`). To teach a better pickup, record it and change the name in that
file; nothing else changes. Run it after `approach`, from the same arm pose and distance
as the recording. Result `motion_done` means the motion completed; the grasp itself is
not verified (no grasp sensor).

## Adding a skill

1. Subclass `bulldozer.skills.base.Skill`: set `name`, `description`, `params_schema`;
   at each decision point call `self.gate(inputs, action, text)` and return STOP while it
   is False (clear `self._pending = None` at the top of `step`); implement `interrupt()`
   to drop a running step on Pause;
   implement `start(params, now)` (validate, raise `ValueError`), `requirements()`
   (camera/detector/ToF limit to set up), `step(inputs) -> Command`, `progress()`.
   Call `self.finish(status, reason, message, **data)` to end.
2. `step()` must be pure: decide from `Inputs` (time, latest detections, ToF) only.
   This is what makes it testable with a simulator (see `test/test_skills.py`).
3. Register it in `web/web_server.py` (`registry.register('name', factory)`).

The runner (`skills/runner.py`) handles everything shared: one skill at a time, exclusive
with AI pickup, 25 Hz loop, watchdog refresh, rejecting `GEAR:`/`LIMIT:` or duty-less drive
commands, STOP and `LIMIT` restore on every exit, heartbeat, logging.

## Tests

```bash
source /opt/ros/jazzy/setup.bash
PYTHONPATH=src/bulldozer:$PYTHONPATH .venv-vision/bin/python -m pytest src/bulldozer/test/test_skills.py -q
```

The approach tests drive the real state machine against a small simulated robot
(pulsed creep, camera latency, a ToF that only sees tall, centered objects under 300 mm).
No hardware motion was part of verification.
