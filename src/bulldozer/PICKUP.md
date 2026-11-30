# Supervised AI pickup experiment

Run `./run.sh`, refresh the cockpit, and use **AI pickup · supervised**.
Both claw and phone camera feeds remain available. Claw is the default detection and AI pickup camera.
The default connection is **Codex · ChatGPT login**, using the locally installed
Codex CLI and its existing sign-in. Check `codex login status`; if needed, run
`codex login`, then restart the cockpit. No API key or paid API credits are needed
for this connection; ChatGPT/Codex usage limits still apply. GPT-6 Luna was tested
successfully with an image and a structured proposal on this machine.

The optional OpenAI API connection uses separate API billing. Its key is read from
OPENAI_API_KEY or ~/.config/bulldozer/openai_api_key (0600). Never put keys in Git
or frontend code. There is no silent fallback between connections.

1. Put the robot and target in view of the fixed claw camera.
2. Optionally start YOLOE text detection; the planner can also use images alone.
3. Enter a goal and select a planner (default GPT-6 Luna).
4. Start planning. A snapshot, same-frame detections if available, goal, action
   history and firmware action descriptions are sent through the selected planner connection.
5. Inspect the proposed action, reason, expected outcome and source snapshot.
6. In **Approve each move**, approve once with the button or Space outside text fields/buttons. For hands-off operation choose **Automatic · let it run** and click **Start automatic run**. Each bounded action is followed by a fresh observation and a new decision.
7. **Send feedback & replan** submits your typed correction or answer with a fresh image; typing alone does not send it. Corrections persist across subsequent decisions in that attempt. **Try another action (no feedback)** discards the current proposal and requests an alternative without sending the text box. Questions appear directly as **needs_operator**, with no approval required to ask them. Reply using Send feedback & replan. Replanning returns to supervised approval mode; it does not itself execute movement. Pause, STOP or Escape invalidate the
   proposal and any pending planner response. Manual input always overrides AI. Automatic runs stop on a question, reported success, stop, error, camera loss or after 20 actions; restarting requires an explicit Start. Changing execution mode pauses the current attempt. With the cockpit focused, Space pauses automatic operation (including when a button has focus); it does not resume it. Space inside text fields remains ordinary typing. Escape stops operation outside text fields.

Approvals are single-use and expire 30 seconds after the source frame was received.
An expired proposal needs Reject / Replan. Camera frames older than two seconds
are rejected. Planner errors require an explicit retry. Paid API requests time out after 30 seconds; Codex requests after 27 seconds. Neither automatically retries. Snapshot longest side is at most 640 px.
Use the UI model selector to compare models; no subagents or coding tools are used.

## Actual hardware interface and limits

The existing firmware accepts discrete increments, not absolute positions:
- Arm up/down: 2.25 percentage points of arm-height intent per command.
- Cup up/down and claw open/close: 3.5 degrees of intent per command.
- Joint proposals allow 1–6 increments; coordinated cup/claw allows 1–4 of each. Typical preparation uses 3–5 increments; fine adjustments remain smaller.
- Drive proposals allow 50–750 ms at PWM 166–220 (typical approach: 300–600 ms at 190–220), refreshed every 40 ms, with STOP
  in a finally block. Firmware drive watchdog and servo collision limits remain active.
- Coordinated cup/claw commands are sent consecutively, not synchronized trajectories.

No measured joint positions, depth, ground-contact estimate, level calibration,
or pickup-success sensor is available. History records commands sent, not proof
of motion. Reported success is the planner's visual assessment, not a verified grasp.
The phone tilt actuator is unavailable to the planner because the active camera is fixed.
ROS subscriber discovery is a connection check, not proof of hardware acknowledgement.
STOP halts drive commands and cancels future joint increments; an already-sent
servo target may finish slewing under firmware control. No firmware changes made.

Keyboard/manual input on /bulldozer/manual/drive_cmd and /bulldozer/manual/arm_cmd, plus the manual HTTP command routes, invalidate AI proposals before forwarding commands to firmware. Third-party ROS controllers should use these manual topics for the same priority. Direct publishing to the firmware /bulldozer/drive_cmd or /bulldozer/arm_cmd bypasses cockpit arbitration. ROS publisher metadata is not used: this Jazzy build omits publisher_gid. The old pynput teleop listens globally, including inside text fields;
run.sh launches it by default. Cockpit text fields publish a short-lived typing-focus heartbeat so typing goals or feedback does not operate the robot. Manual controls resume outside those fields. Set ENABLE_KEYBOARD_TELEOP=0 only if you explicitly want to disable the keyboard terminal.
Direct commands from the ESP web dashboard are not observable through ROS and
cannot be arbitrated by this controller; pause AI before using that dashboard.

## Files and reproduction

`bulldozer/pickup/actions.py`: firmware vocabulary and bounds.
`planner.py`: Codex-login and OpenAI API image/structured-proposal adapters.
`executor.py`: bounded command execution.
`controller.py`: planning/approval/cancellation, history and experiment logging.
`vision/runtime.py`: shared camera observations and normalized detection boxes.
`web/pickup.js`: cockpit controls; `web_server.py`: thin API/ROS integration.

From the workspace root:

```bash
.venv-vision/bin/pip install -r src/bulldozer/requirements-vision.txt
source /opt/ros/jazzy/setup.bash
PYTHONPATH=src/bulldozer:$PYTHONPATH .venv-vision/bin/python -m pytest src/bulldozer/test/test_pickup.py src/bulldozer/test/test_vision.py -q
./run.sh
```

Snapshots and JSONL event traces are saved under `pickup_results/<UTC timestamp>_<id>/`.
These local experiment files are ignored by Git. Logs include observations,
proposals, approvals, execution status, API usage and errors; they do not include keys.
Validation: 29 tests passed with ROS sourced, covering action bounds, cancellation, approval expiry, stale-response rejection, same-frame observations and the cockpit API. ROS bridge initialization also passed without motion.

The Codex/ChatGPT-login image test succeeded with GPT-6 Luna and returned
ask_operator for the static test image. The paid API test returned HTTP 429 due
to no remaining credits; that is irrelevant when using the default Codex connection.

Codex requests run ephemerally in a temporary directory, outside the robot repo,
with user configuration ignored, shell commands and apps disabled, web search
disabled, and a read-only sandbox. A JSON schema constrains the final proposal.
The planner is never given robot control tools. Stop terminates an active Codex
process group; late results are also rejected by the controller revision check. Hardware movement has not been
executed as part of automated verification; perform the first moves individually.
