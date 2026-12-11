"""Approach a visible object with the phone camera and stop in front of the scoop.

States:
  tilt     - only if phone.tilt_deg is set: move the phone there first (PhoneTiltSkill).
  acquire  - stopped; wait until the tracker locks onto the prompted target.
  align    - turn-then-look: spin pulse/burst, brake, settle, re-measure.
  approach - forward at gear-1 duty until the box bottom crosses slow_down_line.
             Heading errors are corrected while rolling with FWD_LEFT/FWD_RIGHT arcs
             (steer section), also right after acquiring the target. Spinning in place
             only happens beyond stop_to_align (far) / stop_to_align_near (close).
             The ToF is ignored here (far away it only sees the floor), except
             that a reading <= limit_mm means the firmware hard stop blocks us.
  final    - creep. The ToF locks onto the object once it reads clearly below
             the floor measured at start. Stop when ToF <= limit_mm, or (ToF
             never locked) when the box bottom crosses arrived_line. With ToF
             locked, continues even if the camera loses the target under the scoop.
  arrived  - stopped; wait arrive_settle_s, record final readings, succeed.

Approval (when not in auto mode): the phone tilt, every turn, every straight
drive segment and every creep segment wait for the operator. A segment then
runs until the next decision point (re-align, slow-down line, arrival). While
waiting, the robot is stopped and the timeout and lost-target timers do not run.

All decisions are made from Inputs; no I/O happens here.
"""
from collections import deque
from dataclasses import replace

from ...vision.detector import Config as DetectorConfig
from ..base import CONFIDENCE_SCHEMA, FAILED, STOP, SUCCEEDED, Command, Requirements, Skill, confidence_param
from ..perception import TargetTracker
from ..phone_tilt import PhoneTiltSkill
from .config import DEFAULT_PATH, load

TOF_PROGRESS_MM = 10
IMAGE_PROGRESS = 0.005
WRONG_WAY_MARGIN = 0.02


class ApproachSkill(Skill):
    name = 'approach'
    description = ('Find the named object with the phone camera, turn to face it, drive up and stop '
                   'in front of the scoop. Uses the front ToF for the last ~25 cm when the object is '
                   'tall enough. Moves the phone to phone.tilt_deg first if configured; never moves the arm. '
                   'Fails with tilt_blocked, no_joint_state, target_not_found, target_lost, '
                   'stalled, blocked, align_failed, turning_wrong_way, camera_stale, tof_stale, vision_error or timeout.')
    params_schema = {
        'type': 'object',
        'properties': {
            'target': {'type': 'string', 'minLength': 1, 'maxLength': 100,
                       'description': 'Text prompt for the object, e.g. "blue bottle"'},
            'limit_mm': {'type': 'integer', 'minimum': 20, 'maximum': 2000,
                         'description': 'Optional stop distance from the ToF face; default from approach.json'},
            'confidence': CONFIDENCE_SCHEMA,
        },
        'required': ['target'],
        'additionalProperties': False,
    }

    def __init__(self, config_path=DEFAULT_PATH):
        super().__init__()
        self.config_path = config_path
        self.config = None
        self.state = 'idle'

    # ------------------------------------------------------------------ setup
    def start(self, params, now):
        unknown = set(params) - set(self.params_schema['properties'])
        if unknown:
            raise ValueError(f'Unknown parameter {sorted(unknown)[0]}')
        target = params.get('target')
        if not isinstance(target, str) or not target.strip() or len(target) > 100:
            raise ValueError('Enter the target object (1-100 characters)')
        config = load(self.config_path)
        if 'limit_mm' in params:
            limit = params['limit_mm']
            if type(limit) is not int:
                raise ValueError('limit_mm must be a whole number')
            config = replace(config, tof=replace(config.tof, limit_mm=limit)).validate()
        v = config.vision
        confidence = confidence_param(params, v.confidence)
        config = replace(config, vision=replace(v, confidence=confidence))
        self.vision_config = DetectorConfig(backend='yoloe', model=v.model, device=v.device,
                                            confidence=confidence, prompts=(target.strip(),))
        self.config, self.config_dict, self.target = config, config.to_dict(), target.strip()
        k, s = config.tracking, config.safety
        self.tracker = TargetTracker(k.gate, k.smoothing, k.acquire_hits, k.acquire_window, regate_s=s.miss_tolerance_s)
        self.result = None
        self.started = self.now = self.acquire_started = now
        self.state, self.phase = 'acquire', ''
        self.message = 'Looking for target'
        self.tilt = None
        if config.phone.tilt_deg is not None:
            self.tilt = PhoneTiltSkill(config.phone.tolerance_deg, config.phone.timeout_s)
            self.tilt.start({'deg': config.phone.tilt_deg}, now)
            self.state, self.message = 'tilt', self.tilt.message
        # ToF
        self.tof_mm, self.tof_locked, self.tof_jumped = None, False, False
        self._tof_stamp, self._tof_prev = None, None
        self._tof_history = deque(maxlen=config.tof.lock_frames)
        self.tof_floor, self.floor_source, self._floor_samples = config.tof.floor_mm, 'config', []
        # alignment
        self.turn_command, self.turn_until = None, 0.0
        self.settle_until, self.frames_after_settle, self._settle_reset = 0.0, 0, False
        self.attempts, self.wrong_way, self.last_turn_error = 0, 0, None
        self.last_turn_pulses = 0
        self.turn_gain = config.align.creep_error_per_pulse  # learned from observed turns
        self.gain_learned = False
        self._evaluated = True
        self.segment = None              # 'drive' / 'creep' once approved, until the next decision point
        self._steer = None               # (period index, arc command or None, arc seconds) for the current period
        self._err_hist = deque(maxlen=12) # (frame stamp, error) of fresh sightings, for lag compensation
        self._last_seen_logged = None
        self._arc_streak = None          # [direction, start time, |error| at start, seconds spent arcing]
        self.arc_gain = 0.5 * config.steer.max_fraction  # adapted: smaller after overshoot, bigger when slow
        self._arc_periods = []           # [(direction, |error|)] of recent periods, for adapting
        self.segment_started = 0.0
        # safety
        self._stale_since, self._stall_ref = None, None
        self.waited, self._waiting_since = 0.0, None
        self.arrival = None

    @property
    def pending(self):
        if self.state == 'tilt' and self.tilt is not None:
            return self.tilt.pending
        return self._pending

    def interrupt(self):
        """Operator paused: stop the current turn or segment and go back to a decision point."""
        if self.state == 'align' and self.phase == 'turning':
            self._begin_settle()
        self.segment, self._stall_ref = None, None

    def near(self):
        b = self.tracker.bottom
        return self.tof_locked or (b is not None and b >= self.config.image.slow_down_line)

    def stop_threshold(self):
        return self.config.realign_threshold(near=self.near())

    def steer_error(self):
        """Current error plus its trend over the last ~0.5 s times lookahead_s.
        Camera frames are 0.1-0.3 s old, so steering on the raw error overshoots."""
        error, look = self.error(), self.config.steer.lookahead_s
        hist = [(t, e) for t, e in self._err_hist if self.now - t <= 0.6]
        if error is None or look <= 0 or len(hist) < 3 or hist[-1][0] - hist[0][0] < 0.2:
            return error
        rate = (hist[-1][1] - hist[0][1]) / (hist[-1][0] - hist[0][0])
        return error + max(-0.5, min(0.5, rate * look))

    def _steered(self, straight, creep):
        """Command for this tick: straight, or an arc for part of each steering period."""
        st = self.config.steer
        if not st.enabled:
            return Command(drive=straight)
        period = (st.creep_slots * self.config.drive.creep_period_ms / 1000) if creep else st.period_s
        index = int((self.now - self.segment_started) // period)
        if self._steer is None or self._steer[0] != index:
            # Decide once per period from the latest estimate, so commands don't chatter.
            error, arc, arc_s = self.steer_error(), None, 0.0
            self._adapt_arc_gain(error)
            if error is not None and abs(error) > st.deadband:
                share = min(1.0, (abs(error) - st.deadband) / (st.full_error - st.deadband)) * self.arc_gain
                if creep:  # whole creep pulses, so the firmware pulse rhythm stays regular
                    arc_s = round(share * st.creep_slots) * self.config.drive.creep_period_ms / 1000
                else:
                    arc_s = share * period
                right = (error > 0) != self.config.align.invert_turn
                duty = self.config.drive.creep_duty if creep else st.duty
                arc = f'{"FWD_RIGHT" if right else "FWD_LEFT"}:{duty}'
            self._steer = (index, arc, arc_s)
            wrong = self._check_arc_direction(arc)
            if wrong:
                return wrong
            if arc:
                self._arc_streak[3] += arc_s
        _, arc, arc_s = self._steer
        phase = self.now - self.segment_started - index * period
        return Command(drive=arc if arc and phase < arc_s else straight)

    def _arcs_went_wrong_way(self, min_s):
        if self._arc_streak is None or self.error() is None:
            return False
        _, _, start, arced = self._arc_streak  # weak arcs losing to drift don't count as wrong way
        return arced >= min_s and abs(self.error()) > start + 0.08

    def _leave_segment_to_spin(self):
        """Error too big to arc. If it grew while we were arcing towards it, the turn is reversed."""
        if self._arcs_went_wrong_way(0.25):
            return self.fail('turning_wrong_way', 'Heading error grew while arcing towards the target. If the '
                             'robot turns away from it, set align.invert_turn to true in approach.json')
        return self._enter_align(settle=True)

    def _check_arc_direction(self, arc):
        """Error grew after 0.6 s of actual arcing towards it: the turn is reversed."""
        error = self.error()
        direction = arc.split(':')[0] if arc else None
        if direction is None or error is None:
            self._arc_streak = None
            return None
        if self._arc_streak is None or self._arc_streak[0] != direction:
            self._arc_streak = [direction, self.now, abs(error), 0.0]
        if self._arcs_went_wrong_way(0.6):
            return self.fail('turning_wrong_way', 'Heading error grew while arcing towards the target. If the '
                             'robot turns away from it, set align.invert_turn to true in approach.json')
        return None

    def _adapt_arc_gain(self, error):
        """Once per steering period. Error flipped side after arcing: overshoot -> weaker arcs.
        Arcing one way for 3 periods without the error shrinking -> stronger arcs."""
        st = self.config.steer
        if error is None:
            return
        side = 0 if abs(error) <= st.deadband else (1 if error > 0 else -1)
        history = self._arc_periods
        if history and history[-1][0] != 0 and side == -history[-1][0]:
            self.arc_gain = max(0.1 * st.max_fraction, self.arc_gain * 0.6)
            history.clear()
        history.append((side, abs(error)))
        del history[:-4]
        if (len(history) == 4 and side != 0 and all(h[0] == side for h in history)
                and history[-1][1] > history[0][1] - 0.01):
            self.arc_gain = min(st.max_fraction, self.arc_gain * 1.4)
            history.clear()

    def _start_segment(self, kind):
        self.segment, self.segment_started, self._steer = kind, self.now, None
        self._err_hist.clear()  # trends measured while turning in place don't apply
        self._arc_streak = None
        self._arc_periods = []  # arc_gain itself is kept: it describes the robot, not the segment

    def active_elapsed(self):
        """Run time excluding time spent waiting for approval."""
        waiting = self.now - self._waiting_since if self._waiting_since is not None else 0.0
        return self.now - self.started - self.waited - waiting

    def requirements(self):
        return Requirements(camera=self.config.vision.camera, vision_config=self.vision_config,
                            tof_limit_mm=self.config.tof.limit_mm)

    # --------------------------------------------------------------- helpers
    def error(self):
        cx = self.tracker.center_x
        return None if cx is None else cx - self.config.image.center_x

    def seen_within(self, seconds):
        seen = self.tracker.last_seen
        return seen is not None and self.now - seen <= seconds

    def fail(self, reason, message):
        self.state, self.message = 'failed', message
        return self.finish(FAILED, reason, message, **self._snapshot())

    def _snapshot(self):
        error = self.error()
        return {'state_before': self.state, 'elapsed_s': round(self.now - self.started, 2),
                'tof_mm': self.tof_mm, 'tof_locked': self.tof_locked,
                'box_bottom': None if self.tracker.bottom is None else round(self.tracker.bottom, 3),
                'turn_gain': round(self.turn_gain, 3),
                'tof_floor_mm': self.tof_floor, 'floor_source': self.floor_source,
                'center_error': None if error is None else round(error, 3)}

    def _tof_fresh(self, tof):
        return tof is not None and tof.mm != -1 and self.now - tof.stamp <= self.config.safety.max_tof_age_s

    def _update_tof(self, tof):
        if tof is None or tof.stamp == self._tof_stamp:
            return
        t = self.config.tof
        self._tof_stamp, self.tof_mm = tof.stamp, tof.mm
        if self.state == 'acquire' and 0 < tof.mm < 4000:
            self._floor_samples.append(tof.mm)
        if self.tof_locked:
            if tof.mm <= 0 or tof.mm > self._tof_prev + t.jump_mm:
                self.tof_locked, self.tof_jumped = False, True
                self._tof_history.clear()
            else:
                self._tof_prev = tof.mm
            return
        self._tof_history.append(tof.mm)
        history, error = self._tof_history, self.error()
        if (self.state == 'final' and len(history) == t.lock_frames
                and all(0 < v < self.lock_threshold() for v in history)
                and max(history) - min(history) <= t.jump_mm
                and error is not None and abs(error) <= self.config.align.start_correcting
                and self.seen_within(self.config.safety.miss_tolerance_s)):
            self.tof_locked, self._tof_prev = True, tof.mm

    def lock_threshold(self):
        """ToF readings below this are the object, not the floor."""
        return self.tof_floor - self.config.tof.floor_margin_mm

    def _measure_floor(self):
        """Robot stopped, target far per camera: the ToF only sees floor. Use the median."""
        samples = sorted(self._floor_samples)
        near = self.tracker.bottom is not None and self.tracker.bottom >= self.config.image.slow_down_line
        if len(samples) >= 3 and not near:
            self.tof_floor, self.floor_source = samples[len(samples) // 2], 'measured'

    def _stalled(self, kind, value):
        """value must increase with progress. True when no progress for stall_s."""
        ref = self._stall_ref
        if ref is None or ref[0] != kind:
            self._stall_ref = (kind, value, self.now)
            return False
        if value >= ref[1] + (TOF_PROGRESS_MM if kind == 'tof' else IMAGE_PROGRESS):
            self._stall_ref = (kind, value, self.now)
            return False
        return self.now - ref[2] > self.config.safety.stall_s

    def _hold(self, x, message):
        """Stopped while the target is missing. Auto: fail after lost_grace_s.
        Approve mode: end the segment and wait (nothing to approve until it is visible)."""
        self._stall_ref = None
        self.message = message
        if not self.seen_within(self.config.safety.lost_grace_s):
            if x.auto:
                return self.fail('target_lost', f'Target not seen for {self.config.safety.lost_grace_s} s')
            self.segment = None
        if self.segment is None and not x.auto:
            self.wait('Target not visible. Waiting; move the target into view or press STOP.')
        return STOP

    def _enter_align(self, settle):
        self.state, self.attempts, self.wrong_way, self.last_turn_error = 'align', 0, 0, None
        self.tof_jumped, self._stall_ref, self.segment = False, None, None
        self._evaluated = True
        if settle:
            self._begin_settle()
        else:
            self.phase = 'decide'
        return STOP

    def _begin_settle(self):
        self._evaluated = False  # learn from the turn once, at the next decision
        self.phase = 'settling'
        self.settle_until = self.now + self.config.align.settle_s
        self.frames_after_settle, self._settle_reset = 0, False

    def _arrive(self, source):
        self.state, self.phase = 'arrived', ''
        self.message = f'Arrived ({source}); settling'
        self.arrival = {'stop_source': source, 'tof_at_stop_mm': self.tof_mm,
                        'until': self.now + self.config.safety.arrive_settle_s}
        return STOP

    # ------------------------------------------------------------------ step
    def step(self, x):
        self._pending = None
        if self.result is not None:
            return STOP
        command = self._step(x)
        if self.pending is not None and self.result is None:
            if self._waiting_since is None:
                self._waiting_since = x.now
        elif self._waiting_since is not None:
            self.waited += x.now - self._waiting_since
            self._waiting_since = None
        return command

    def _step(self, x):
        self.now = now = x.now
        s, i = self.config.safety, self.config.image
        if self.state == 'tilt':
            command = self.tilt.step(x)
            self.message = self.tilt.message
            if self.tilt.result is None:
                return Command(arm=command.arm)  # drive stays STOP
            if self.tilt.result.status != SUCCEEDED:
                return self.fail(self.tilt.result.reason, self.tilt.result.message)
            # Frames seen while the phone moved are not trusted.
            self.state, self.acquire_started = 'acquire', now
            return STOP
        frame = x.frame
        if (self.state == 'align' and self.phase == 'settling' and frame is not None
                and frame.sequence != self.tracker.last_sequence and frame.stamp >= self.settle_until):
            if not self._settle_reset:
                self.tracker.reset_smoothing()
                self._settle_reset = True
            self.frames_after_settle += 1
        self.tracker.update(frame)
        if self.tracker.last_seen is not None and self.tracker.last_seen != self._last_seen_logged:
            self._last_seen_logged = self.tracker.last_seen
            self._err_hist.append((self.tracker.last_seen, self.error()))
        self._update_tof(x.tof)

        if self.state == 'arrived':
            if now >= self.arrival['until']:
                data = {**self._snapshot(), 'stop_source': self.arrival['stop_source'],
                        'tof_at_stop_mm': self.arrival['tof_at_stop_mm']}
                data['final_tof_mm'] = data.pop('tof_mm')
                start, end = self.arrival['tof_at_stop_mm'], data['final_tof_mm']
                valid = lambda v: v is not None and 0 < v < self.config.tof.floor_mm
                data['coast_mm'] = start - end if valid(start) and valid(end) else None
                self.message = 'Arrived'
                return self.finish(SUCCEEDED, 'arrived', f"Stopped by {self.arrival['stop_source']}", **data)
            return STOP
        if self.active_elapsed() > s.timeout_s:
            return self.fail('timeout', f'Approach took longer than {s.timeout_s} s')
        if x.vision_state == 'error':
            return self.fail('vision_error', x.vision_error or 'Detector failed')

        if self.state == 'acquire':
            # Wait (stopped) for a few floor readings before the first move; ToF is 10 Hz.
            floor_ready = len(self._floor_samples) >= 3 or now - self.acquire_started > 1.0
            if self.tracker.locked and floor_ready:
                self._measure_floor()
                self.message = f'Target locked (floor {self.tof_floor} mm, {self.floor_source})'
                if self.config.steer.enabled and abs(self.error()) <= self.stop_threshold():
                    self.state, self.phase = ('final' if self.near() else 'approach'), ''
                    return STOP  # arcs take care of the heading from here
                return self._enter_align(settle=False)
            if now - self.acquire_started > s.acquire_timeout_s:
                detail = 'detector still loading' if x.vision_state == 'loading' else f'"{self.target}" not detected'
                return self.fail('target_not_found', f'No stable target after {s.acquire_timeout_s} s ({detail})')
            self.message = 'Loading detector' if x.vision_state == 'loading' else f'Looking for "{self.target}"'
            return STOP

        # Every moving state needs fresh camera and ToF data.
        frame_ok = frame is not None and now - frame.stamp <= s.max_frame_age_s
        tof_ok = self._tof_fresh(x.tof)
        if not (frame_ok and tof_ok):
            if self._stale_since is None:
                self._stale_since = now
            if now - self._stale_since > s.sensor_fail_s:
                return (self.fail('camera_stale', 'Phone camera detections stopped arriving') if not frame_ok
                        else self.fail('tof_stale', 'Front ToF readings stopped arriving'))
            if self.state == 'align' and self.phase == 'turning':
                self._begin_settle()
            self._stall_ref = None
            self.message = 'Waiting for fresh camera/ToF data'
            return STOP
        self._stale_since = None

        if self.state == 'align':
            return self._align_step(x)
        if self.state == 'approach':
            return self._approach_step(x, x.tof)
        return self._final_step(x, x.tof)

    def _align_step(self, x):
        a, d, s = self.config.align, self.config.drive, self.config.safety
        if self.phase == 'turning':
            if self.now >= self.turn_until:
                self._begin_settle()
                return STOP
            return self.turn_command
        if self.phase == 'settling':
            seen_since = self.tracker.last_seen is not None and self.tracker.last_seen >= self.settle_until
            if self.now >= self.settle_until and self.frames_after_settle >= a.settle_frames and seen_since:
                self.phase = 'decide'
            else:
                if (self.now - self.settle_until > s.lost_grace_s and self.frames_after_settle >= a.settle_frames
                        and not seen_since):
                    if x.auto:
                        return self.fail('target_lost', 'Target not visible after turning')
                    self.wait('Target not visible after turning. Waiting; move it into view or press STOP.')
                self.message = 'Settling before measuring'
                return STOP
        error = self.error()
        if not self._evaluated:
            self._evaluated = True
            if self.last_turn_error is not None:
                self._learn_turn_gain(error)
                same_side = (error > 0) == (self.last_turn_error > 0)
                worse = same_side and abs(error) > abs(self.last_turn_error) + WRONG_WAY_MARGIN
                self.wrong_way = self.wrong_way + 1 if worse else 0
                if self.wrong_way >= 2:
                    return self.fail('turning_wrong_way', 'Heading error grew after two turns. If the robot turns '
                                     'away from the target, set align.invert_turn to true in approach.json')
        # A turn that crossed the center and landed inside the driving band is as good as it gets:
        # one more pulse would only flip to the other side.
        crossed = self.last_turn_error is not None and (error > 0) != (self.last_turn_error > 0)
        # With steering on, hand over to arcs once comfortably inside the arcing range.
        handover = self.config.steer.enabled and abs(error) <= 0.5 * self.stop_threshold()
        if abs(error) <= a.aligned or handover or (crossed and abs(error) <= a.start_correcting):
            self.message = 'Aligned'
            final = self.tof_locked or self.tracker.bottom >= self.config.image.slow_down_line
            self.state, self.phase = ('final' if final else 'approach'), ''
            return STOP
        if self.attempts >= a.max_attempts:
            message = f'Not aligned after {a.max_attempts} turns'
            if self.gain_learned and self.turn_gain > a.start_correcting:
                message += (f'. One creep spin pulse moves the target ~{self.turn_gain:.2f} of the frame, more than '
                            'align.start_correcting: raise start_correcting or lower firmware CREEP_SPIN_DUTY')
            return self.fail('align_failed', message)
        right = (error > 0) != a.invert_turn
        direction = 'SPIN_RIGHT' if right else 'SPIN_LEFT'
        burst = abs(error) > a.big_error
        if burst:
            pulses, amount = 0, f'{a.burst_ms} ms burst at {d.spin_duty}'
            command, duration = f'{direction}:{d.spin_duty}', a.burst_ms / 1000
        else:
            # Until one turn has been measured, probe with a single pulse.
            pulses = 1 if not self.gain_learned else min(a.max_creep_pulses, max(1, round(abs(error) / self.turn_gain)))
            amount = f'{pulses} creep pulse' + ('s' if pulses > 1 else '')
            # Each creep pulse starts creep_period_ms after the previous; stop just after the last one.
            command, duration = f'{direction}:{d.creep_duty}', ((pulses - 1) * d.creep_period_ms + 100) / 1000
        side = 'right' if right else 'left'
        if not self.gate(x, f'{command}/{round(duration * 1000)}ms',
                         f'Turn {side}, {amount} (target {abs(error):.2f} {"right" if error > 0 else "left"} of centre)'):
            self.message = 'Waiting for approval to turn'
            return STOP
        self.attempts += 1
        self.last_turn_pulses = pulses
        self.turn_command, self.turn_until = Command(drive=command), self.now + duration
        self.last_turn_error, self.phase = error, 'turning'
        self.message = f'Turning {"right" if right else "left"} (error {error:+.2f})'
        return self.turn_command

    def _learn_turn_gain(self, error):
        """Update image shift per creep pulse from the last turn (burst turns are not used)."""
        if not self.last_turn_pulses:
            return
        moved = (self.last_turn_error - error) * (1 if self.last_turn_error > 0 else -1)
        if moved > 0.005:
            measured = moved / self.last_turn_pulses
            first = not self.gain_learned
            self.turn_gain = min(0.3, max(0.005, measured if first else 0.5 * self.turn_gain + 0.5 * measured))
            self.gain_learned = True

    def _approach_step(self, x, tof):
        a, i, s, d = self.config.align, self.config.image, self.config.safety, self.config.drive
        if not self.seen_within(s.miss_tolerance_s):
            return self._hold(x, 'Target missing; stopped')
        if abs(self.error()) > self.stop_threshold():
            return self._leave_segment_to_spin()
        if self.tracker.bottom >= i.slow_down_line:
            self.state, self.segment = 'final', None
            return self._final_step(x, tof)
        if self._tof_fresh(tof) and 0 < tof.mm <= self.config.tof.limit_mm:
            return self.fail('blocked', f'Something is {tof.mm} mm in front of the ToF while the target is still far')
        if self.segment != 'drive':
            how = (f'steering with W+A/W+D arcs, stops to re-align beyond {self.config.steer.stop_to_align}'
                   if self.config.steer.enabled else 'stops to re-align if it drifts off centre')
            if not self.gate(x, 'drive', f'Drive forward at duty {d.approach_duty} until the slow-down line ({how})'):
                self.message, self._stall_ref = 'Waiting for approval to drive', None
                return STOP
            self._start_segment('drive')
        if self._stalled('image', self.tracker.bottom):
            return self.fail('stalled', f'No progress for {s.stall_s} s while driving')
        command = self._steered(f'FORWARD:{d.approach_duty}', creep=False)
        self.message = 'Approaching' + (' (steering)' if command.drive.startswith('FWD_') else '')
        return command

    def _final_step(self, x, tof):
        a, i, s, t = self.config.align, self.config.image, self.config.safety, self.config.tof
        seen = self.seen_within(s.miss_tolerance_s)
        if self._tof_fresh(tof) and 0 < tof.mm <= t.limit_mm:
            # Unlocked ToF only counts if the camera agrees the target is centered and near.
            if self.tof_locked or (seen and abs(self.error()) <= a.start_correcting
                                   and self.tracker.bottom >= i.slow_down_line):
                return self._arrive('tof')
            return self.fail('blocked', f'Something other than the target is {tof.mm} mm in front of the ToF')
        if not self.tof_locked and seen and self.tracker.bottom >= i.arrived_line:
            return self._arrive('camera')
        if self.tof_jumped:
            self.message = 'ToF lost the object; re-aligning'
            return self._enter_align(settle=True)
        if seen and abs(self.error()) > self.stop_threshold():
            return self._leave_segment_to_spin()
        if not seen and not self.tof_locked:
            return self._hold(x, 'Target missing; stopped')
        if self.segment != 'creep':
            until = f'ToF ≤ {t.limit_mm} mm' + ('' if self.tof_locked else ' or the box reaches the arrived line')
            if not self.gate(x, 'creep', f'Creep forward until {until}'):
                self.message, self._stall_ref = 'Waiting for approval to creep', None
                return STOP
            self._start_segment('creep')
        if self.tof_locked:
            if self._stalled('tof', -self.tof_mm):
                return self.fail('stalled', f'ToF distance not shrinking for {s.stall_s} s')
        elif self._stalled('image', self.tracker.bottom):
            return self.fail('stalled', f'No progress for {s.stall_s} s while creeping')
        self.message = 'Final creep (ToF locked)' if self.tof_locked else 'Final creep (camera)'
        if not seen:  # ToF-only stretch under the scoop: no image to steer from
            return Command(drive=f'FORWARD:{self.config.drive.creep_duty}')
        return self._steered(f'FORWARD:{self.config.drive.creep_duty}', creep=True)

    # --------------------------------------------------------------- progress
    def progress(self):
        if self.config is None:
            return {'state': self.state}
        error, box = self.error(), self.tracker.box
        i, a = self.config.image, self.config.align
        return {
            'state': self.state, 'phase': self.phase, 'message': self.message, 'target': self.target,
            'box': None if box is None else [round(v, 3) for v in box],
            'visible': self.seen_within(self.config.safety.miss_tolerance_s),
            'center_error': None if error is None else round(error, 3),
            'tof_mm': self.tof_mm, 'tof_locked': self.tof_locked, 'turn_gain': round(self.turn_gain, 3),
            'tof_floor_mm': self.tof_floor, 'floor_source': self.floor_source,
            'arc_gain': round(self.arc_gain, 2),
            'elapsed_s': round(self.now - self.started, 1), 'segment': self.segment,
            'overlay': self.config.overlay(),
        }
