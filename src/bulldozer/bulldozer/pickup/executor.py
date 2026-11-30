"""Bounded firmware actions with cancellation; no model or web dependencies."""
import time
from .actions import DRIVE, JOINT

class Executor:
    def __init__(self, robot):
        self.robot = robot

    def execute(self, proposal, cancel):
        proposal.validate()
        if cancel.is_set():
            return
        if proposal.action in ('drive','joint','cup_claw') and not self.robot.connected():
            raise ValueError('Robot command subscribers are not connected')
        try:
            if proposal.action == 'drive':
                deadline = time.monotonic()+proposal.duration_ms/1000
                while not cancel.is_set() and time.monotonic() < deadline:
                    self.robot.send_drive(f'{DRIVE[proposal.direction]}:{proposal.duty}')
                    cancel.wait(min(.04, max(0, deadline-time.monotonic())))
            elif proposal.action in ('joint','cup_claw'):
                for _ in range(proposal.steps):
                    if cancel.is_set():
                        break
                    self.robot.send_arm(JOINT[proposal.direction])
                    if proposal.action == 'cup_claw' and not cancel.is_set():
                        self.robot.send_arm(JOINT[proposal.secondary])
                    cancel.wait(.1)
        finally:
            self.robot.send_drive('STOP')
        cancel.wait(.35)  # allow firmware slew and camera to settle
