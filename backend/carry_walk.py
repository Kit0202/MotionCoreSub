"""Carry navigation using the bundled G1 policy in the pickup scene."""
import math

import numpy as np

from backend.standing import StandingController


class CarryWalk:
    def __init__(self, demo, policy, destination):
        self.demo = demo
        self.policy = policy
        self.goal = np.asarray(destination, dtype=float).copy()
        self.heading = self._yaw()
        self.elapsed = 0.
        self.settle_elapsed = 0.
        self.recentered = False
        self.stop_requested = False
        self.standing = None
        self.policy.reset_gait()

    def _yaw(self):
        rotation = self.demo.data.xmat[self.demo.standing.pelvis]
        return math.atan2(rotation[3], rotation[0])

    def request_stop(self):
        if not self.stop_requested:
            self.stop_requested = True
            data = self.demo.data
            self.goal = data.qpos[:2] + .35 * data.qvel[:2]

    def torque(self, telemetry):
        demo = self.demo
        data = demo.data
        dt = demo.model.opt.timestep
        self.elapsed += dt
        if self.standing is None:
            error = self.goal - data.qpos[:2]
            both_feet = telemetry['leftFoot'] and telemetry['rightFoot']
            slow = np.max(np.abs(data.qvel[:2])) < .15
            if (self.elapsed > .65 and abs(error[1]) < .045 and abs(error[0]) < .14
                    and both_feet and slow):
                self.standing = StandingController(demo)
            elif self.elapsed > 14.:
                demo.failure = ('Walking did not reach a stable stance '
                                f'(remaining x={error[0]:+.3f} m, y={error[1]:+.3f} m).')
                return demo.standing.torque()
            else:
                yaw = self._yaw()
                c, s = math.cos(yaw), math.sin(yaw)
                velocity = np.array([[c, s], [-s, c]]) @ (1.05*error - .22*data.qvel[:2])
                velocity[0] -= .055  # Compensate for forward bias during loaded side steps.
                limit = min(.32, .0245 + .25*self.elapsed)
                turn = math.atan2(math.sin(self.heading-yaw), math.cos(self.heading-yaw))
                command = [*np.clip(velocity, -limit, limit), float(np.clip(2*turn, -.35, .35))]
                torque = self.policy.walking_torques(command)
                self.policy.counter += 1
                return torque
        if self.settle_elapsed >= 1.4:
            error = self.goal - data.qpos[:2]
            if not self.stop_requested and (abs(error[1]) > .055 or abs(error[0]) > .14):
                if self.recentered or not telemetry['holding']:
                    demo.failure = ('Could not settle at the receiving table '
                                    f'(remaining x={error[0]:+.3f} m, y={error[1]:+.3f} m).')
                    return self.standing.torque()
                # Resume from the actual settled stance with the same destination
                # and grip. Leave the standing controller active for this tick.
                standing = self.standing
                self.standing = None
                self.recentered = True
                self.elapsed = self.settle_elapsed = 0.
                self.policy.reset_gait()
                return standing.torque()
            return None
        self.settle_elapsed += dt
        return self.standing.torque()
