"""Display-only kinematics for the two geared four-bars of the Jibot1 CAD."""
import cmath
import math


def _xz(xyz):
    return complex(xyz[0], xyz[2])


class JawKinematics:
    """Solve the loop explicitly: mj_forward alone does not enforce equality constraints."""

    def __init__(self, model):
        right = model.joint("axis005")
        left = model.joint("jaw_gear_left")
        self.low = max(right.range[0], -left.range[1])
        self.high = min(right.range[1], -left.range[0])
        self.sides = []
        for side, name, gear, sign in (("r", "right", right, 1), ("l", "left", left, -1)):
            origin = _xz(model.body("gear_" + side).pos)
            crank = _xz(model.body("jaw_" + side).pos)
            pivot = _xz(model.body("link_" + side).pos)
            finger = _xz(model.site("jaw_loop_" + side).pos)
            link = _xz(model.site("link_loop_" + side).pos)
            # The other circle intersection folds the linkage through itself.
            branch = math.copysign(1, ((pivot-origin-crank).conjugate()*finger).imag)
            self.sides.append((int(gear.qposadr[0]),
                               int(model.joint("jaw_"+name+"_passive").qposadr[0]),
                               int(model.joint("jaw_"+name+"_link").qposadr[0]),
                               sign, origin, crank, pivot, finger, link, branch))

    def apply(self, qpos, pulse, settings):
        """Estimate a gear angle from the two P endpoints, with no hardware writes."""
        jaw = settings["jaw"]
        stroke = jaw["closed"] - jaw["open"]
        opening = (jaw["closed"] - pulse) / stroke if stroke else 0.0
        ppd = max(0.01, float(settings["axes"]["005"]["ppd"]))
        # Until a real pad gap is measured, anchor closed at the CAD lower stop.
        degrees = max(0.0, min(float(jaw["max_deg"]), abs(stroke) / ppd))
        travel = min(self.high - self.low, math.radians(degrees))
        self.apply_angle(qpos, self.low + max(0.0, min(1.0, opening)) * travel)

    def apply_angle(self, qpos, angle):
        angle = max(self.low, min(self.high, angle))
        for motor, passive, rod, sign, origin, crank, pivot, finger, link, branch in self.sides:
            q = sign*angle
            # Positive Y rotations are clockwise in the X+iZ plane.
            pin = origin + crank*cmath.exp(-1j*q)
            delta = pivot-pin
            distance = abs(delta)
            along = (abs(finger)**2 - abs(link)**2 + distance**2)/(2*distance)
            height = math.sqrt(max(0.0, abs(finger)**2 - along**2))
            joint = pin + (delta/distance)*complex(along, branch*height)
            qpos[motor] = q
            qpos[passive] = cmath.phase(finger/(joint-pin)) - q
            qpos[rod] = cmath.phase(link/(joint-pivot))

