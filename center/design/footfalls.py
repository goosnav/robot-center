"""Sample actual ground contacts independently of the controller's phase clock.

One sample per 10 ms command interval. The bit for leg N is 1 << (N-1).
The raster retains raw contacts, including chatter. Event detection requires
sustained stances on both sides of a swing and ignores partial cycles.
"""

import numpy as np

DT = 0.01


def _spans(values):
    """Half-open runs of true samples, including both recording boundaries."""
    edges = np.flatnonzero(np.diff(values, prepend=False, append=False))
    return edges.reshape(-1, 2)


def _stance(values):
    # Bridge a single missed sample and suppress isolated impact spikes.
    state = values.copy()
    state[1:-1] |= values[:-2] & values[2:]
    state &= np.r_[False, state[:-1]] | np.r_[state[1:], False]
    return state


def _landings(stance, foot, base_x):
    """Mark full plant → lifted swing → advanced plant sequences.

    Require 2 mm over ground, 1 mm relative to the chassis and 1 mm lift
    above both endpoint heights. All measurements are in the course frame.
    This excludes tapping in place, sliding and rigid whole-body bouncing.
    """
    cycles = []
    for start, end in _spans(~stance):
        if start == 0 or end == len(stance) or end - start < 3:
            continue
        prior = start - 1
        dx = foot[end, 0] - foot[prior, 0]
        if dx < 0.002 or dx - (base_x[end] - base_x[prior]) < 0.001:
            continue
        lifted = foot[start:end, 2].max() - max(foot[prior, 2], foot[end, 2])
        if lifted >= 0.001:
            cycles.append(int(end))
    return cycles


def measure(task, masks, blocked, feet, base_x, record=False):
    """Summarize unloaded swings, support duty and recovered aerial phases."""
    legs = feet.shape[1]
    landings, duty = [], []
    for i in range(legs):
        planted = masks & (1 << i) != 0
        landings.append(_landings(_stance(planted), feet[:, i], base_x))
        duty.append(float(np.mean(planted)))

    steps = [len(times) for times in landings]

    # Contact between terrain and any non-shoe part interrupts flight.
    airborne = (masks == 0) & ~blocked
    support = _stance(masks > 0)
    flights = []
    longest = 0
    for start, end in _spans(airborne):
        if (
            end - start >= 2
            and start > 0
            and end < len(masks)
            and support[start - 1]
            and support[end]
        ):
            flights.append([int(start), int(end)])
            longest = max(longest, end - start)

    # A sequence of ordinary steps followed by an unrelated burst of
    # hopping or impact chatter is not evidence of running.
    plants = {sample for leg in landings for sample in leg}
    flight_landings = sum(end in plants for _, end in flights)

    # Dynamic support and complete aerial phases are both admissible.
    # Pogo jumps cannot qualify through repeated all-feet impacts alone.
    staggered = np.count_nonzero((masks != 0) & (masks != (1 << legs) - 1))
    reason = ""
    if min(steps) < 2:
        reason = "Need two lifted forward steps per leg"
    elif staggered < 6:
        reason = "Feet must exchange support"
    elif task == "run" and flight_landings < 2:
        reason = "Need two airborne phases ending in forward steps"
    elif any(end - start >= 5 for start, end in _spans(blocked)):
        reason = "Sustained body or side contact with terrain"
    result = {
        "steps": sum(steps),
        "stepsByLeg": steps,
        "dutyByLeg": duty,
        "flights": len(flights),
        "flightLandings": flight_landings,
        "airborne": float(longest * DT),
        "gaitPass": not reason,
        "gaitReason": reason or "Completed",
    }
    if record:
        result["footfalls"] = {
            "dt": DT,
            "masks": masks.tolist(),
            "blocked": blocked.astype(int).tolist(),
            "landings": landings,
            "flights": flights,
        }
    return result


class Footfalls:
    """Read active MuJoCo contacts and sole centers without altering dynamics."""

    def __init__(self, m, base, legs, count):
        self.base = base
        # Terrain includes the floor and any fixed obstacle. Other movable
        # objects and internal linkage contacts cannot count as footholds.
        self.geom = [
            -1 if body == 0 else 0 if m.body_rootid[body] == base else None
            for body in m.geom_bodyid
        ]
        self.soles = []
        for i in range(legs):
            prefix = f"leg{i + 1}_"
            self.soles.append(m.geom(prefix + "sole").id)
            for suffix in ("sole", "heel", "toe"):
                try:
                    geom = m.geom(prefix + suffix)
                except KeyError:
                    continue
                self.geom[geom.id] = 1 << i
        self.masks = np.zeros(count, dtype=np.uint16)
        self.blocked = np.zeros(count, dtype=bool)
        self.feet = np.empty((count, legs, 3))
        self.base_x = np.empty(count)
        self.samples = 0

    def sample(self, d):
        i = self.samples
        self.samples += 1
        self.feet[i] = d.geom_xpos[self.soles]
        self.base_x[i] = d.xpos[self.base, 0]
        if not d.ncon:
            return
        # Elliptic friction cones store normal load in the first constraint.
        contacts = d.contact
        force = d.efc_force
        mask = 0
        for (a, b), row, nz in zip(
            contacts.geom.tolist(),
            contacts.efc_address.tolist(),
            contacts.frame[:, 2].tolist(),
        ):
            if row < 0 or force[row] <= 0:
                continue
            a, b = self.geom[a], self.geom[b]
            if b == -1:
                a, b, nz = b, a, -nz
            if a != -1 or b is None:
                continue
            if b > 0 and nz > 0.5:
                mask |= b
            else:
                self.blocked[i] = True
        self.masks[i] = mask

    def result(self, task, record):
        n = self.samples
        if not n:
            return {}
        return measure(
            task,
            self.masks[:n],
            self.blocked[:n],
            self.feet[:n],
            self.base_x[:n],
            record,
        )
