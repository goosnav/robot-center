"""Bounded, resumable gait search. No hardware transport is imported here."""

import math
from copy import deepcopy

import numpy as np

from . import gait


def command_for(kind):
    return (
        {"forward": 0.0, "turn": 1.0}
        if kind == "turn"
        else {"forward": 1.0, "turn": 0.0}
    )


def evaluate(sim, controller, command, seconds=4.0, seed=None, record=False):
    if seed is None:
        sim.reset()
    else:
        sim.randomize(seed)
    sim.gait = controller
    frames = [sim.frame()] if record else []
    peak = 0.0
    angle = 0.0
    last = 0.0
    torque = 0.0
    for i in range(round(seconds / sim.period)):
        sim.advance(command)
        if i % 5 == 4 or sim.fallen:
            m = sim.metrics()
            peak = max(peak, m["closure"])
            angle += math.remainder(m["yaw"] - last, math.tau)
            last = m["yaw"]
            torque = max(torque, float(np.abs(sim.d.actuator_force).max()))
        if record:
            frames.append(sim.frame())
        if sim.fallen:
            break
    m = sim.metrics()
    m["turn"] = angle
    m["peakClosure"] = peak
    m["peakTorque"] = torque
    m["speed"] = m["distance"] / seconds
    m["duration"] = sim.d.time
    m["score"] = score(m, command, controller["kind"], seconds)
    if record:
        return m, frames
    return m


def score(m, c, kind, seconds):
    if (
        m["fallen"]
        or m["peakClosure"] > 0.002
        or not np.isfinite([m[k] for k in ("distance", "turn", "energy")]).all()
    ):
        return -8.0 + m["duration"] / seconds
    cost = (0.012 * m["energy"] + 0.4 * m["slip"]) / seconds
    if kind == "jump":
        return 33 * m["rise"] + 7 * m["flight"] - 0.8 * abs(m["distance"]) - cost
    if kind == "rock":
        return -abs(m["distance"]) - cost + 0.005 * m["steps"]
    if abs(c["turn"]) > 0.5:
        return (
            1.8 * m["turn"] * c["turn"] - 2 * abs(m["distance"]) - abs(m["lateral"])
        ) / seconds - cost
    return (
        (17 if kind == "fast" else 12) * m["distance"] * c["forward"]
        - 3 * abs(m["lateral"])
        - 0.48 * abs(m["turn"])
    ) / seconds - cost


def benchmark(sim, g, seed, seconds=3.0):
    commands = [command_for(g["kind"])]
    if g["kind"] in ("walk", "fast"):
        commands += [
            {"forward": -1.0, "turn": 0.0},
            {"forward": 0.0, "turn": 1.0},
            {"forward": 0.0, "turn": -1.0},
        ]
    elif g["kind"] == "turn":
        commands.append({"forward": 0.0, "turn": -1.0})
    runs = [evaluate(sim, g, c, seconds, seed + i) for i, c in enumerate(commands)]
    out = {
        k: runs[0][k]
        for k in ["distance", "speed", "energy", "turn", "slip", "rise", "flight"]
    }
    scores = [m["score"] for m in runs]
    out["score"] = (
        float(0.6 * scores[0] + 0.4 * np.mean(scores[1:]))
        if len(scores) > 1
        else scores[0]
    )
    out["falls"] = sum(int(m["fallen"]) for m in runs)
    out["score"] -= 0.6 * out["falls"]
    return out


class Evolution:
    """CMA-ES with covariance path, rank-one and rank-mu updates in normalized coordinates."""

    def __init__(self, p, g, state):
        self.params = p["parameters"]
        self.keys = list(self.params)
        self.n = n = len(self.keys)
        self.low = np.array([v["min"] for v in self.params.values()])
        self.span = np.array([v["max"] for v in self.params.values()]) - self.low
        self.mean = np.array(
            state.get(
                "mean", ([g["params"][k] for k in self.keys] - self.low) / self.span
            )
        )
        self.sigma = state.get("sigma", 0.14)
        self.C = np.array(state.get("C", np.eye(n)))
        self.pc = np.array(state.get("pc", np.zeros(n)))
        self.ps = np.array(state.get("ps", np.zeros(n)))
        self.count = state.get("count", 0)

    def generation(self, sim, g, rng, seed):
        n = self.n
        size = 4 + int(3 * math.log(n))
        mu = size // 2
        w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
        w /= w.sum()
        eff = 1 / (w @ w)
        cc = (4 + eff / n) / (n + 4 + 2 * eff / n)
        cs = (eff + 2) / (n + eff + 5)
        c1 = 2 / ((n + 1.3) ** 2 + eff)
        cmu = min(1 - c1, 2 * (eff - 2 + 1 / eff) / ((n + 2) ** 2 + eff))
        damp = 1 + 2 * max(0, math.sqrt((eff - 1) / (n + 1)) - 1) + cs
        e, B = np.linalg.eigh(self.C)
        scales = np.sqrt(np.maximum(e, 1e-10))
        samples = np.clip(
            self.mean + self.sigma * ((rng.normal(size=(size, n)) * scales) @ B.T), 0, 1
        )
        candidates = []
        for x in samples:
            q = deepcopy(g)
            q["params"] = {
                k: float(np.clip(v, self.params[k]["min"], self.params[k]["max"]))
                for k, v in zip(self.keys, self.low + self.span * x)
            }
            candidates.append((benchmark(sim, q, seed, 2.6), q))
        rank = np.argsort([-a["score"] for a, b in candidates])
        delta = (samples[rank[:mu]] - self.mean) / self.sigma
        d = w @ delta
        self.mean += self.sigma * d
        self.ps = (1 - cs) * self.ps + math.sqrt(cs * (2 - cs) * eff) * B @ (
            (B.T @ d) / scales
        )
        self.count += 1
        norm = np.linalg.norm(self.ps)
        expected = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        ok = (
            norm / math.sqrt(1 - (1 - cs) ** (2 * self.count))
            < (1.4 + 2 / (n + 1)) * expected
        )
        self.pc = (1 - cc) * self.pc + int(ok) * math.sqrt(cc * (2 - cc) * eff) * d
        self.C = (
            (1 - c1 - cmu) * self.C
            + c1 * (np.outer(self.pc, self.pc) + int(not ok) * cc * (2 - cc) * self.C)
            + cmu * ((delta.T * w) @ delta)
        )
        self.sigma = float(
            np.clip(
                self.sigma * math.exp(cs / damp * (norm / expected - 1)), 0.008, 0.35
            )
        )
        return candidates[int(rank[0])][1], {
            "mean": self.mean.tolist(),
            "sigma": self.sigma,
            "C": self.C.tolist(),
            "pc": self.pc.tolist(),
            "ps": self.ps.tolist(),
            "count": self.count,
        }


def ppo(sim, g, rng, seed, state):
    """Phase-conditioned Gaussian residual actor, linear value baseline and clipped PPO.
    Sample a correction every three 40 ms ticks, compute GAE backwards per trajectory.
    At export only the mean actor is needed on the SBC.
    """
    n = len(sim.drives)
    actor = np.array(
        state.get("actor", g.get("policy", np.zeros((n, 10)))), dtype=float
    )
    critic = np.array(state.get("critic", np.zeros(10)), dtype=float)
    sigma = 0.16
    batch = []
    g = deepcopy(g)
    for j in range(6):
        c = command_for(g["kind"])
        if g["kind"] in ("walk", "fast", "turn") and j >= 3:
            if j == 3 and g["kind"] != "turn":
                c = {"forward": -1.0, "turn": 0.0}
            else:
                c = {"forward": 0.0, "turn": 1.0 if j % 2 else -1.0}
        sim.randomize(seed + j)
        trial = deepcopy(g)
        sim.gait = trial
        trace = []
        prev = sim.metrics()
        for _ in range(28):
            obs = np.array(
                gait.features(
                    sim.moving_time * g["params"]["hz"],
                    c["forward"] * sim.profile.get("forwardSign", 1),
                    c["turn"],
                )
            )
            mu = actor @ obs
            z = mu + rng.normal(size=n) * sigma
            # Bias-only policy holds this stochastic action for 120 ms.
            trial["policy"] = [[float(v)] + [0.0] * 9 for v in z]
            for i in range(3):
                sim.advance(c)
                if sim.fallen:
                    break
            now = sim.metrics()
            reward = 12 * c["forward"] * (now["distance"] - prev["distance"]) + 1.8 * c[
                "turn"
            ] * math.remainder(now["yaw"] - prev["yaw"], math.tau)
            if g["kind"] == "jump":
                reward = 5 * max(0, now["height"] - sim.start_height)
            reward -= 0.3 * (now["slip"] - prev["slip"]) + 0.01 * (
                now["energy"] - prev["energy"]
            )
            reward -= 3 * int(sim.fallen or now["closure"] > 0.002)
            trace.append((obs, z, mu, float(reward), critic @ obs))
            prev = now
            if sim.fallen:
                break
        nxt = adv = 0.0
        for obs, z, mu, r, val in reversed(trace):
            adv = r + 0.985 * nxt - val + 0.985 * 0.95 * adv
            nxt = val
            batch.append((obs, z, mu, adv, adv + val))
    x, y, old, advantages, returns = map(np.array, zip(*batch))
    advantages = (advantages - advantages.mean()) / (advantages.std() + 1e-8)
    for _ in range(5):
        mean = x @ actor.T
        ratio = np.exp(
            np.clip(
                (((y - old) ** 2 - (y - mean) ** 2).sum(1)) / (2 * sigma**2), -12, 12
            )
        )
        active = np.where(advantages >= 0, ratio < 1.2, ratio > 0.8)
        grad = (
            ((advantages * ratio * active)[:, None] * (y - mean)).T
            @ x
            / (len(x) * sigma**2)
        )
        actor += 0.009 * grad / max(1.0, np.linalg.norm(grad))
        actor = np.clip(actor, -3.0, 3.0)
        critic += 0.04 * x.T @ (returns - x @ critic) / len(x)
    g["policy"] = actor.tolist()
    return g, {"actor": actor.tolist(), "critic": critic.tolist()}


def epoch(sim, initial, method, seed, index, state):
    rng = np.random.default_rng([seed, index])
    sample = int(rng.integers(2**30))
    if method == "cma":
        return Evolution(sim.profile, initial, state).generation(
            sim, initial, rng, sample
        )
    if method == "ppo":
        return ppo(sim, initial, rng, sample, state)
    raise ValueError("Unknown optimizer")
