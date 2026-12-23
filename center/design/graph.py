"""A labelled incidence graph. Dimensions and generated object names are not labels."""

import itertools
from functools import lru_cache

import networkx as nx

from .spec import DEFAULTS


def graph(m):
    g = nx.Graph()

    def link(a, b, label):
        # Explicit joint vertices also preserve parallel edges between links.
        mid = ("edge", len(g))
        g.add_node(mid, kind=label)
        g.add_edges_from([(a, mid), (mid, b)])
        return mid

    actuated = set(m.actuator_trnid[:, 0])
    joints = {}
    pulleys = {
        m.geom(i).name.removesuffix("_pulley")
        for i in range(m.ngeom)
        if m.geom(i).name.endswith("_pulley")
    }
    for i in range(1, m.nbody):
        if m.body(i).name == "payload":
            continue
        g.add_node(i, kind="base" if m.body(i).name == "base" else "link")
        for j in range(m.body_jntadr[i], m.body_jntadr[i] + m.body_jntnum[i]):
            if m.jnt_type[j] == 0:
                continue
            kind = ("drive" if j in actuated else "passive") + (
                " slide" if m.jnt_type[j] == 2 else " hinge"
            )
            axis = m.jnt_axis[j]
            kind += " " + "xyz"[int(abs(axis).argmax())]
            if m.jnt_stiffness[j]:
                kind += " spring"
            if m.joint(j).name in pulleys:
                kind += " remote"
            joints[j] = link(m.body_parentid[i], i, kind)
    for i in range(m.ntendon):
        start = m.tendon_adr[i]
        route = m.wrap_objid[start : start + m.tendon_num[i]]
        for a, b in itertools.pairwise(route):
            link(joints[a], joints[b], "tendon")
    for t, i, j in zip(m.eq_type, m.eq_obj1id, m.eq_obj2id):
        if t == 0:
            link(i, j, "closure")
        elif t == 2:
            link(joints[i], joints[j], "transmission")
    if g.number_of_nodes() == 0 or not nx.is_connected(g):
        raise ValueError("Mechanism has disconnected links")
    return g


def fingerprint(g):
    return nx.weisfeiler_lehman_graph_hash(
        g, node_attr="kind", iterations=8, digest_size=12
    )


def equivalent(a, b):
    return fingerprint(a) == fingerprint(b) and nx.is_isomorphic(
        a, b, node_match=nx.algorithms.isomorphism.categorical_node_match("kind", "")
    )


@lru_cache(maxsize=1)
def references():
    from .engine import compile_design

    return [
        graph(compile_design(dict(DEFAULTS, linkage=k))[2])
        for k in ("crank", "fourbar", "parallel", "serial", "klann", "jansen")
    ]


@lru_cache(maxsize=1024)
def original(genes):
    # Compare an isolated two-leg module, independent of arm/base symmetries.
    from .engine import compile_design

    g = graph(compile_design(dict(DEFAULTS, linkage="novel", genes=list(genes)))[2])
    return not any(equivalent(g, other) for other in references())
