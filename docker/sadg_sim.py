"""ROS-free simulator around the unmodified SADG classes and ECBS of this repository.

Not the authors' code: the paper's statistics scripts are not released. It follows the text of Sec. VII-A: every
delay interval a random 20 % of the fleet is stopped for the whole interval; ADG = same plan, same delays, order kept.
Variants: adg (never optimise), released (code as it is), corrected (two checks set from outside, see correct()).
"""
import argparse
import json
import logging
import multiprocessing as mp
import os
import random
import subprocess
import time
from itertools import product

import mip
from ament_index_python.packages import get_package_share_directory

from sadg_controller.mapf import problem as problem_mod
from sadg_controller.mapf.problem import MAPFProblem
from sadg_controller.mapf.roadmap import Roadmap
from sadg_controller.sadg import dependency_group as group_mod
from sadg_controller.sadg import sadg as sadg_mod
from sadg_controller.sadg import vertex as vertex_mod
from sadg_controller.sadg.compiler import compile_sadg
from sadg_controller.sadg.status import Status

LOG = logging.getLogger("sim")
LOG.setLevel(logging.ERROR)
NEG = float("-inf")
EPS = sadg_mod.EPSILON
SOLVES = []


def quiet(*_args, **_kwargs):
    """Replace the debugging prints of the optimiser (the whole model at every call)."""


sadg_mod.print = quiet
group_mod.print = quiet
_mip_optimize = mip.Model.optimize


def timed_optimize(self, *args, **kwargs):
    t0 = time.perf_counter()
    status = _mip_optimize(self, *args, **kwargs)
    values = [v.x for v in self.vars if v.name.startswith("dg_")] if self.num_solutions else []
    SOLVES.append({"solver_s": time.perf_counter() - t0, "status": status.name, "obj": self.objective_value,
                   "bins": len(values), "near_one": sum(1 for x in values if 0.5 < x and x != 1.0)})
    return status


mip.Model.optimize = timed_optimize


class LimitedSubprocess:
    """subprocess with a time limit, for the ECBS call inside MAPFProblem.solve."""

    PIPE = subprocess.PIPE
    limit = 60

    @classmethod
    def run(cls, *args, **kwargs):
        return subprocess.run(*args, timeout=cls.limit, check=False, **kwargs)


problem_mod.subprocess = LimitedSubprocess


def make_plan(roadmap_name, agents, seed, w=1.8):
    share = get_package_share_directory("sadg_controller")
    roadmap = Roadmap(f"{share}/data/roadmaps/{roadmap_name}")
    random.seed(seed)
    starts = roadmap.random_locations(agents)
    goals = roadmap.random_locations(agents)
    redraws = 0
    # an agent with start == goal has no vertex, and compile/optimize would raise IndexError
    while any(s.get_row_col() == g.get_row_col() for s, g in zip(starts, goals)):
        goals = roadmap.random_locations(agents)
        redraws += 1
    return MAPFProblem(roadmap, starts, goals, LOG).solve(suboptimality_factor=w), redraws


class Instance:
    def __init__(self, plan):
        self.sadg = compile_sadg(plan, LOG)
        self.agents = list(self.sadg.vertices_by_agent)
        self.vertices = [v for vs in self.sadg.vertices_by_agent.values() for v in vs]
        self.index = {id(v): n for n, v in enumerate(self.vertices)}
        self.groups = [g for gs in self.sadg.switchable_dep_groups.values() for g in gs]
        self.saved = [(g.first_head_active, getattr(g, "first_head_inactive", None),
                       g.contains_unswitchable_dependency) for g in self.groups]
        self.pairs = [d for g in self.groups for d in g.dependencies]
        self.first_vertex_groups = sum(any(d.forward.tail.get_vertex_idx() == 0 for d in g.dependencies)
                                       for g in self.groups)

    def reset(self):
        for v in self.vertices:
            v.set_status(Status.STAGED)
        for d in self.pairs:
            d.b = False
            d.forward.active = True
            if d.reverse is not None:
                d.reverse.active = False
        for g, (act, inact, flag) in zip(self.groups, self.saved):
            g.first_head_active = act
            g.first_head_inactive = inact
            g.contains_unswitchable_dependency = flag

    def correct(self):
        """OUR correction: no reverse exists for the first vertex of a route (paper, Alg. 2 line 20) or for the
        last one, wherever that dependency sits in its group."""
        for g in self.groups:
            if any(d.reverse is None or d.forward.tail.get_vertex_idx() == 0 for d in g.dependencies):
                g.contains_unswitchable_dependency = True

    def edges(self):
        for d in self.pairs:
            for dep in (d.forward, d.reverse):
                if dep is not None and dep.active:
                    yield self.index[id(dep.tail)], self.index[id(dep.head)]

    def analyse(self):
        """Own longest-path evaluation of the model: (cost or None if the graph has a cycle, pending cycle?)."""
        n = len(self.vertices)
        succ = [[] for _ in range(n)]
        indeg = [0] * n
        bound = [NEG] * n
        lasts = []
        for vs in self.sadg.vertices_by_agent.values():
            ids = [self.index[id(v)] for v in vs]
            lasts.append(ids[-1])
            for a, b in zip(ids, ids[1:]):
                succ[a].append(b)
                indeg[b] += 1
            for v, m in zip(vs, ids):
                if v.get_status() != Status.COMPLETED:
                    share = 0.5 if v.get_status() == Status.IN_PROGRESS else 1.0
                    bound[m] = share * v.get_expected_completion_time()
                    break
            else:
                bound[ids[-1]] = 0.0
        for a, b in self.edges():
            succ[a].append(b)
            indeg[b] += 1
        goal = [NEG] * n
        start = [NEG] * n
        stack = [m for m in range(n) if indeg[m] == 0]
        seen = set()
        while stack:
            m = stack.pop()
            seen.add(m)
            goal[m] = max(bound[m], start[m] + self.vertices[m].get_expected_completion_time() + EPS)
            for q in succ[m]:
                start[q] = max(start[q], goal[m] + EPS)
                indeg[q] -= 1
                if indeg[q] == 0:
                    stack.append(q)
        if len(seen) == n:
            return sum(goal[m] for m in lasts), False
        # cycle: does it involve only vertices that still have to be executed?
        left = {m for m in range(n) if m not in seen and self.vertices[m].get_status() != Status.COMPLETED}
        changed = True
        while changed:
            has_pred = {q for m in left for q in succ[m] if q in left}
            changed = len(has_pred) < len(left)
            left = has_pred
        return None, bool(left)

    def corrected_candidates(self, horizon):
        """What candidates() would give under correct() and staged_heads_only()."""
        return [g for g in self.groups if not any(d.reverse is None or d.forward.tail.get_vertex_idx() == 0
                                                  for d in g.dependencies)
                and all(d.forward.head.get_status() == Status.STAGED and d.reverse.head.get_status() == Status.STAGED
                        for d in g.dependencies) and g.within_horizon(horizon)]

    def candidates(self, horizon):
        return [g for g in self.groups if g.is_switchable() and g.within_horizon(horizon)]

    def brute_force(self, groups):
        best = None
        for mask in product((0, 1), repeat=len(groups)):
            flips = [d for on, g in zip(mask, groups) if on for d in g.dependencies]
            for d in flips:
                d.forward.active = not d.forward.active
                d.reverse.active = not d.reverse.active
            cost, _ = self.analyse()
            for d in flips:
                d.forward.active = not d.forward.active
                d.reverse.active = not d.reverse.active
            if cost is not None and (best is None or cost < best):
                best = cost
        return best


def staged_heads_only(self):
    """OUR correction of DependencyGroup.is_switchable: look at every head, not at one tracked head."""
    return not self.contains_unswitchable_dependency and all(
        d.forward.head.get_status() == Status.STAGED and d.reverse.head.get_status() == Status.STAGED
        for d in self.dependencies)


RELEASED_CHECK = group_mod.DependencyGroup.is_switchable


def simulate(inst, variant, delay, seed, horizon=5, speed=1.0, fraction=0.2, brute=0, trace=None):
    inst.reset()
    group_mod.DependencyGroup.is_switchable = RELEASED_CHECK
    if variant == "corrected":
        inst.correct()
        group_mod.DependencyGroup.is_switchable = staged_heads_only
    dt = 0.5 / speed
    every, interval = round(2 / dt), round(delay / dt) if delay else 0
    rng = random.Random(1000 * seed + delay)
    current = [vs[0] for vs in inst.sadg.vertices_by_agent.values()]
    n = len(current)
    left = [round(v.get_expected_completion_time() / dt) for v in current]
    finish = [None] * n
    delayed = set()
    clash = set()
    out = {"outcome": "ok", "opt_calls": 0, "switched": 0, "cycles": 0, "worse": 0, "broken_order": 0, "near_one": 0,
           "not_optimal": 0, "flaw_calls": 0, "max_gap": 0.0, "opt_s": [], "solver_s": [], "bf": []}
    idle = tick = 0

    def occupancy():
        used = {}
        for a in range(n):
            v = current[a]
            state = v.get_status()
            cells = [v.get_start_loc()] if state == Status.STAGED else [v.get_goal_loc()]
            if state == Status.IN_PROGRESS:
                cells.append(v.get_start_loc())
            for c in cells:
                other = used.setdefault((c.x, c.y), a)
                if other != a:
                    clash.add((min(a, other), max(a, other)))

    while None in finish:
        if interval and tick % interval == 0:
            delayed = set(rng.sample(range(n), round(fraction * n)))
        for v in current:
            if v.get_status() == Status.STAGED and v.can_execute():
                v.set_status(Status.IN_PROGRESS)
        occupancy()
        if variant != "adg" and tick % every == 0:
            groups = inst.candidates(horizon)
            if variant == "released" and out["flaw_calls"] == 0:
                out["flaw_calls"] += {id(g) for g in groups} != {id(g) for g in inst.corrected_candidates(horizon)}
            if groups:  # with no binary variable the optimisation changes nothing
                keep, _ = inst.analyse()
                small = brute and len(groups) <= brute and not any(d.reverse is None for g in groups for d in g.dependencies)
                best = inst.brute_force(groups) if small else None
                before = [d.b for d in inst.pairs]
                SOLVES.clear()
                t0 = time.perf_counter()
                try:
                    inst.sadg.optimize(horizon=horizon)
                except AttributeError as exc:
                    out["outcome"] = "crash: " + str(exc)
                    break
                out["opt_s"].append(time.perf_counter() - t0)
                solve = SOLVES[-1]
                out["solver_s"].append(solve["solver_s"])
                out["opt_calls"] += 1
                out["near_one"] += solve["near_one"]
                out["not_optimal"] += solve["status"] != "OPTIMAL"
                changed = [d for d, b in zip(inst.pairs, before) if d.b != b]
                out["switched"] += len(changed)
                out["broken_order"] += sum(d.get_active().head.get_status() != Status.STAGED for d in changed)
                cost, pending = inst.analyse()
                out["cycles"] += cost is None
                if cost is None or (keep is not None and cost > keep + 0.05):
                    out["worse"] += 1
                if cost is not None and solve["obj"] is not None:
                    out["max_gap"] = max(out["max_gap"], abs(cost - solve["obj"]))
                if best is not None:
                    out["bf"].append([len(groups), keep, best, cost, solve["obj"]])
                if pending:
                    out["pending_cycle"] = True
        moving = False
        done = []
        for a, v in enumerate(current):
            if v.get_status() == Status.IN_PROGRESS:
                moving = True
                if a not in delayed:
                    left[a] -= 1
                    if left[a] == 0:
                        done.append(a)
        for a in done:
            v = current[a]
            v.set_status(Status.COMPLETED)
            if v.has_next():
                current[a] = v.get_next()
                left[a] = round(current[a].get_expected_completion_time() / dt)
            else:
                finish[a] = (tick + 1) * dt
        occupancy()
        if trace is not None:
            trace.append([tick * dt, sum(f is not None for f in finish)])
        idle = 0 if moving else idle + 1
        tick += 1
        if idle > 60:
            out["outcome"] = "deadlock"
            break
    out["clashes"] = len(clash)
    out["sum_t"] = sum(finish) if None not in finish else None
    out["makespan"] = tick * dt
    return out


def unit(job):
    roadmap, agents, seed, opts = job
    if time.time() > opts["deadline"]:
        return []
    vertex_mod.NOMINAL_SPEED_M_PER_S = opts["speed"]
    base = {"roadmap": roadmap, "agents": agents, "seed": seed}
    t0 = time.time()
    try:
        plan, redraws = make_plan(roadmap, agents, seed)
    except (RuntimeError, subprocess.TimeoutExpired, FileNotFoundError) as exc:
        return [dict(base, plan_failed=type(exc).__name__, ecbs_s=time.time() - t0)]
    base.update(ecbs_s=time.time() - t0, redraws=redraws)
    inst = Instance(plan)
    base.update(vertices=len(inst.vertices), groups=len(inst.groups), first_vertex_groups=inst.first_vertex_groups)
    if inst.analyse()[0] is None:
        return [dict(base, plan_failed="cyclic SE-ADG")]
    rows = []
    for delay in opts["delays"]:
        for variant in ("adg", "released", "corrected"):
            if variant == "corrected" and rows[-1]["flaw_calls"] == 0:
                # the optimiser never saw a wrongly switchable group: both variants are the same run
                rows.append(dict(rows[-1], variant="corrected", copied=True))
                continue
            row = simulate(inst, variant, delay, seed, opts["horizon"], opts["speed"], 0.2, opts["brute"])
            rows.append(dict(base, delay=delay, variant=variant, horizon=opts["horizon"], load=os.getloadavg()[0], **row))
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--roadmaps", nargs="+", default=["test"])
    parser.add_argument("--agents", nargs="+", type=int, default=[6])
    parser.add_argument("--delays", nargs="+", type=int, default=[10])
    parser.add_argument("--seeds", nargs=2, type=int, default=[0, 5])
    parser.add_argument("--horizon", type=float, default=5)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--brute", type=int, default=0, help="brute-force check up to this many switches")
    parser.add_argument("--minutes", type=float, default=10)
    parser.add_argument("--procs", type=int, default=2)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    opts = {"delays": args.delays, "horizon": args.horizon, "speed": args.speed, "brute": args.brute,
            "deadline": time.time() + 60 * args.minutes}
    jobs = [(r, n, s, opts) for s in range(*args.seeds) for n in args.agents for r in args.roadmaps]
    with mp.Pool(args.procs, maxtasksperchild=4) as pool, open(args.out, "w", encoding="utf-8") as stream:
        for rows in pool.imap_unordered(unit, jobs):
            for row in rows:
                stream.write(json.dumps(row) + "\n")
            stream.flush()


if __name__ == "__main__":
    main()
