"""Three small plans, without ECBS and ROS, that test which dependencies the SADG classes allow to be switched."""
import logging
import sys

from sadg_controller.mapf.plan import Plan
from sadg_controller.sadg import dependency_group, sadg
from sadg_controller.sadg.compiler import compile_sadg
from sadg_controller.sadg.status import Status

LOG = logging.getLogger("cases")
LOG.setLevel(logging.ERROR)
DIMENSIONS = {"dimensions": {"x_offset": 0.0, "y_offset": 0.0, "resolution": 2.5}}


def quiet(*_args, **_kwargs):
    """Replace the debugging prints of the optimiser."""


sadg.print = quiet
dependency_group.print = quiet


def build(*routes):
    """One (row, column) cell per time step and agent; a repeated cell is a wait."""
    schedule = {f"agent{i}": [{"x": r, "y": c, "t": t} for t, (r, c) in enumerate(route)] for i, route in enumerate(routes)}
    graph = compile_sadg(Plan({"schedule": schedule}, DIMENSIONS), LOG)
    return graph, [graph.vertices_by_agent[f"agent{i}"] for i in range(len(routes))]


def first_step():
    """agent0 is leaving its start cell (0, 1), and agent1 waits to pass through this cell."""
    graph, v = build([(0, c) for c in range(1, 7)], [(2, 1), (1, 1), (1, 1), (0, 1), (0, 0)])
    v[0][0].set_status(Status.IN_PROGRESS)
    v[1][0].set_status(Status.COMPLETED)
    graph.optimize(5)
    return "agent1 may enter the cell that agent0 has not left yet" if v[1][1].can_execute() else None


def end_of_route():
    """agent1 follows agent0, and its route ends on the route of agent0."""
    graph, _ = build([(0, c) for c in range(6)], [(1, 1)] * 3 + [(0, 1), (0, 2), (0, 3)])
    try:
        graph.optimize(5)
    except AttributeError as exc:
        return f"optimize() stops: {exc}"
    return None


def corridor():
    """agent0 is entering the corridor (0, 1) to (0, 3); agent1 and agent2 wait at the other end."""
    way = [(0, 1), (0, 2), (0, 3)]
    graph, v = build([(0, 0)] + way + [(1, 3), (2, 3)],
                     [(0, 4)] * 6 + way[::-1] + [(1, 1), (2, 1)],
                     [(0, 5)] * 7 + [(0, 4)] + way[::-1] + [(1, 1), (1, 0)])
    v[0][0].set_status(Status.IN_PROGRESS)
    graph.optimize(5)
    return "agent1 may enter against agent0, which is already entering" if v[1][0].can_execute() else None


if __name__ == "__main__":
    results = {case.__name__: case() for case in (first_step, end_of_route, corridor)}
    for name, problem in results.items():
        print(f"[case] {name}: {'PROBLEM: ' + problem if problem else 'ok'}")
    sys.exit(1 if any(results.values()) else 0)
