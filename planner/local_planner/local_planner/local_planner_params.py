from __future__ import annotations
from typing import TYPE_CHECKING
from rcl_interfaces.msg import ParameterDescriptor, ParameterType, IntegerRange

if TYPE_CHECKING:
    from local_planner.local_planner import LocalPlanner


class LocalPlannerParams:
    def __init__(self, node: LocalPlanner) -> None:
        self.node = node

        descriptor = ParameterDescriptor(
            description="Rate at which the local planner should run in Hz\n",
            type=ParameterType.PARAMETER_INTEGER,
            read_only=False,
            integer_range=[IntegerRange(from_value=10, to_value=100, step=1)],
        )
        node.set_descriptor("rate_hz", descriptor=descriptor)
        self.rate_hz: int = node.get_parameter("rate_hz").value

        descriptor = ParameterDescriptor(
            description="Number of local waypoints published, 1 waypoint every 0.1 meter\n",
            type=ParameterType.PARAMETER_INTEGER,
            read_only=False,
            integer_range=[IntegerRange(from_value=40, to_value=200, step=5)],
        )
        node.set_descriptor("n_loc_wpnts", descriptor=descriptor)
        self.n_loc_wpnts: int = node.get_parameter("n_loc_wpnts").value
