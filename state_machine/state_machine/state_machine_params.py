from __future__ import annotations
from typing import List, TYPE_CHECKING
from state_machine.state_types import StateType
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult, Parameter, ParameterType, FloatingPointRange, IntegerRange

if TYPE_CHECKING:
    from state_machine.state_machine import StateMachine

STATE_NAMES = [state.value for state in StateType]

class StateMachineParams:
    def __init__(self, node: StateMachine) -> None:
        self.node = node

        descriptor = ParameterDescriptor(
            description="Rate at which the state machine should run in Hz\n",
            read_only=False,
            type=ParameterType.PARAMETER_INTEGER,
            integer_range=[IntegerRange(from_value=10, to_value=100, step=1)]
        )
        node.set_descriptor("rate_hz", descriptor=descriptor)
        self.rate_hz: int = node.get_parameter("rate_hz").value
        
        descriptor = ParameterDescriptor(
            description=f"Initial state of the state machine\n One can choose between {STATE_NAMES}\n",
            type=ParameterType.PARAMETER_STRING,
            read_only=False,
        )
        node.set_descriptor("initial_state", descriptor=descriptor)
        self.initial_state: str = node.get_parameter("initial_state").value
        
        descriptor = ParameterDescriptor(
            description="Mode of the state machine\nChoose between dummy, timetrials, and head_to_head\n",
            type=ParameterType.PARAMETER_STRING,
            read_only=True,
        )
        node.set_descriptor("mode", descriptor=descriptor)
        self.mode: str = node.get_parameter("mode").value
        
        descriptor = ParameterDescriptor(
            description="Battery voltage below which the state machine warns about a low battery\n",
            type=ParameterType.PARAMETER_DOUBLE,
            read_only=False,
            floating_point_range=[FloatingPointRange(
                from_value=9.0,
                to_value=15.0,
                step=0.1)])
        node.set_descriptor("volt_threshold", descriptor=descriptor)
        self.volt_threshold: float = node.get_parameter("volt_threshold").value

        descriptor = ParameterDescriptor(
            description="Flag to force the state machine to be in a particular state\n",
            type=ParameterType.PARAMETER_BOOL,
            read_only=False,
        )
        node.set_descriptor("force_state", descriptor=descriptor)
        self.force_state: bool = node.get_parameter("force_state").value
        
        descriptor = ParameterDescriptor(
            description=f"State in which the state machine should be forced to be in, in case the force_state parameter is set to True\n One can choose between {STATE_NAMES}\n",
            type=ParameterType.PARAMETER_STRING,
            read_only=False,
        )
        node.set_descriptor("force_state_choice", descriptor=descriptor)
        self.force_state_choice = StateType(node.get_parameter("force_state_choice").value)

        descriptor = ParameterDescriptor(
            description="Distance from gb path for rejoining in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.0,
                to_value=5.0,
                step=0.1)])
        node.set_descriptor("gb_ego_width_m", descriptor=descriptor)
        self.gb_ego_width_m: float = node.get_parameter("gb_ego_width_m").value

        descriptor = ParameterDescriptor(
            description="lateral width within which we consider obstacles to be on the raceline in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.0,
                to_value=5.0,
                step=0.1)]
        )
        node.set_descriptor("lateral_width_gb_m", descriptor=descriptor)
        self.lateral_width_gb_m: float = node.get_parameter("lateral_width_gb_m").value
        
        descriptor = ParameterDescriptor(
            description="horizon considered for the global waypoints to check for obstacles in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=3.0,
                to_value=20.0,
                step=0.1)]
            )
        node.set_descriptor("gb_horizon_m", descriptor=descriptor)
        self.gb_horizon_m: float = node.get_parameter("gb_horizon_m").value

    def parameters_callback(self, parameters: List[Parameter]) -> SetParametersResult:
        for param in parameters:
            if param.name in ("initial_state", "force_state_choice") and param.value not in STATE_NAMES:
                return SetParametersResult(successful=False, reason=f"'{param.value}' is not one of {STATE_NAMES}")

        for param in parameters:
            match param.name:
                case "rate_hz":
                    self.rate_hz = param.value
                    if self.node.main_loop is not None:  # None while waiting for the first messages
                        self.node.main_loop.timer_period_ns = int(1e9 / param.value)
                case "initial_state":
                    self.initial_state = param.value
                    self.node.state = StateType(param.value)
                case "force_state_choice":
                    self.force_state_choice = StateType(param.value)
                case _:
                    self.__dict__[param.name] = param.value
            
            self.node.get_logger().info(f"Parameter '{param.name}' was set to {param.value}")

        return SetParametersResult(successful=True)
