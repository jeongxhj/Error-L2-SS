from __future__ import annotations

from typing import TYPE_CHECKING

from state_machine.state_types import StateType

if TYPE_CHECKING:
    from state_machine.state_machine import StateMachine


def dummy_transition(state_machine: StateMachine) -> StateType:
    """GB_TRACK until the battery is low, then LOW_BAT for good"""
    if state_machine.state == StateType.LOW_BAT or state_machine.low_bat:
        return StateType.LOW_BAT
    return StateType.GB_TRACK


def timetrials_transition(state_machine: StateMachine) -> StateType:
    return StateType.GB_TRACK


def head_to_head_transition(state_machine: StateMachine) -> StateType:
    """TRAILING behind an obstacle on the raceline, GB_TRACK once it is gone and the car is close to the raceline"""
    if not state_machine._check_gbfree:
        return StateType.TRAILING
    if state_machine.state == StateType.TRAILING and not state_machine._check_close_to_raceline:
        return StateType.TRAILING
    return StateType.GB_TRACK
