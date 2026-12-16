"""Finite State Machine (FSM) states for autonomous UAV mission execution."""

from enum import Enum, auto


class FlightState(Enum):
    """Explicit lifecycle states of the mission controller."""

    WAITING_FOR_SYSTEM = auto()
    PREARM_CHECK = auto()
    SETTING_GUIDED = auto()
    ARMING = auto()
    TAKING_OFF = auto()
    HOVERING = auto()
    PLANNING = auto()
    FOLLOWING_PATH = auto()
    OBSTACLE_STOP = auto()
    REPLANNING = auto()
    LANDING = auto()
    EMERGENCY_LANDING = auto()
    WAITING_FOR_LANDING = auto()
    FINISHED = auto()
    ERROR = auto()
