from enum import Enum, auto

from fpv.drone import Mission, Phase, Step
from fpv.handlers.guided import climb, take_off
from fpv.missions.prepare import prepare


class TakeoffStep(Enum):
    TAKE_OFF = auto()
    CLIMB = auto()


def takeoff(altitude: float) -> Phase:
    def phase(then: Step, abort: Step) -> Mission:
        return {
            **prepare()(TakeoffStep.TAKE_OFF, abort),
            TakeoffStep.TAKE_OFF: take_off(altitude, then=TakeoffStep.CLIMB),
            TakeoffStep.CLIMB: climb(then=then, abort=abort),
        }

    return phase
