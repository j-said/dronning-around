from enum import Enum, auto

from fpv.drone import Mission, Phase, Step
from fpv.handlers.common import LAND
from fpv.handlers.landing import wait_for_landing
from fpv.handlers.preparation import set_mode


class LandingStep(Enum):
    LAND = auto()
    TOUCHDOWN = auto()


def landing() -> Phase:
    def phase(then: Step, _abort: Step) -> Mission:
        return {
            LandingStep.LAND: set_mode(LAND, then=LandingStep.TOUCHDOWN),
            LandingStep.TOUCHDOWN: wait_for_landing(then=then),
        }

    return phase
