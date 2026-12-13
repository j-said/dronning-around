from enum import Enum, auto

from fpv.drone import Mission, Phase, Step
from fpv.handlers.guided import hover


class WaitStep(Enum):
    WAIT = auto()


def wait(duration: float) -> Phase:
    def phase(then: Step, _abort: Step) -> Mission:
        return {WaitStep.WAIT: hover(duration, then=then)}

    return phase
