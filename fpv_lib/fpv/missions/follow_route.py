"""Route flight with replanning: needs MapLink, ScanLink and FlightLog."""

from enum import Enum, auto

from fpv.drone import Mission, Phase, Step
from fpv.handlers.route import RouteFollower
from fpv.navigation.navigator import Navigator
from fpv.navigation.safety import Guard


class RouteStep(Enum):
    FOLLOW = auto()


def follow_route(navigator: Navigator, max_speed: float, guard: Guard) -> Phase:
    def phase(then: Step, abort: Step) -> Mission:
        follower = RouteFollower(navigator, max_speed, guard, then, abort)
        return {RouteStep.FOLLOW: follower.tick}

    return phase
