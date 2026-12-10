from enum import Enum, auto

import pytest

from fpv.drone import Drone, End, Handler, Mission, Phase, Step
from fpv.missions.chain import AbortStep, chain


class FirstStep(Enum):
    A = auto()
    B = auto()


class SecondStep(Enum):
    C = auto()


def goes_to(step: Step) -> Handler:
    def handler(_drone: Drone) -> Step | None:
        return step

    return handler


def first() -> Phase:
    def phase(then: Step, _abort: Step) -> Mission:
        return {FirstStep.A: goes_to(FirstStep.B), FirstStep.B: goes_to(then)}

    return phase


def second() -> Phase:
    def phase(then: Step, _abort: Step) -> Mission:
        return {SecondStep.C: goes_to(then)}

    return phase


def walk(mission: Mission) -> list[Step]:
    """Follows handlers from the first step until a mission end."""
    step: Step = next(iter(mission))
    visited = [step]

    while not isinstance(step, End):
        next_step = mission[step](None)  # type: ignore[arg-type]
        assert next_step is not None
        step = next_step
        visited.append(step)

    return visited


def test_phases_run_in_order_and_end_with_done():
    mission = chain(first(), second())

    assert walk(mission) == [FirstStep.A, FirstStep.B, SecondStep.C, End.DONE]


def test_first_step_of_the_mission_is_the_first_step_of_the_first_phase():
    assert next(iter(chain(second(), first()))) is SecondStep.C


def test_every_phase_gets_the_shared_abort_step():
    aborts: list[Step] = []

    def recording() -> Phase:
        def phase(then: Step, abort: Step) -> Mission:
            aborts.append(abort)
            return {SecondStep.C: goes_to(then)}

        return phase

    mission = chain(first(), recording())

    assert aborts == [AbortStep.ABORT]
    assert {AbortStep.ABORT, AbortStep.ABORT_TOUCHDOWN} <= mission.keys()


def test_the_same_phase_twice_is_rejected():
    with pytest.raises(ValueError, match="used twice"):
        chain(first(), first())


def test_empty_chain_has_only_the_abort_branch():
    assert list(chain()) == [AbortStep.ABORT, AbortStep.ABORT_TOUCHDOWN]
