import pytest

from lumina.t1_pyrua_office_program import Program, ProgramError, YieldObservation


def test_checks_motion_receipt_and_suspends_at_fresh_observation():
    called = []

    def goto(place):
        called.append(place)
        return {"ok": True}

    def observe():
        called.append("camera")
        raise YieldObservation

    plan = Program({"goto": goto, "observe": observe})
    assert plan.run('receipt = robo.goto("printer")\nif receipt.ok:\n    robo.observe()\nrobo.goto("other")') == "observation"
    assert called == ["printer", "camera"]


def test_rejects_disallowed_code_before_dispatch():
    called = []
    plan = Program({"goto": called.append})
    with pytest.raises(ProgramError):
        plan.run('robo.goto("printer")\nimport os')
    assert not called


def test_uses_state_from_previous_cell_and_handles_a_failed_receipt():
    called = []
    plan = Program({"goto": lambda place: {"ok": False}, "report": called.append})
    plan.run('receipt = robo.goto("reception")')
    plan.run('if receipt.ok:\n    robo.report("arrived")\nelse:\n    robo.report("blocked")')
    assert called == ["blocked"]


def test_boolean_expressions_short_circuit_and_return_operand_values():
    called = []
    plan = Program({'report': called.append})
    plan.run("robo.report('ready' or missing.field)\n"
             "robo.report(0 and missing.field)\n"
             "robo.report((None or 'first') and 'second' and 'last')")
    assert called == ['ready', 0, 'last']
    with pytest.raises(ProgramError):
        plan.run("robo.report('started')\nrobo.report(True or robo.report('hidden'))")
    assert called == ['ready', 0, 'last']
