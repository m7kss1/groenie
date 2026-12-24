from groenie.lab.transfer import cases, run
from groenie.lab.trial import Trial


def test_paired_sil_cases_replay():
    walk, fault = cases(19001, 1)
    a, b = run(walk), run(fault)
    assert a["build"] == b["build"]
    assert a == run(walk)
    assert a["off"] and not a["trip"] and a["forward_m"] > 0.2
    assert b["passed"] and b["frames"] == b["injected_at"]


def test_office_through_virtual_board():
    t = Trial("memory", sil=True)
    try:
        for _ in range(65):
            t.step()
        assert t.body.port.tick == 66 and t.explorer.motor.body is t.body
        t.body.port.bus.drop = 2
        t.step()
        assert t.result == "Board stopped (status)"
        assert not any(t.body.port.bus.enabled)
    finally:
        t.close()
