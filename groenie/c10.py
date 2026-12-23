"""C10 is a tethered test configuration with 15 stock XL330s."""

from . import ROOT
from .servos import Drive
from .sim import Simulation

XML = ROOT / "build/C10/groenie.xml"
PROFILE = ROOT / "model/C10/walk.json"


def bench_sim(voltage=5.0, delay_ms=20, visual=False, targets=False):
    if not XML.exists():
        raise FileNotFoundError("Generate C10 mass properties with make hardware-model")
    # The C10 MJCF already references the correct frame and sensor meshes.
    xml = XML.with_name("groenie-visual.xml") if visual else XML
    return Simulation(
        visual=False,
        calibration=targets,
        physics=xml,
        drive=Drive(voltage=voltage, delay_ms=delay_ms, plastic_only=True),
    )
