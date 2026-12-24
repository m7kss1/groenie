"""One physical model for the controller, office, bench and browser."""

import mujoco as mj

from . import ROOT

OUT = ROOT / "build/v01"
XML = OUT / "groenie.xml"
VISUAL = OUT / "groenie-visual.xml"
PROFILE = ROOT / "model/v01/walk.json"
TEMPLATE = ROOT / "model/mujoco/groenie.xml"


def build_model(*, visual=True, calibration=True, physics=None):
    if physics is None:
        physics = VISUAL if visual else XML
        if not physics.is_file():
            raise FileNotFoundError("Run make twin to build the MuJoCo model.")
    spec = physics if isinstance(physics, mj.MjSpec) else mj.MjSpec.from_file(str(physics))
    if not calibration:
        for geom in list(spec.worldbody.geoms):
            if geom.group == 1:
                spec.delete(geom)
    return spec.compile()
