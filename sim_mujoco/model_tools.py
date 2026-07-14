# sim_mujoco/model_tools.py

from pathlib import Path

import mujoco


REPO_ROOT = Path(__file__).resolve().parents[1]
URDF = REPO_ROOT / "robots/b2_z1_description/urdf/b2_z1_p.urdf"
OUT = REPO_ROOT / "sim_mujoco/models/b2_z1_raw.xml"

OUT.parent.mkdir(parents=True, exist_ok=True)
model = mujoco.MjModel.from_xml_path(str(URDF))

# Python binding 的参数形式可能随版本略有差异；
# 当前接口对应底层 mj_saveLastXML。
mujoco.mj_saveLastXML(str(OUT), model)

print(
    f"Saved canonical MJCF to {OUT} "
    f"(nbody={model.nbody}, njnt={model.njnt}, ngeom={model.ngeom})"
)
