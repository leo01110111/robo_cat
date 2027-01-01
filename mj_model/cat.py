import os
import shutil
import subprocess

import mujoco as mj
import mujoco.viewer

if __package__:
    from .cat_leg import spec as leg
else:
    from cat_leg import spec as leg

cat = mj.MjSpec()
cat.copy_during_attach = True
cat.option.integrator = mj.mjtIntegrator.mjINT_RK4

length = 0.20
width = 0.10
height = 0.05
x, y, z = length / 2, width / 2, height / 2
torso_mass = 0.5

torso = cat.worldbody.add_body(name="torso")
torso.add_geom(
    type=mj.mjtGeom.mjGEOM_BOX,
    size=[x, y, z],
    mass=torso_mass,
)

hips = {
    "front_left":  [ x,  y, -z],
    "front_right": [ x, -y, -z],
    "rear_left":   [-x,  y, -z],
    "rear_right":  [-x, -y, -z],
}

for name, position in hips.items():
    frame = torso.add_frame(pos=position)
    cat.attach(leg, prefix=name + "_", frame=frame)

if __name__ == "__main__":
    model = cat.compile()
    if os.getenv("DISPLAY") and shutil.which("glxinfo"):
        probe = subprocess.run(["glxinfo", "-B"], capture_output=True)
        if probe.returncode and b"BadValue" in probe.stderr and b"GLX" in probe.stderr:
            print("GLX context failed. Using Mesa software rendering.", flush=True)
            os.environ.update(__GLX_VENDOR_LIBRARY_NAME="mesa", LIBGL_ALWAYS_SOFTWARE="1")
    mujoco.viewer.launch(model)
