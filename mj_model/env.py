import os
import shutil
import subprocess

import mujoco as mj
import mujoco.viewer


def make_env() -> mj.MjSpec:
    spec = mj.MjSpec()
    spec.add_texture(
        name="checker",
        type=mj.mjtTexture.mjTEXTURE_2D,
        builtin=mj.mjtBuiltin.mjBUILTIN_CHECKER,
        width=256, height=256,
        rgb1=[0.32, 0.37, 0.42],
        rgb2=[0.42, 0.47, 0.52],
    )
    floor = spec.add_material(name="floor", texuniform=True, texrepeat=[2, 2])
    floor.textures[mj.mjtTextureRole.mjTEXROLE_RGB] = "checker"
    spec.worldbody.add_geom(
        name="ground",
        type=mj.mjtGeom.mjGEOM_PLANE,
        pos=[0, 0, 0],
        size=[0, 0, 0.1],
        material="floor",
    )
    spec.worldbody.add_light(
        name="key",
        type=mj.mjtLightType.mjLIGHT_DIRECTIONAL,
        pos=[0.5, 0, 1],
        dir=[-0.5, 0, -1],
        diffuse=[0.7, 0.65, 0.6],
        castshadow=True,
    )
    spec.worldbody.add_light(
        name="fill",
        type=mj.mjtLightType.mjLIGHT_DIRECTIONAL,
        pos=[-1, 1, 1],
        dir=[1, -1, -1],
        diffuse=[0.25, 0.3, 0.35],
        castshadow=False,
    )
    return spec


def configure_graphics() -> None:
    if os.getenv("DISPLAY") and shutil.which("glxinfo"):
        probe = subprocess.run(["glxinfo", "-B"], capture_output=True)
        if probe.returncode and b"BadValue" in probe.stderr and b"GLX" in probe.stderr:
            print("GLX context failed. Using Mesa software rendering.", flush=True)
            os.environ.update(__GLX_VENDOR_LIBRARY_NAME="mesa", LIBGL_ALWAYS_SOFTWARE="1")


def preview(spec: mj.MjSpec) -> None:
    model = spec.compile()
    configure_graphics()
    mujoco.viewer.launch(model)


if __name__ == "__main__":
    preview(make_env())
