import mujoco as mj

from mj_model import cat, cat_leg
from mj_model.env import make_env, preview


def make_scene() -> mj.MjSpec:
    scene = make_env()
    scene.copy_during_attach = True
    scene.option.integrator = cat.cat.option.integrator
    torso_z = cat.height / 2 + cat_leg.upper_length + cat_leg.lower_length + cat_leg.radius
    frame = scene.worldbody.add_frame(pos=[0, 0, torso_z])
    scene.attach(cat.cat, prefix="cat_", frame=frame)
    scene.body("cat_torso").add_freejoint()
    return scene


if __name__ == "__main__":
    preview(make_scene())
