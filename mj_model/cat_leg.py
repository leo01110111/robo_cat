import mujoco as mj
import mujoco.viewer

# Logging to terminal instead of file
log = mj.MjLogConfig.get()
log.logto_file = False
log.set()

# Settings
upper_length = 0.09
lower_length = 0.09
radius = 0.02
upper_density = 1240.0  # kg/m³ the density of water
lower_density = 1240.0  # kg/m³

actuator_settings = [
    ("hip_x",      "hip",  [1, 0, 0]),
    ("hip_y",      "hip",  [0, 1, 0]),
    ("hip_z",      "hip",  [0, 0, 1]),
    ("knee_motor", "knee", [1, 0, 0]),
]

# Building the model
spec = mj.MjSpec()

upper_leg = spec.worldbody.add_body(name="upper_leg")
upper_leg.add_joint(
    name="hip",
    type=mj.mjtJoint.mjJNT_BALL,
)
upper_leg.add_geom(
    density=upper_density,
    type=mj.mjtGeom.mjGEOM_CAPSULE,
    size=[radius, 0, 0],
    fromto=[0, 0, 0, 0, 0, -upper_length],
)

lower = upper_leg.add_body(name="lower_leg", pos=[0, 0, -upper_length])
lower.add_joint(
    name="knee",
    type=mj.mjtJoint.mjJNT_HINGE,
    axis=[0, 1, 0],
)
lower.add_geom(
    density=lower_density,
    type=mj.mjtGeom.mjGEOM_CAPSULE,
    size=[radius, 0, 0],
    fromto=[0, 0, 0, 0, 0, -lower_length],
)

# Adding the actuators
for name, joint, axis in actuator_settings:
    motor = spec.add_actuator(
        name=name,
        trntype=mj.mjtTrn.mjTRN_JOINT,
        target=joint,
        gear=axis + [0, 0, 0],
    )
    motor.set_to_motor()

spec.option.integrator = mj.mjtIntegrator.mjINT_RK4

# If run as main, display the leg in a viewer
if __name__ == "__main__":
    model = spec.compile()
    for name in ("upper_leg", "lower_leg"):
        body = model.body(name)
        print(f"{name} mass = {body.mass[0]:.6f} kg")
        print(f"  principal moments about COM = {body.inertia} kg·m²")
        print(f"  local COM = {body.ipos} m")

    data = mj.MjData(model)
    mj.mj_forward(model, data)
    print(f"Whole leg mass = {model.body('upper_leg').subtreemass[0]:.6f} kg")
    print(f"  initial world COM = {data.body('upper_leg').subtree_com} m")
    mujoco.viewer.launch(model)
