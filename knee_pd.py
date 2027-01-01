import math
import time

import mujoco as mj

target = math.radians(45)
kp = 2.0   # N·m/rad
kd = 0.04  # N·m·s/rad


def control(model: mj.MjModel, data: mj.MjData, desired: float = target) -> None:
    knee = data.joint("knee")
    angle = knee.qpos[0]
    velocity = knee.qvel[0]
    torque = kp * (desired - angle) - kd * velocity
    data.actuator("knee_motor").ctrl[0] = torque


def demo_model() -> mj.MjModel:
    from mj_model.cat_leg import spec

    leg = spec.copy()
    for motor in list(leg.actuators):
        if motor.target == "hip":
            leg.delete(motor)
    leg.delete(leg.joint("hip"))

    leg.geoms[0].rgba = [0.68, 0.79, 0.91, 1]
    leg.geoms[1].rgba = [1, 0.46, 0.10, 1]
    leg.body("lower_leg").add_site(
        type=mj.mjtGeom.mjGEOM_SPHERE, size=[0.023, 0, 0], rgba=[0.25, 0.36, 0.49, 1],
    )
    leg.worldbody.add_light(
        type=mj.mjtLightType.mjLIGHT_DIRECTIONAL,
        dir=[1, 1, -1], diffuse=[0.6, 0.6, 0.6], castshadow=False,
    )
    return leg.compile()


def demo():
    import glfw
    from mj_model.env import configure_graphics

    configure_graphics()
    model = demo_model()
    data = mj.MjData(model)
    camera = mj.MjvCamera()
    camera.lookat[:] = [0, 0, -0.09]
    camera.azimuth, camera.elevation, camera.distance = 90, 0, 0.32
    scene = mj.MjvScene(model, maxgeom=100)
    options = mj.MjvOption()

    if not glfw.init():
        raise RuntimeError("GLFW initialization failed")
    try:
        glfw.window_hint(glfw.RESIZABLE, glfw.FALSE)
        window = glfw.create_window(640, 640, "RoboCat - Knee PD", None, None)
        if not window:
            raise RuntimeError("Could not open knee demo")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150)
        degrees = math.degrees(target)
        dragging = pressed = False
        start = time.monotonic()

        while not glfw.window_should_close(window):
            glfw.poll_events()
            x, y = glfw.get_cursor_pos(window)
            down = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS
            if down and not pressed:
                dragging = 550 <= y <= 606
            pressed = down
            if down and dragging:
                degrees = round(max(-135, min(135, (x - 320) / 2)))

            until = min(time.monotonic() - start, data.time + 0.1)
            while data.time < until:
                control(model, data, math.radians(degrees))
                mj.mj_step(model, data)

            mj.mjv_updateScene(model, data, options, None, camera, mj.mjtCatBit.mjCAT_ALL, scene)
            mj.mjr_render(mj.MjrRect(0, 160, 640, 480), scene, context)
            draw_panel(context, degrees, data)
            glfw.swap_buffers(window)
            time.sleep(0.005)
        context.free()
    finally:
        glfw.terminate()


def draw_panel(context, degrees, data):
    rect = mj.MjrRect
    orange = (1, 0.60, 0.23)
    font = mj.mjtFont.mjFONT_NORMAL

    background = (0.08, 0.12, 0.18, 1)

    def label(x, y, width, text, color: tuple[float, float, float] = (0.85, 0.91, 1.0)):
        mj.mjr_label(rect(x, y, width, 32), font, text, *background, *color, context)

    angle = math.degrees(data.joint("knee").qpos[0])
    torque = data.actuator("knee_motor").ctrl[0]
    mj.mjr_rectangle(rect(0, 0, 640, 160), *background)
    label(0, 120, 320, f"Actual  {angle:.1f} deg")
    label(320, 120, 320, f"Torque  {torque:+.3f} N m")
    label(0, 80, 640, f"Desired knee angle   {degrees:.0f} deg", orange)
    slider_x = round(320 + 2 * degrees)
    mj.mjr_rectangle(rect(50, 53, 540, 6), 0.31, 0.38, 0.46, 1)
    mj.mjr_rectangle(rect(min(320, slider_x), 53, abs(slider_x - 320), 6), *orange, 1)
    mj.mjr_rectangle(rect(slider_x - 8, 42, 16, 28), *orange, 1)
    label(0, 4, 100, "-135")
    label(270, 4, 100, "0")
    label(540, 4, 100, "+135")


if __name__ == "__main__":
    demo()
