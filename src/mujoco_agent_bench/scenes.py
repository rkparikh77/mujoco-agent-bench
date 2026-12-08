"""Built-in scenes as MJCF strings. No downloads, no mesh files."""

REACHER = """
<mujoco model="reacher">
  <compiler angle="radian"/>
  <option timestep="0.01" gravity="0 0 0"/>
  <default>
    <joint damping="0.5" armature="0.05"/>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <light pos="0 0 2"/>
    <geom type="plane" size="0.6 0.6 0.01" pos="0 0 -0.03" rgba="0.9 0.9 0.9 1"/>
    <body name="upper_arm">
      <joint name="shoulder" type="hinge" axis="0 0 1" limited="true" range="-2.8 2.8"/>
      <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" mass="0.5" rgba="0.2 0.4 0.8 1"/>
      <body name="forearm" pos="0.2 0 0">
        <joint name="elbow" type="hinge" axis="0 0 1" limited="true" range="-2.6 2.6"/>
        <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.02" mass="0.5" rgba="0.2 0.6 0.8 1"/>
        <body name="fingertip" pos="0.2 0 0">
          <geom type="sphere" size="0.025" mass="0.05" rgba="0.1 0.1 0.1 1"/>
        </body>
      </body>
    </body>
    <body name="target" mocap="true" pos="0.25 0.2 0">
      <geom type="sphere" size="0.02" rgba="1 0 0 1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="shoulder_motor" joint="shoulder" ctrllimited="true" ctrlrange="-2 2"/>
    <motor name="elbow_motor" joint="elbow" ctrllimited="true" ctrlrange="-2 2"/>
  </actuator>
  <sensor>
    <jointpos name="shoulder_angle" joint="shoulder"/>
    <jointpos name="elbow_angle" joint="elbow"/>
    <jointvel name="shoulder_vel" joint="shoulder"/>
    <jointvel name="elbow_vel" joint="elbow"/>
    <framepos name="fingertip_pos" objtype="body" objname="fingertip"/>
  </sensor>
</mujoco>
"""

CARTPOLE = """
<mujoco model="cartpole">
  <compiler angle="radian"/>
  <option timestep="0.01"/>
  <default>
    <geom contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    <light pos="0 -1 2"/>
    <geom type="capsule" fromto="-1.9 0 0 1.9 0 0" size="0.01" rgba="0.6 0.6 0.6 1"/>
    <body name="cart">
      <joint name="slider" type="slide" axis="1 0 0" limited="true" range="-1.8 1.8" damping="0.1"/>
      <geom type="box" size="0.1 0.05 0.05" mass="1" rgba="0.2 0.4 0.8 1"/>
      <body name="pole">
        <joint name="hinge" type="hinge" axis="0 1 0" damping="0.01"/>
        <geom type="capsule" fromto="0 0 0 0 0 0.6" size="0.02" mass="0.1" rgba="0.8 0.3 0.2 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="cart_motor" joint="slider" ctrllimited="true" ctrlrange="-10 10"/>
  </actuator>
  <sensor>
    <jointpos name="cart_pos" joint="slider"/>
    <jointvel name="cart_vel" joint="slider"/>
    <jointpos name="pole_angle" joint="hinge"/>
    <jointvel name="pole_vel" joint="hinge"/>
  </sensor>
</mujoco>
"""

# Planar: both bodies move on x/y slide joints only. The block is a round puck with dry
# friction (frictionloss) so it stops when it is not pushed.
PUSHER = """
<mujoco model="pusher">
  <option timestep="0.01" gravity="0 0 0"/>
  <worldbody>
    <light pos="0 0 2"/>
    <geom type="plane" size="0.7 0.7 0.01" pos="0 0 -0.03" contype="0" conaffinity="0" rgba="0.9 0.9 0.9 1"/>
    <!-- ref = body offset, so the pusher's qpos is its world x/y position -->
    <body name="pusher" pos="-0.2 -0.2 0">
      <joint name="pusher_x" type="slide" axis="1 0 0" ref="-0.2" limited="true" range="-0.5 0.5"/>
      <joint name="pusher_y" type="slide" axis="0 1 0" ref="-0.2" limited="true" range="-0.5 0.5"/>
      <geom type="cylinder" size="0.03 0.03" mass="{pusher_mass}" rgba="0.2 0.4 0.8 1"/>
    </body>
    <body name="block">
      <joint name="block_x" type="slide" axis="1 0 0" frictionloss="0.5" damping="1"/>
      <joint name="block_y" type="slide" axis="0 1 0" frictionloss="0.5" damping="1"/>
      <geom type="cylinder" size="0.04 0.03" mass="0.3" rgba="0.8 0.5 0.2 1"/>
    </body>
    <body name="goal" mocap="true" pos="0.2 0.2 -0.02">
      <geom type="cylinder" size="0.04 0.002" contype="0" conaffinity="0" rgba="0 0.8 0 0.5"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="pusher_x_motor" joint="pusher_x" ctrllimited="true" ctrlrange="-5 5"/>
    <motor name="pusher_y_motor" joint="pusher_y" ctrllimited="true" ctrlrange="-5 5"/>
  </actuator>
  <sensor>
    <framepos name="pusher_pos" objtype="body" objname="pusher"/>
    <framelinvel name="pusher_vel" objtype="body" objname="pusher"/>
    <framepos name="block_pos" objtype="body" objname="block"/>
    <framelinvel name="block_vel" objtype="body" objname="block"/>
  </sensor>
</mujoco>
"""

# name -> (description, MJCF template, template defaults, workspace boxes {body: (lo, hi)})
SCENES = {
    "reacher": (
        "Planar 2-link arm (link lengths 0.2 m and 0.2 m) with torque motors on the shoulder "
        "and elbow. Bodies 'fingertip' and 'target' give the tip and the target position.",
        REACHER, {}, {},
    ),
    "cartpole": (
        "Cart on a rail (x in [-1.8, 1.8] m) with a free pole. pole_angle is 0 when the pole "
        "points straight up; the motor applies a horizontal force (N) to the cart.",
        CARTPOLE, {}, {},
    ),
    "pusher": (
        "Planar pusher (radius 0.03 m, force motors in N on x and y, no joint damping) and a "
        "round block (radius 0.04 m) with dry friction. Body 'goal' marks a goal position.",
        PUSHER, {"pusher_mass": 1.0},
        {"block": ((-0.6, -0.6, -1.0), (0.6, 0.6, 1.0))},
    ),
}


def scene_xml(name: str, **params: float) -> str:
    """MJCF for a built-in scene. `params` override template defaults (e.g. pusher_mass)."""
    if name not in SCENES:
        raise KeyError(f"unknown scene {name!r}; built-in scenes: {sorted(SCENES)}")
    _, xml, defaults, _ = SCENES[name]
    return xml.format(**{**defaults, **params}) if defaults else xml
