"""Build a Gazebo world with an optional screenshot camera."""
import argparse
from math import pi
from math import atan2, hypot
from pathlib import Path


def world(capture, alignment=False):
    camera = ""
    sensor_system = ""
    if capture:
        capture.mkdir(parents=True, exist_ok=True)
        x, y, z = 3.05, -3.55, 2.20
        dx, dy, dz = .57-x, .53-y, .92-z
        pitch, yaw = atan2(-dz, hypot(dx, dy)), atan2(dy, dx)
        camera = f'''<model name="preview_camera"><static>true</static>
          <link name="observer"><pose>{x} {y} {z} 0 {pitch} {yaw}</pose>
            <sensor name="overview" type="camera">
              <always_on>true</always_on><update_rate>3</update_rate><topic>/terra_gz/preview</topic>
              <camera><horizontal_fov>0.77</horizontal_fov>
                <image><width>1200</width><height>800</height><format>R8G8B8</format></image>
                <clip><near>0.08</near><far>80</far></clip>
              </camera>
            </sensor>
          </link></model>'''
        if alignment:
            for name, px, py, pz, tilt, pan, fov in (
                ("top", 0., 0., 4.8, pi/2, 0., .56),
                ("side", .1, -3.8, 1.12, .15, pi/2, .75),
            ):
                pose = f"{px} {py} {pz} 0 {tilt} {pan}"
                camera += f"""<model name="preview_{name}"><static>true</static>
                    <link name="observer"><pose>{pose}</pose>
                    <sensor name="{name}" type="camera"><always_on>true</always_on>
                      <update_rate>1</update_rate><topic>/terra_gz/{name}</topic>
                      <camera><horizontal_fov>{fov}</horizontal_fov>
                        <image><width>1000</width><height>730</height><format>R8G8B8</format></image>
                        <clip><near>.08</near><far>80</far></clip>
                      </camera></sensor>
                    </link></model>"""
        sensor_system = """<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
          <render_engine>ogre2</render_engine></plugin>"""
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="empty">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    {sensor_system}
    <physics name="terrain" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
    <scene><ambient>.36 .39 .43 1</ambient><background>.22 .25 .30 1</background><shadows>true</shadows></scene>
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows><direction>-.40 .25 -.88</direction>
      <diffuse>.83 .79 .73 1</diffuse><specular>.16 .16 .16 1</specular>
    </light>
    <model name="floor"><static>true</static><link name="floor">
      <collision name="contact"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
      <visual name="ground"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
        <material><ambient>.41 .43 .46 1</ambient><diffuse>.50 .52 .55 1</diffuse></material>
      </visual>
    </link></model>
    {camera}
  </world>
</sdf>'''


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--capture", type=Path)
    parser.add_argument("--alignment", action="store_true")
    args = parser.parse_args()
    args.output.write_text(world(args.capture.resolve() if args.capture else None, args.alignment),
                           encoding="utf-8")
