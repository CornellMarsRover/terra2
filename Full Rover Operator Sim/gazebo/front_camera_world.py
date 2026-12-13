"""Add the benchmark landmark and an optional mounted front camera to generated SDF."""
import math
import os
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

from make_world import world


def configure(model_path, world_path, size):
    scene = ET.fromstring(world(None))
    arena = scene.find("world")
    mdrs = os.getenv("TERRA_GZ_TERRAIN") == "mdrs"
    if mdrs:
        from mdrs_terrain import geometry
        print("MDRS terrain:", geometry(arena, world_path.parent), flush=True)
    if os.getenv("TERRA_GZ_CAMERA_SHADOWS") == "off":
        arena.find("./scene/shadows").text = "false"
        for light in arena.findall("./light/cast_shadows"):
            light.text = "false"
    # A visual-only landmark yields an unambiguous image-space motion measurement.
    target = ET.fromstring("""
      <model name="bench_landmark"><static>true</static><pose>-2.7 0 .72 0 0 0</pose>
      <link name="post"><visual name="green"><geometry><box><size>.05 .16 1.1</size>
      </box></geometry><material><ambient>0 1 0 1</ambient><diffuse>0 1 0 1</diffuse>
      <emissive>0 1 0 1</emissive></material></visual></link></model>""")
    if not mdrs:
        arena.append(target)
    if size != "off":
        width, height = map(int, size.split("x"))
        aa = 0 if os.getenv("TERRA_GZ_CAMERA_AA") == "off" else 4
        engine = os.getenv("TERRA_GZ_CAMERA_ENGINE", "ogre2")
        if engine not in {"ogre2", "ogre"}:
            raise ValueError("Expected ogre2 or ogre")
        arena.append(ET.fromstring('<plugin filename="gz-sim-sensors-system" '
                     f'name="gz::sim::systems::Sensors"><render_engine>{engine}</render_engine></plugin>'))
        model = ET.parse(model_path)
        if mdrs:
            for plugin in model.findall(".//plugin"):
                if plugin.get("name", "").endswith("OdometryPublisher"):
                    dims = plugin.find("dimensions")
                    if dims is None:
                        dims = ET.SubElement(plugin, "dimensions")
                    dims.text = "3"
        # Diagnostic only: isolate raster/mesh cost without touching collisions.
        hide_rover = os.getenv("TERRA_GZ_CAMERA_HIDE_ROVER") == "1"
        if hide_rover:
            for visual in model.findall(".//visual"):
                flags = visual.find("visibility_flags")
                if flags is None:
                    flags = ET.SubElement(visual, "visibility_flags")
                flags.text = "2"
        mask = "<visibility_mask>1</visibility_mask>" if hide_rover else ""
        chassis = model.find(".//link[@name='sim_chassis']")
        # Match the estimated front view of the browser station, including vertical FOV.
        hfov = 2 * math.atan(math.tan(math.radians(78) / 2) * width / height)
        pitch = math.atan2(.69 - .23, 2.3 - .49)
        chassis.append(ET.fromstring(f"""
          <sensor name="front_camera" type="camera"><pose>-.49 0 .69 0 {pitch} {math.pi}</pose>
          <always_on>true</always_on><update_rate>30</update_rate>
          <topic>/camera_0/image_raw</topic><gz_frame_id>camera_0_optical</gz_frame_id>
          <camera>{mask}<camera_info_topic>/camera_0/camera_info</camera_info_topic>
          <horizontal_fov>{hfov}</horizontal_fov><image><width>{width}</width>
          <height>{height}</height><format>R8G8B8</format><anti_aliasing>{aa}</anti_aliasing></image>
          <clip><near>.035</near><far>{600 if mdrs else 65}</far></clip></camera></sensor>"""))
        model.write(model_path, encoding="utf-8", xml_declaration=True)
    if not mdrs and os.getenv("TERRA_GZ_DRIVE_ROUTE") == "1":
        arena.append(ET.fromstring("""
          <model name="park_target"><static>true</static><pose>-1.55 -.85 .003 0 0 0</pose>
            <link name="mark"><visual name="goal"><geometry><box><size>.52 .52 .002</size></box></geometry>
            <material><ambient>.8 .48 0 1</ambient><diffuse>.8 .48 0 1</diffuse></material>
            </visual></link>
          </model>"""))
        if os.getenv("TERRA_GZ_ROUTE_OBSERVER") == "1":
            arena.append(ET.fromstring("""
              <model name="route_observer"><static>true</static><pose>-3 3 2.6 0 .48 -.9115926536</pose>
                <link name="mount"><sensor name="observer" type="camera">
                <always_on>true</always_on><update_rate>8</update_rate><topic>/terra_gz/observer/image</topic>
                <camera><horizontal_fov>1.15</horizontal_fov><image><width>320</width><height>240</height>
                <format>R8G8B8</format><anti_aliasing>0</anti_aliasing></image>
                <clip><near>.08</near><far>30</far></clip></camera>
                </sensor></link>
              </model>"""))
    ET.ElementTree(scene).write(world_path, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    configure(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])
