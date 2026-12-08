"""Construct the isolated marker fixture and optional fixed-pose reference camera."""

from pathlib import Path
import math
import xml.etree.ElementTree as ET


def write_scene(source_world, dest_world, *, outside=False, trace_path=None, known_pose=False):
    tree = ET.parse(source_world)
    world = tree.find("world")
    assert world is not None and world.get("name") == "minimal"
    scene = world.find("scene")
    if scene is None:
        scene = ET.SubElement(world, "scene")
    for tag in ("ambient", "background"):
        element = scene.find(tag)
        if element is None:
            element = ET.SubElement(scene, tag)
        element.text = "0.5 0.5 0.5 1"
    marker = ET.fromstring("""
    <model name="surveyed_marker">
      <static>true</static><pose/>
      <link name="panel"><visual name="red_face">
        <cast_shadows>false</cast_shadows>
        <geometry><plane><normal>-1 0 0</normal><size>0.08 0.08</size></plane></geometry>
        <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse>
        <specular>0 0 0 1</specular><emissive>1 0 0 1</emissive></material>
      </visual></link>
    </model>""")
    marker.find("pose").text = f"1.093 {-2 if outside else -.035} 0.075 0 0 0"
    world.append(marker)
    if trace_path is not None:
        recorder = ET.SubElement(world, "plugin", name="robot_camera::PoseRecorder",
                                 filename="libcamera_pose_recorder.so")
        ET.SubElement(recorder, "output").text = str(Path(trace_path).resolve())
    if known_pose:
        focal = 320 * math.sqrt(3)
        reference = ET.fromstring(f"""
        <model name="reference_camera">
          <static>true</static><pose>0.193 0 0.075 0 0 0</pose><link name="lens">
            <sensor name="fixture_camera" type="camera">
              <topic>/fixture/camera/image_raw</topic><update_rate>10</update_rate>
              <camera><optical_frame_id>fixture_optical</optical_frame_id>
                <camera_info_topic>/fixture/camera/camera_info</camera_info_topic>
                <horizontal_fov>{math.pi / 3}</horizontal_fov>
                <image><width>640</width><height>480</height><format>R8G8B8</format>
                  <anti_aliasing>0</anti_aliasing></image>
                <clip><near>0.01</near><far>5</far></clip>
                <lens><intrinsics><fx>{focal}</fx><fy>{focal}</fy>
                  <cx>320</cx><cy>240</cy><s>0</s></intrinsics>
                  <projection><p_fx>{focal}</p_fx><p_fy>{focal}</p_fy>
                    <p_cx>320</p_cx><p_cy>240</p_cy><tx>0</tx><ty>0</ty></projection></lens>
              </camera>
            </sensor>
          </link>
        </model>""")
        world.append(reference)
    tree.write(dest_world, encoding="utf-8", xml_declaration=True)
    return Path(dest_world)
