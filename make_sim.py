#!/usr/bin/env python3
"""Створює ~/uav_sim/models (дрон з лідаром) і ~/uav_sim/worlds/uav_maze.sdf."""
import glob
import os
import re
import shutil
import sys

HOME = os.path.expanduser('~')
OUT = os.path.join(HOME, 'uav_sim')
MODELS = os.path.join(OUT, 'models')
WORLDS = os.path.join(OUT, 'worlds')

WALLS = [(-5.0, 4.0, 15.0, 0.2), (-5.0, -4.0, 15.0, 0.2),
         (-12.5, 0.0, 0.2, 8.2), (2.5, 0.0, 0.2, 8.2)]
PILLARS = [(-2.5, 0.1, 0.6, 0.6), (-6.5, -0.4, 0.5, 0.5),
           (-7.0, 0.75, 0.4, 0.4)]

SENSOR = """
      <sensor name="lidar" type="gpu_lidar">
        <pose>0 0 0.12 0 0 0</pose>
        <topic>lidar</topic>
        <gz_frame_id>lidar_link</gz_frame_id>
        <update_rate>10</update_rate>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal>
              <samples>360</samples><resolution>1</resolution>
              <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle>
            </horizontal>
            <vertical><samples>1</samples><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
          </scan>
          <range><min>0.35</min><max>12.0</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.01</stddev></noise>
        </lidar>
      </sensor>
"""


def find_models_dir():
    cands = [p for p in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(':') if p]
    cands += glob.glob(os.path.join(HOME, 'ros2_gz_ws', '**', 'models'), recursive=True)
    for c in cands:
        if os.path.isdir(os.path.join(c, 'iris_with_ardupilot')) and \
                os.path.isdir(os.path.join(c, 'iris_with_standoffs')):
            return c
    sys.exit('Не знайшов models з iris_with_ardupilot. Додайте шлях у GZ_SIM_RESOURCE_PATH.')


def build_models(src):
    os.makedirs(MODELS, exist_ok=True)
    for name in ('iris_with_standoffs', 'iris_with_ardupilot'):
        dst = os.path.join(MODELS, name + '_lidar')
        if os.path.exists(dst):
            shutil.rmtree(dst)
        shutil.copytree(os.path.join(src, name), dst)

    p = os.path.join(MODELS, 'iris_with_standoffs_lidar', 'model.sdf')
    s = open(p).read()
    m = re.search(r'''<link\s+name=["']base_link["']\s*>''', s) or \
    re.search(r'<link\b[^>]*>', s)
    if not m:
        sys.exit('У iris_with_standoffs/model.sdf немає link base_link')
    j = s.index('</link>', m.end())
    open(p, 'w').write(s[:j] + SENSOR + s[j:])

    p = os.path.join(MODELS, 'iris_with_ardupilot_lidar', 'model.sdf')
    s = open(p).read()
    if 'model://iris_with_standoffs' not in s:
        sys.exit('У iris_with_ardupilot/model.sdf немає посилання на iris_with_standoffs')
    open(p, 'w').write(s.replace('model://iris_with_standoffs', 'model://iris_with_standoffs_lidar'))


def box(name, x, y, sx, sy, h=3.0, rgb='0.6 0.6 0.65'):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {h / 2} 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {h}</size></box></geometry>
          <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual>
      </link>
    </model>"""


def build_world():
    os.makedirs(WORLDS, exist_ok=True)
    items = ''.join(box(f'wall_{i}', *w) for i, w in enumerate(WALLS))
    items += ''.join(box(f'pillar_{i}', *p, rgb='0.8 0.3 0.2') for i, p in enumerate(PILLARS))
    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="uav_maze">
    <physics name="1ms" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.6 0.75 0.9 1</background></scene>
    <gravity>0 0 -9.8</gravity>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <latitude_deg>-35.363262</latitude_deg><longitude_deg>149.165237</longitude_deg>
      <elevation>0</elevation><heading_deg>0</heading_deg>
    </spherical_coordinates>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="l">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.45 0.5 0.45 1</ambient><diffuse>0.45 0.5 0.45 1</diffuse></material></visual>
      </link>
    </model>
    <include>
      <uri>model://iris_with_ardupilot_lidar</uri>
      <name>iris</name>
      <pose degrees="true">0 0 0.195 0 0 90</pose>
    </include>{items}
  </world>
</sdf>
"""
    open(os.path.join(WORLDS, 'uav_maze.sdf'), 'w').write(sdf)


if __name__ == '__main__':
    build_models(find_models_dir())
    build_world()
    print('OK:', OUT)
