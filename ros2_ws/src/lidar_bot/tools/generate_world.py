#!/usr/bin/env python3
"""Writes worlds/warehouse.sdf. Edit the layout here, run this script, then rebuild.

The LiDAR is 0.25 m above the floor, so everything the robot must avoid has to
reach above that height.
"""
import pathlib
import random

random.seed(7)  # same warehouse on every run

BLUE = (0.05, 0.18, 0.50)
ORANGE = (0.95, 0.40, 0.03)
WOOD = (0.55, 0.38, 0.20)
YELLOW = (0.95, 0.75, 0.02)
BLACK = (0.04, 0.04, 0.04)
GREY = (0.55, 0.57, 0.60)
CONCRETE = (0.42, 0.43, 0.44)
CARDBOARD = [(0.62, 0.45, 0.24), (0.55, 0.39, 0.20), (0.70, 0.53, 0.30), (0.48, 0.34, 0.18)]


def material(color):
    c = ' '.join(f'{v:.2f}' for v in color) + ' 1'
    return f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse><specular>0.1 0.1 0.1 1</specular></material>'


def box(size):
    return f'<geometry><box><size>{size[0]:.3f} {size[1]:.3f} {size[2]:.3f}</size></box></geometry>'


def cylinder(radius, length):
    return f'<geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>'


class Model:
    """A model with one link; shapes are added one at a time."""

    def __init__(self, name, x=0.0, y=0.0, yaw=0.0, static=True):
        self.name, self.pose, self.static = name, (x, y, yaw), static
        self.parts, self.extra, self.count = [], '', 0

    def add(self, geometry, x, y, z, color=None, collide=False, rpy=(0, 0, 0)):
        self.count += 1
        pose = f'<pose>{x:.3f} {y:.3f} {z:.3f} {rpy[0]} {rpy[1]} {rpy[2]}</pose>'
        if color:
            self.parts.append(f'<visual name="v{self.count}">{pose}{geometry}{material(color)}</visual>')
        if collide:
            self.parts.append(f'<collision name="c{self.count}">{pose}{geometry}</collision>')

    def sdf(self):
        x, y, yaw = self.pose
        body = '\n        '.join(self.parts)
        static = '<static>true</static>' if self.static else ''
        return f'''    <model name="{self.name}">
      {static}
      <pose>{x} {y} 0 0 0 {yaw}</pose>
      <link name="link">
        {self.extra}
        {body}
      </link>
{{plugins}}    </model>
'''.replace('{plugins}', getattr(self, 'plugins', ''))


def carton(model, x, y, z_bottom, width, depth, height):
    """A cardboard box with a strip of packing tape on top."""
    model.add(box((width, depth, height)), x, y, z_bottom + height / 2, random.choice(CARDBOARD))
    model.add(box((width + 0.004, 0.06, 0.006)), x, y, z_bottom + height, (0.80, 0.70, 0.45))


def pallet(model, x, y, width=1.0, depth=0.7):
    for dy in (-depth / 2 + 0.05, 0.0, depth / 2 - 0.05):
        model.add(box((width, 0.1, 0.09)), x, y + dy, 0.045, WOOD)
    for i in range(5):
        model.add(box((width / 6.5, depth, 0.03)), x - width / 2 + (i + 0.5) * width / 5, y, 0.105, WOOD)


def rack(name, x, y, length=4.4, depth=0.8):
    m = Model(name, x, y)
    m.add(box((length, depth, 2.2)), 0, 0, 1.1, collide=True)
    bays = 3
    bay = length / bays
    for i in range(bays + 1):
        ux = -length / 2 + i * bay
        ux = max(-length / 2 + 0.04, min(length / 2 - 0.04, ux))
        for uy in (-depth / 2 + 0.04, depth / 2 - 0.04):
            m.add(box((0.08, 0.08, 2.4)), ux, uy, 1.2, BLUE)
    for z in (0.95, 1.75):
        for uy in (-depth / 2 + 0.04, depth / 2 - 0.04):
            m.add(box((length, 0.05, 0.10)), 0, uy, z, ORANGE)
        m.add(box((length - 0.1, depth - 0.1, 0.03)), 0, 0, z + 0.04, GREY)
    for i in range(bays):
        cx = -length / 2 + (i + 0.5) * bay
        pallet(m, cx, 0, bay - 0.2, depth - 0.1)
        for level, z in enumerate((0.12, 1.005, 1.805)):
            for side in (-1, 1):
                if level and random.random() < 0.2:
                    continue  # leave a few empty places on the upper shelves
                carton(m, cx + side * 0.31, random.uniform(-0.04, 0.04), z,
                       random.uniform(0.48, 0.58), random.uniform(0.50, 0.62),
                       random.uniform(0.38, 0.62))
    return m


def stack(name, x, y, yaw):
    m = Model(name, x, y, yaw)
    m.add(box((1.1, 0.8, 0.9)), 0, 0, 0.45, collide=True)
    pallet(m, 0, 0, 1.1, 0.8)
    for dx in (-0.27, 0.27):
        for dy in (-0.2, 0.2):
            carton(m, dx, dy, 0.12, 0.50, 0.36, 0.40)
    carton(m, random.uniform(-0.2, 0.2), 0, 0.52, 0.55, 0.45, 0.35)
    return m


def barrel(name, x, y, color):
    m = Model(name, x, y)
    m.add(cylinder(0.3, 0.9), 0, 0, 0.45, color, collide=True)
    for z in (0.15, 0.45, 0.75):
        m.add(cylinder(0.315, 0.04), 0, 0, z, GREY)
    return m


def bollard(name, x, y):
    m = Model(name, x, y)
    m.add(cylinder(0.09, 0.9), 0, 0, 0.45, YELLOW, collide=True)
    for z in (0.3, 0.65):
        m.add(cylinder(0.095, 0.1), 0, 0, z, BLACK)
    return m


def forklift(name, x, y, yaw):
    m = Model(name, x, y, yaw)
    m.add(box((1.5, 0.9, 0.55)), 0, 0, 0.45, YELLOW, collide=True)
    m.add(box((0.35, 0.9, 0.35)), -0.55, 0, 0.9, BLACK)  # counterweight
    m.add(box((0.35, 0.4, 0.12)), -0.2, 0, 0.8, BLACK)   # seat
    for px in (-0.35, 0.55):
        for py in (-0.42, 0.42):
            m.add(box((0.06, 0.06, 1.2)), px, py, 1.3, BLACK)
    m.add(box((1.0, 0.95, 0.06)), 0.1, 0, 1.92, BLACK)
    for py in (-0.28, 0.28):
        m.add(box((0.08, 0.08, 2.0)), 0.82, py, 1.05, GREY)          # mast
        m.add(box((0.85, 0.12, 0.10)), 1.3, py, 0.24, GREY, collide=True)  # fork, at LiDAR height
    for px in (-0.5, 0.5):
        for py in (-0.47, 0.47):
            m.add(cylinder(0.24, 0.18), px, py, 0.24, BLACK, collide=True, rpy=(1.5708, 0, 0))
    return m


def charging_dock(x, y):
    m = Model('charging_dock', x, y)
    m.add(box((0.25, 0.9, 0.6)), 0, 0, 0.3, (0.15, 0.16, 0.18), collide=True)
    m.add(box((0.01, 0.7, 0.08)), 0.13, 0, 0.45, (0.05, 0.9, 0.25))
    for py in (-0.2, 0.2):
        m.add(box((0.05, 0.1, 0.06)), 0.14, py, 0.2, (0.85, 0.65, 0.2))
    return m


def mover(name, x, y, kind):
    """A worker or a cart. The C node `traffic` drives these."""
    m = Model(name, x, y, static=False)
    mass = 40.0
    # Huge ixx and iyy: a bump must never tip it over. Its velocity follows its own axes, so once
    # tipped, "forward" would lead into the air or the floor.
    m.extra = ('<gravity>true</gravity><inertial><pose>0 0 0.3 0 0 0</pose>'
               f'<mass>{mass}</mass><inertia><ixx>100000</ixx><iyy>100000</iyy><izz>1</izz></inertia>'
               '</inertial>')
    if kind == 'worker':
        vest = (1.0, 0.55, 0.0) if name.endswith('1') else (0.55, 0.95, 0.05)
        m.add(cylinder(0.22, 1.6), 0, 0, 0.82, collide=True)
        for py in (-0.1, 0.1):
            m.add(cylinder(0.08, 0.8), 0, py, 0.42, (0.08, 0.10, 0.22))
        m.add(box((0.26, 0.40, 0.60)), 0, 0, 1.12, vest)
        m.add(box((0.27, 0.41, 0.05)), 0, 0, 1.05, GREY)
        m.add('<geometry><sphere><radius>0.13</radius></sphere></geometry>', 0, 0, 1.57, (0.75, 0.55, 0.42))
        m.add(cylinder(0.15, 0.07), 0, 0, 1.69, YELLOW)  # hard hat
    else:
        m.add(box((0.8, 0.55, 0.5)), 0, 0, 0.3, collide=True)
        m.add(box((0.8, 0.55, 0.06)), 0, 0, 0.2, (0.1, 0.45, 0.85))
        for px in (-0.3, 0.3):
            for py in (-0.23, 0.23):
                m.add(cylinder(0.08, 0.05), px, py, 0.09, BLACK, rpy=(1.5708, 0, 0))
        for px in (-0.19, 0.19):
            carton(m, px, 0, 0.23, 0.34, 0.42, 0.34)
    m.plugins = f'''      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/{name}/cmd_vel</topic>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>/{name}/odom</odom_topic>
        <odom_publish_frequency>20</odom_publish_frequency>
        <dimensions>2</dimensions>
      </plugin>
'''
    return m


def building():
    floor = Model('floor')
    floor.add(box((20, 14, 0.1)), 0, 0, -0.05, CONCRETE, collide=True)
    # painted lines: visual only and flat, so the LiDAR does not see them
    for y in (-1.75, 1.75):
        for x in (-3.6, 3.6):
            floor.add(box((4.6, 0.08, 0.002)), x, y, 0.001, YELLOW)
    for x in (-1.25, 1.25):
        for y in (-4.4, 4.4):
            floor.add(box((0.08, 5.0, 0.002)), x, y, 0.001, YELLOW)
    for y in (-1.2, -0.6, 0.0, 0.6, 1.2):
        floor.add(box((0.8, 0.3, 0.002)), 7.2, y, 0.0015, (0.9, 0.9, 0.9))  # crossing
    floor.add(box((1.4, 1.6, 0.002)), -8.9, 0, 0.001, (0.05, 0.55, 0.2))   # charging zone

    walls = Model('walls')
    for name_, size, x, y in (('n', (20.2, 0.2, 3.0), 0, 7.0), ('s', (20.2, 0.2, 3.0), 0, -7.0),
                              ('e', (0.2, 14.0, 3.0), 10.0, 0), ('w', (0.2, 14.0, 3.0), -10.0, 0)):
        walls.add(box(size), x, y, 1.5, (0.72, 0.72, 0.68), collide=True)
        stripe = (size[0], 0.205, 0.2) if size[0] > 1 else (0.205, size[1], 0.2)
        walls.add(box(stripe), x, y, 1.0, BLUE)
    # roller door on the east wall
    walls.add(box((0.04, 3.0, 2.4)), 9.88, 0, 1.2, GREY)
    for i in range(11):
        walls.add(box((0.02, 3.0, 0.02)), 9.855, 0, 0.2 + 0.2 * i, (0.3, 0.3, 0.32))
    for y in (-1.6, 1.6):
        walls.add(box((0.1, 0.15, 2.5)), 9.86, y, 1.25, YELLOW)
    return [floor, walls]


def main():
    models = building()
    number = 0
    for x in (-3.6, 3.6):
        for y in (-4.6, -2.2, 2.2, 4.6):
            number += 1
            models.append(rack(f'rack_{number}', x, y))
    for i, (x, y) in enumerate(((x, y) for x in (-6.5, 6.5) for y in (-1.95, 1.95))):
        models.append(bollard(f'bollard_{i + 1}', x, y))
    models += [
        stack('stack_1', 8.4, 3.0, 0.15), stack('stack_2', 8.6, 4.4, -0.1),
        stack('stack_3', -8.2, -4.6, 0.4), stack('stack_4', -8.4, 4.8, 1.5),
        barrel('barrel_1', 8.9, 6.1, (0.05, 0.2, 0.7)), barrel('barrel_2', 8.2, 6.2, (0.05, 0.2, 0.7)),
        barrel('barrel_3', 7.5, 6.25, (0.7, 0.05, 0.05)),
        forklift('forklift', 8.0, -4.6, 2.5),
        barrel('drum_1', 0.0, 5.6, (0.1, 0.5, 0.2)), barrel('drum_2', 0.0, -5.6, (0.1, 0.5, 0.2)),
        charging_dock(-9.75, 0.0),
        mover('worker_1', -4.5, 1.0, 'worker'),
        mover('worker_2', -5.0, 3.4, 'worker'),
        mover('cart_1', 4.5, -1.0, 'cart'),
    ]

    lamps = ''.join(f'''    <light name="lamp_{i}" type="point">
      <pose>{x} {y} 4 0 0 0</pose>
      <diffuse>0.35 0.33 0.30 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>14</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>
''' for i, (x, y) in enumerate(((-6, -3.4), (-6, 3.4), (6, -3.4), (6, 3.4))))

    sdf = f'''<?xml version="1.0"?>
<!-- Generated by tools/generate_world.py -->
<sdf version="1.9">
  <world name="warehouse">
    <physics name="default_physics" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.12 0.14 0.18 1</background>
      <shadows>true</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <direction>-0.35 0.25 -0.9</direction>
      <diffuse>0.65 0.65 0.65 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <cast_shadows>true</cast_shadows>
    </light>
{lamps}{''.join(m.sdf() for m in models)}    <include>
      <uri>model://lidar_bot</uri>
      <pose>0 0 0.01 0 0 0</pose>
    </include>
  </world>
</sdf>
'''
    target = pathlib.Path(__file__).resolve().parent.parent / 'worlds' / 'warehouse.sdf'
    target.write_text(sdf)
    print(f'wrote {target} ({len(models)} models)')


if __name__ == '__main__':
    main()
