#!/usr/bin/env python3
"""Four-arm UR10e conveyor sorting cell with a running belt.

    +y (back)     [A]   [red][blue][green][yellow]   [B]
    belt  -->  ====================================  -->  reject bin
    -y (front)    [C]   [red][blue][green][yellow]   [D]

Every side has one bin per category between its two arms, so any arm can sort
any item; the two arms on one side share their bin row.

The belt is a separate body on a slide joint ("belt_slide"). The simulator drives
it at the belt speed and shifts it back by one period whenever it has moved one
period, so the surface is endless and items are carried by real friction. Stripes
spaced exactly one period make the motion visible without a visible jump. Items
wait on a stock shelf beside the infeed; the simulator places them on the belt.
Output:
src/dual_arm_mujoco/models/conveyor_scene.xml and conveyor_layout.json.
"""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as E

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / 'src/dual_arm_mujoco/models'

BELT_TOP = 0.80                    # belt surface height
BELT_X = (-1.60, 1.60)             # infeed -> outfeed
BELT_HALF_W = 0.20
BASE_Z = 0.86                      # arm mounting height (top of pedestal)
ARMS = {'a': (-0.70, 0.62), 'b': (0.70, 0.62), 'c': (-0.70, -0.62), 'd': (0.70, -0.62)}
CATEGORIES = {'red': '.85 .16 .12 1', 'blue': '.12 .38 .85 1', 'green': '.15 .65 .25 1', 'yellow': '.95 .80 .10 1'}
BIN_X = (-0.255, -0.085, 0.085, 0.255)
BIN_Y = 0.62                       # bins at the same depth as the bases, between the arms
BIN_HALF = (0.075, 0.11)           # inner half size x, y
BIN_TOP = 0.86
BELT_PERIOD = 0.10                 # belt wrap length = stripe spacing (m)
SPAWN_X = BELT_X[0] + 0.15         # where new items are placed on the belt
SHAPES = ('box', 'cylinder', 'sphere')
# Item pool: every colour x shape twice = 24 items, waiting on the stock shelf.
ITEMS = [(c, s) for _ in range(2) for s in SHAPES for c in ('red', 'blue', 'green', 'yellow')]
SHELF = dict(x=-2.30, top=0.45, cols=6, rows=4, pitch=0.11)
REJECT = dict(x=BELT_X[1] + 0.12, half=(0.15, 0.25), rim=0.70, floor=0.30)


def el(parent, tag, **attrs):
    return E.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def f(*values):
    return ' '.join(f'{v:.6g}' for v in values)


root = E.parse(MODELS / 'scene.xml').getroot()
root.set('model', 'Quad UR10e conveyor sorting cell')
asset = root.find('asset')
asset.find("model[@name='arm']").set('file', 'ur10e_with_gripper.xml')
el(asset, 'material', name='belt_mat', rgba='.12 .12 .13 1', specular='0.1')
el(asset, 'material', name='frame_mat', rgba='.55 .58 .62 1', specular='0.4')
root.find('visual/global').set('azimuth', '120')
root.find('visual/global').set('elevation', '-35')
root.find('statistic').set('extent', '3.4')
world = root.find('worldbody')
for child in list(world):
    if child.tag in ('site', 'body', 'camera'):
        world.remove(child)

# Conveyor frame (static): base under the belt, side guards, legs, visual rollers.
conveyor = el(world, 'body', name='conveyor')
length = BELT_X[1] - BELT_X[0]
cx = sum(BELT_X) / 2
# 5 mm below the belt so the moving belt never touches the frame.
el(conveyor, 'geom', type='box', pos=f(cx, 0, BELT_TOP - 0.065), size=f(length / 2, BELT_HALF_W + 0.03, 0.04), material='frame_mat')
for x in BELT_X:
    el(conveyor, 'geom', type='cylinder', pos=f(x, 0, BELT_TOP - 0.05), size=f(0.05, BELT_HALF_W + 0.01),
       euler='1.5708 0 0', material='frame_mat', contype=0, conaffinity=0)
for y in (-1, 1):
    el(conveyor, 'geom', type='box', pos=f(cx, y * (BELT_HALF_W + 0.015), BELT_TOP + 0.015),
       size=f(length / 2, 0.008, 0.015), material='frame_mat')
    for x in (BELT_X[0] + 0.1, cx, BELT_X[1] - 0.1):
        el(conveyor, 'geom', type='box', pos=f(x, y * BELT_HALF_W, (BELT_TOP - 0.105) / 2),
           size=f(0.03, 0.03, (BELT_TOP - 0.105) / 2), material='steel')

# Moving belt: one period longer than the visible span; driven by the simulator.
belt = el(world, 'body', name='belt')
el(belt, 'joint', name='belt_slide', type='slide', axis='1 0 0', armature=50, damping=0)
belt_lo = BELT_X[0] - BELT_PERIOD
el(belt, 'geom', name='belt', type='box', pos=f((belt_lo + BELT_X[1]) / 2, 0, BELT_TOP - 0.01),
   size=f((BELT_X[1] - belt_lo) / 2, BELT_HALF_W, 0.01), material='belt_mat', friction='1.0 .01 .001', mass=5)
for k in range(int(round((BELT_X[1] - belt_lo) / BELT_PERIOD))):
    el(belt, 'geom', type='box', pos=f(belt_lo + (k + 0.5) * BELT_PERIOD, 0, BELT_TOP + 0.0004),
       size=f(0.006, BELT_HALF_W - 0.012, 0.0004), rgba='.32 .32 .34 1', contype=0, conaffinity=0, mass=0.001)
el(world, 'site', name='belt_infeed', pos=f(BELT_X[0], 0, BELT_TOP), size='0.01', rgba='.1 .8 .3 .6')
el(world, 'site', name='belt_outfeed', pos=f(BELT_X[1], 0, BELT_TOP), size='0.01', rgba='.9 .2 .1 .6')
el(world, 'site', name='belt_spawn', pos=f(SPAWN_X, 0, BELT_TOP), size='0.01', rgba='.1 .5 .9 .6')

# Pedestals and arms; each base faces the belt (same yaw convention as the other cells).
for p, (x, y) in ARMS.items():
    stand = el(world, 'body', name=f'pedestal_{p}')
    el(stand, 'geom', type='box', pos=f(x, y, BASE_Z / 2), size=f(0.12, 0.12, BASE_Z / 2), material='steel')
    yaw = math.atan2(y, 0.0)
    mount = el(world, 'body', name=f'{p}_mount', pos=f(x, y, BASE_Z), quat=f(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)))
    el(mount, 'attach', model='arm', body='base', prefix=f'{p}_')

# Bin rows: one bin per category on each side, between the two arms of that side.
bins = {}
for side, sign in (('back', 1), ('front', -1)):
    stand = el(world, 'body', name=f'bin_stand_{side}')
    floor_z = BIN_TOP - 0.15
    el(stand, 'geom', type='box', pos=f(0, sign * BIN_Y, floor_z / 2), size=f(0.36, 0.13, floor_z / 2), material='steel')
    for (name, rgba), x in zip(CATEGORIES.items(), BIN_X):
        b = el(world, 'body', name=f'bin_{side}_{name}', pos=f(x, sign * BIN_Y, 0))
        hx, hy = BIN_HALF
        wall, h = 0.008, (BIN_TOP - floor_z) / 2
        el(b, 'geom', type='box', pos=f(0, 0, floor_z + 0.005), size=f(hx, hy, 0.005), rgba='.25 .27 .30 1')
        for dx, dy, sx, sy in ((hx, 0, wall, hy), (-hx, 0, wall, hy), (0, hy, hx, wall), (0, -hy, hx, wall)):
            el(b, 'geom', type='box', pos=f(dx, dy, floor_z + h), size=f(sx, sy, h), rgba=rgba)
        el(b, 'site', name=f'bin_{side}_{name}_drop', pos=f(0, 0, BIN_TOP + 0.10), size='0.01', rgba=rgba[:-1] + ' .4')
        bins[f'{side}_{name}'] = {'category': name, 'side': side, 'drop_site': f'bin_{side}_{name}_drop',
                                  'center': [x, sign * BIN_Y, floor_z]}

# Open reject bin under the outfeed: items nobody picked fall into it.
reject = el(world, 'body', name='bin_reject', pos=f(REJECT['x'], 0, 0))
hx, hy = REJECT['half']; wall = 0.01; h = (REJECT['rim'] - REJECT['floor']) / 2
el(reject, 'geom', type='box', pos=f(0, 0, REJECT['floor'] / 2), size=f(hx + wall, hy + wall, REJECT['floor'] / 2), material='steel')
for dx, dy, sx, sy in ((hx, 0, wall, hy), (-hx, 0, wall, hy), (0, hy, hx, wall), (0, -hy, hx, wall)):
    el(reject, 'geom', type='box', pos=f(dx, dy, REJECT['floor'] + h), size=f(sx, sy, h), rgba='.55 .12 .10 1')

# Stock shelf beside the infeed; items wait here until placed on the belt.
shelf = el(world, 'body', name='item_shelf')
sw = SHELF['cols'] * SHELF['pitch'] / 2 + 0.03; sd = SHELF['rows'] * SHELF['pitch'] / 2 + 0.03
el(shelf, 'geom', type='box', pos=f(SHELF['x'], 0, SHELF['top'] / 2), size=f(sd, sw, SHELF['top'] / 2), material='frame_mat')

# Items: 5-6 cm parts that fit the 85 mm Robotiq stroke, waiting on the stock shelf.
HALF = {'box': 0.028, 'cylinder': 0.03, 'sphere': 0.03}
for i, (category, shape) in enumerate(ITEMS, 1):
    name = f'item_{i:02d}_{category}_{shape}'
    r, c = divmod(i - 1, SHELF['cols'])
    x = SHELF['x'] + (r - (SHELF['rows'] - 1) / 2) * SHELF['pitch']
    y = (c - (SHELF['cols'] - 1) / 2) * SHELF['pitch']
    body = el(world, 'body', name=name, pos=f(x, y, SHELF['top'] + HALF[shape] + 0.0005))
    el(body, 'freejoint', name=name + '_free')
    size = {'box': '0.028 0.028 0.028', 'cylinder': '0.028 0.03', 'sphere': '0.03'}[shape]
    el(body, 'geom', type=shape, size=size, mass=0.15, rgba=CATEGORIES[category], friction='1.0 .01 .001', condim=4)

custom = root.find('custom')
if custom is None:
    custom = el(root, 'custom')
for key, value in (('belt_period_m', BELT_PERIOD), ('belt_top_m', BELT_TOP), ('belt_x_min_m', BELT_X[0]), ('belt_x_max_m', BELT_X[1]),
                   ('belt_half_width_m', BELT_HALF_W)):
    el(custom, 'numeric', name=key, data=f(value))
el(world, 'camera', name='overview', pos='2.6 -3.0 2.6', xyaxes='0.76 0.65 0 -0.32 0.38 0.87')
el(world, 'camera', name='top', pos='0 0 4.2', xyaxes='1 0 0 0 1 0')
E.indent(root)
E.ElementTree(root).write(MODELS / 'conveyor_scene.xml', encoding='unicode', xml_declaration=True)
layout = {'belt': {'x_range': list(BELT_X), 'half_width': BELT_HALF_W, 'top_z': BELT_TOP, 'period': BELT_PERIOD,
                   'spawn_x': SPAWN_X, 'joint': 'belt_slide'},
          'stock_shelf': SHELF, 'reject_bin': REJECT,
          'arms': {p: {'base_xyz': [x, y, BASE_Z], 'side': 'back' if y > 0 else 'front'} for p, (x, y) in ARMS.items()},
          'categories': list(CATEGORIES), 'bins': bins,
          'items': [{'name': f'item_{i:02d}_{c}_{s}', 'category': c, 'shape': s} for i, (c, s) in enumerate(ITEMS, 1)]}
(MODELS / 'conveyor_layout.json').write_text(json.dumps(layout, indent=2) + '\n')
print('Generated conveyor sorting cell: 4 arms, moving belt, 2x4 bins, reject bin,', len(ITEMS), 'items on the stock shelf')
