#!/usr/bin/env python3
"""Factory look of the conveyor cell: models/conveyor_visuals.xml and models/textures/*.png.

Appearance only. Every geom is static, has contype=0 conaffinity=0 and belongs to the world body,
so it takes no part in contacts, dynamics or planning. conveyor_scene.xml includes the file.
"""
import pathlib

import numpy as np
from PIL import Image

MODELS = pathlib.Path(__file__).resolve().parents[1] / 'models'
TEX = MODELS / 'textures'


def noise(rng, size, cell):
    """Smooth noise in [-1, 1] that tiles."""
    n = size // cell
    a = rng.uniform(-1, 1, (n, n))
    a = np.pad(a, ((0, 1), (0, 1)), mode='wrap')
    x = np.arange(size) / cell
    i, f = x.astype(int), (x % 1)[:, None]
    rows = a[i] * (1 - f) + a[i + 1] * f
    return rows[:, i] * (1 - f.T) + rows[:, i + 1] * f.T


def textures():
    TEX.mkdir(exist_ok=True)
    rng = np.random.default_rng(3)
    n = 512
    concrete = 128 + 9 * noise(rng, n, 128) + 6 * noise(rng, n, 32) + 4 * noise(rng, n, 8) + rng.normal(0, 3, (n, n))
    concrete[:2] -= 35
    concrete[:, :2] -= 35                                   # expansion joints of the slab
    Image.fromarray(np.clip(np.dstack([concrete, concrete, concrete * 0.98]), 0, 255).astype(np.uint8)).save(TEX / 'concrete.png')
    wall = 212 + 3 * noise(rng, n, 64) + rng.normal(0, 1.5, (n, n))
    wall[:, ::128] -= 40                                    # sheet-metal panel seams
    wall[:, 1::128] += 18
    wall[int(n * .72):] *= 0.62                             # dado; image rows run downwards
    image = Image.fromarray(np.clip(np.dstack([wall * .97, wall * .98, wall]), 0, 255).astype(np.uint8))
    image.save(TEX / 'wall.png')
    image.transpose(Image.ROTATE_270).save(TEX / 'wall_side.png')     # the side wall plane is turned


geoms = []


def fmt(v):
    return ' '.join(f'{x:.4g}' for x in v)


def box(pos, half, material, **kw):
    add('box', pos, half, material, **kw)


def cyl(pos, radius, half, material, **kw):
    add('cylinder', pos, (radius, half), material, **kw)


def add(kind, pos, size, material, euler=None):
    e = f' euler="{fmt(euler)}"' if euler else ''
    geoms.append(f'<geom class="deco" type="{kind}" pos="{fmt(pos)}" size="{fmt(size)}" material="{material}"{e}/>')


ALONG_X, ALONG_Y = (0, np.pi / 2, 0), (np.pi / 2, 0, 0)


def building():
    add('plane', (0, 3.6, 1.6), (5.2, 1.6, .1), 'wall', euler=ALONG_Y)
    add('plane', (-5.2, 0, 1.6), (1.6, 3.6, .1), 'wall_side', euler=ALONG_X)
    for x in (-3.4, 0, 3.4):                                # columns and a cable duct on the back wall
        box((x, 3.53, 1.6), (.07, .07, 1.6), 'steel_dark')
    box((0, 3.55, 2.55), (5.2, .05, .06), 'zinc')
    # floor markings: cell boundary and a walkway in front of it
    for y in (-1.75, 2.05):
        box((0, y, .001), (3.2, .03, .001), 'safety_yellow')
    for x in (-3.2, 3.2):
        box((x, .15, .001), (.03, 1.9, .001), 'safety_yellow')
    for y in (-2.25, -3.05):
        for x in np.arange(-3.6, 3.7, .6):
            box((x, y, .001), (.18, .025, .001), 'paint_white')


def conveyor():
    for side in (-1, 1):
        box((0, side * .236, .735), (1.62, .006, .048), 'alu')
        box((0, side * .244, .752), (1.62, .002, .004), 'steel_dark')       # T-slot
        box((0, side * .244, .718), (1.62, .002, .004), 'steel_dark')
        for x in np.arange(-1.5, 1.51, .3):
            cyl((x, side * .247, .735), .008, .004, 'zinc', euler=ALONG_Y)
        for x in (-1.6, 1.6):                                                # roller bearings
            cyl((x, side * .247, .75), .032, .008, 'zinc', euler=ALONG_Y)
            cyl((x, side * .257, .75), .012, .004, 'steel_dark', euler=ALONG_Y)
        for x in (-1.5, 0, 1.5):                                             # levelling feet
            cyl((x, side * .2, .006), .05, .006, 'rubber')
            cyl((x, side * .2, .03), .012, .022, 'zinc')
        box((0, side * .2, .22), (1.5, .015, .02), 'alu')
    for x in (-1.5, 0, 1.5):
        box((x, 0, .22), (.015, .2, .02), 'alu')
    # drive: gear box and motor under the outfeed end
    box((1.42, -.3, .7), (.065, .05, .065), 'motor_blue')
    cyl((1.25, -.3, .7), .052, .105, 'motor_blue', euler=ALONG_X)
    for x in np.arange(1.17, 1.34, .028):
        cyl((x, -.3, .7), .058, .004, 'motor_blue', euler=ALONG_X)          # cooling fins
    cyl((1.13, -.3, .7), .045, .018, 'steel_dark', euler=ALONG_X)
    cyl((1.55, -.27, .73), .022, .03, 'zinc', euler=ALONG_Y)
    # photo-eye at the infeed
    for side in (-1, 1):
        box((-1.38, side * .255, .81), (.008, .006, .05), 'zinc')
        box((-1.38, side * .252, .862), (.018, .016, .014), 'safety_yellow' if side < 0 else 'steel_dark')
    cyl((-1.38, -.235, .862), .006, .003, 'lamp_red', euler=ALONG_Y)


def pedestals():
    for x in (-.7, .7):
        for y in (-.62, .62):
            box((x, y, .008), (.2, .2, .008), 'steel_dark')
            box((x, y, .85), (.14, .14, .01), 'zinc')
            for dx in (-.165, .165):
                for dy in (-.165, .165):
                    cyl((x + dx, y + dy, .022), .016, .008, 'zinc')
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):               # stiffeners
                box((x + dx * .135, y + dy * .135, .06), (.015 if dx else .008, .008 if dx else .015, .05), 'paint_cell')
            box((x, y + np.sign(y) * .122, .5), (.045, .002, .03), 'safety_yellow')   # name plate


def table(cx, cy, hx, hy, top, material='alu'):
    """Open frame inside the volume of a solid support that is hidden in the scene."""
    box((cx, cy, top - .012), (hx, hy, .012), 'zinc')
    for dx in (-hx + .02, hx - .02):
        for dy in (-hy + .02, hy - .02):
            box((cx + dx, cy + dy, (top - .024) / 2), (.02, .02, (top - .024) / 2), material)
            cyl((cx + dx, cy + dy, .005), .032, .005, 'rubber')
    for dy in (-hy + .02, hy - .02):
        box((cx, cy + dy, .18), (hx - .02, .012, .015), material)
    box((cx, cy, .19), (hx - .03, hy - .03, .006), 'steel_dark')


def bins():
    colors = dict(red=-.255, blue=-.085, green=.085, yellow=.255)
    for side in (-1, 1):
        y = side * .62
        table(0, y, .36, .13, .71)
        for color, x in colors.items():
            material = 'bin_' + color
            start = len(geoms)
            for dx in (-.078, .078):                                         # rim of the tote
                box((x + dx, y, .862), (.006, .12, .006), material)
            for dy in (-.114, .114):
                box((x, y + dy, .862), (.084, .006, .006), material)
            box((x, y + side * .119, .8), (.04, .001, .022), 'paint_white')  # label
            box((x, y + side * .121, .8), (.028, .001, .005), material)
            row = 'back' if side > 0 else 'front'                            # moves with its bin
            geoms[start:] = [f'<body name="look_{row}_{color}" mocap="true">' + ''.join(geoms[start:]) + '</body>']
            for dx in (-.055, .055):                                         # rails the full bin slides out on
                box((x + dx, side * 1.14, .7), (.008, .39, .01), 'zinc')
        for x in (-.32, .32):
            box((x, side * 1.51, .345), (.02, .02, .345), 'alu')
            box((x, side * 1.51, .005), (.05, .05, .005), 'steel_dark')
        box((0, side * 1.51, .68), (.34, .015, .012), 'alu')
    # reject bin on castors, item store at the infeed
    for dx in (-.12, .12):
        for dy in (-.21, .21):
            cyl((1.72 + dx, dy, .025), .025, .015, 'rubber', euler=ALONG_Y)
    table(-2.3, 0, .25, .36, .45)


def camera_gantry():
    x = -1.78
    for side in (-1, 1):
        box((x, side * .46, .9), (.025, .025, .9), 'alu')
        box((x, side * .46, .008), (.08, .08, .008), 'steel_dark')
    box((x, 0, 1.8), (.025, .485, .025), 'alu')
    box((x + .03, 0, 1.74), (.04, .055, .035), 'steel_dark')
    cyl((x + .03, 0, 1.69), .022, .018, 'lens')
    for y in (-.2, .2):
        box((x + .02, y, 1.76), (.025, .08, .012), 'lamp_white')


def fence():
    def run(a, b):
        a, b = np.array(a, float), np.array(b, float)
        length = np.linalg.norm(b - a)
        u = (b - a) / length
        mid = (a + b) / 2
        half = lambda thick: (length / 2, thick) if abs(u[0]) > .5 else (thick, length / 2)
        for z in (.16, .75, 1.38):
            box((*mid, z), (*half(.008), .008), 'steel_dark')
        for t in np.arange(.075, length, .075):                             # wire infill
            box((*(a + u * t), .77), (.0022, .0022, .61), 'steel_dark')
        for t in np.linspace(0, length, int(round(length / 1.0)) + 1):
            box((*(a + u * t), .72), (.025, .025, .72), 'safety_yellow')
            box((*(a + u * t), .006), (.06, .06, .006), 'steel_dark')

    run((-2.95, 1.85), (2.95, 1.85))
    run((-2.95, .55), (-2.95, 1.85))
    run((2.95, .55), (2.95, 1.85))
    for x in (-2.95, 2.95):                                                  # light curtain across the open front
        box((x, -1.55, .55), (.03, .03, .55), 'safety_yellow')
        box((x - np.sign(x) * .031, -1.55, .6), (.002, .012, .42), 'lens')
        box((x, -1.55, .006), (.07, .07, .006), 'steel_dark')


def controls():
    x, y = 3.5, 1.1
    box((x, y, .65), (.22, .34, .65), 'cabinet')
    box((x - .222, y, .65), (.002, .002, .62), 'steel_dark')                 # door seam
    for dy in (-.05, .05):
        box((x - .228, y + dy, .7), (.008, .008, .05), 'steel_dark')         # handles
    box((x - .226, y - .18, 1.05), (.006, .11, .08), 'steel_dark')
    box((x - .233, y - .18, 1.05), (.002, .095, .065), 'screen')
    box((x - .228, y + .17, 1.05), (.006, .05, .05), 'safety_yellow')
    cyl((x - .245, y + .17, 1.05), .028, .012, 'lamp_red', euler=ALONG_X)    # emergency stop
    cyl((x, y, 1.34), .012, .04, 'steel_dark')
    for i, material in enumerate(('lamp_green', 'lamp_amber_off', 'lamp_red_off')):
        cyl((x, y, 1.41 + .062 * i), .035, .03, material)
    for side in (-1, 1):                                                     # floor cable covers
        for px in (-.7, .7):
            box((px, side * .97, .012), (.04, .17, .012), 'rubber')
        box((0, side * 1.16, .012), (1.4, .04, .012), 'rubber')
    box((2.2, 1.16, .012), (1.08, .04, .012), 'rubber')
    box((1.36, -1.16, .012), (.04, .04, .012), 'rubber')
    box((1.36, 0, .012), (.03, 1.16, .012), 'rubber')


MATERIALS = {                      # name: (rgba, specular, shininess, reflectance, emission)
    'alu': ('.74 .76 .78 1', .7, .6, .05, 0), 'zinc': ('.58 .60 .62 1', .8, .7, 0, 0),
    'steel_dark': ('.16 .17 .19 1', .4, .4, 0, 0), 'paint_cell': ('.30 .32 .35 1', .3, .3, 0, 0),
    'paint_white': ('.88 .88 .86 1', .2, .2, 0, 0), 'rubber': ('.06 .06 .06 1', .05, .1, 0, 0),
    'safety_yellow': ('.96 .74 .06 1', .3, .3, 0, 0), 'motor_blue': ('.10 .25 .46 1', .5, .5, 0, 0),
    'cabinet': ('.80 .81 .79 1', .3, .3, 0, 0), 'screen': ('.10 .35 .55 1', .8, .8, 0, .8),
    'lens': ('.03 .04 .06 1', 1, 1, .2, 0), 'lamp_white': ('1 .98 .92 1', 0, 0, 0, 1),
    'lamp_green': ('.15 .95 .35 1', .3, .3, 0, .9), 'lamp_amber_off': ('.45 .30 .05 1', .5, .5, 0, 0),
    'lamp_red_off': ('.40 .07 .06 1', .5, .5, 0, 0), 'lamp_red': ('.85 .08 .06 1', .5, .5, 0, .25),
    'bin_red': ('.85 .16 .12 1', .4, .4, 0, 0), 'bin_blue': ('.12 .38 .85 1', .4, .4, 0, 0),
    'bin_green': ('.15 .65 .25 1', .4, .4, 0, 0), 'bin_yellow': ('.95 .80 .10 1', .4, .4, 0, 0),
}


def stock_scene(extra=56):
    """The cell with a larger item stock, for bins that keep their items. The spare items lie out
    of sight behind the side wall until the feeder picks them."""
    shapes = [('box', '0.028 0.028 0.028', .028), ('cylinder', '0.028 0.03', .03), ('sphere', '0.03', .03)]
    colors = [('red', '.85 .16 .12 1'), ('blue', '.12 .38 .85 1'), ('green', '.15 .65 .25 1'), ('yellow', '.95 .80 .10 1')]
    bodies = []
    for i in range(extra):
        shape, size, half = shapes[(i // 4) % 3]
        color, rgba = colors[i % 4]
        name = f'item_{25 + i:02d}_{color}_{shape}'
        bodies.append(f'<body name="{name}" pos="{-5.6 - .11 * (i // 8):.3f} {-.385 + .11 * (i % 8):.3f} {half + .0005}">'
                      f'<freejoint name="{name}_free" /><geom type="{shape}" size="{size}" mass="0.15" rgba="{rgba}" '
                      f'friction="1.0 .01 .001" condim="4" /></body>')
    xml = ('<!-- Generated by tools/make_factory_visuals.py. -->\n<mujoco model="Quad UR10e sorting cell, bins keep their items">\n'
           '  <include file="conveyor_scene.xml" />\n  <worldbody>\n    ' + '\n    '.join(bodies) + '\n  </worldbody>\n</mujoco>\n')
    (MODELS / 'conveyor_scene_bins.xml').write_text(xml)


def main():
    textures()
    stock_scene()
    for part in (building, conveyor, pedestals, bins, camera_gantry, fence, controls):
        part()
    assets = [f'<material name="{n}" rgba="{c}" specular="{s}" shininess="{h}" reflectance="{r}" emission="{e}"/>'
              for n, (c, s, h, r, e) in MATERIALS.items()]
    assets += ['<texture name="wall" type="2d" file="textures/wall.png"/>',
               '<material name="wall" texture="wall" texrepeat="4 1" specular="0.05" shininess="0.05"/>',
               '<texture name="wall_side" type="2d" file="textures/wall_side.png"/>',
               '<material name="wall_side" texture="wall_side" texrepeat="1 3" specular="0.05" shininess="0.05"/>']
    xml = ('<!-- Generated by tools/make_factory_visuals.py: appearance only, edit the script. -->\n<mujocoinclude>\n'
           '  <default>\n    <default class="deco">\n      <geom contype="0" conaffinity="0" group="2"/>\n    </default>\n  </default>\n'
           '  <asset>\n    ' + '\n    '.join(assets) + '\n  </asset>\n  <worldbody>\n    ' + '\n    '.join(geoms) + '\n  </worldbody>\n</mujocoinclude>\n')
    (MODELS / 'conveyor_visuals.xml').write_text(xml)
    print(f'{len(geoms)} visual geoms')


if __name__ == '__main__':
    main()
