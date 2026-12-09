"""Gazebo Classic practice arena reconstructed from the lecture's plan view."""
from copy import deepcopy
from itertools import groupby
from math import cos, pi, sin
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import yaml


def shelf_point(face, depth=0., left=0.):
    x, y, yaw = face
    return x + depth*cos(yaw) - left*sin(yaw), y + depth*sin(yaw) + left*cos(yaw)


def station_faces(layout, room, shift=0.):
    """Return the support and target faces for a drawn simulation attempt."""
    nominal = tuple(layout['shelves'][room])
    if room == 'B':
        return nominal, nominal
    yaw = nominal[2]
    left = shift if room == 'A' else -shift
    target = (*shelf_point(nominal, left=left), yaw)
    limit = layout.get('supports', {}).get(room, {}).get('box_shift_limit')
    if limit is None:
        return nominal, target
    if not abs(shift) <= limit + 1e-8:
        raise ValueError(f'{room} box shift exceeds its ±{limit:g} m floor range')
    return target, target


def box(link, name, pose, size, color, collision=True):
    for tag in (('visual', 'collision') if collision else ('visual',)):
        part = ET.SubElement(link, tag, name=name + '_' + tag)
        ET.SubElement(part, 'pose').text = ' '.join(str(x) for x in pose)
        shape = ET.SubElement(ET.SubElement(part, 'geometry'), 'box')
        ET.SubElement(shape, 'size').text = ' '.join(str(x) for x in size)
        if tag == 'visual':
            material = ET.SubElement(part, 'material')
            for prop in ('ambient', 'diffuse'):
                ET.SubElement(material, prop).text = color


def shelf_contact(collision):
    # The stock stand requests kp=1e13. That contact against a 1 g simulated
    # finger can launch the whole base when the gripper opens at shelf height.
    parent = collision
    for name in ('surface', 'contact', 'ode'):
        child = parent.find(name)
        parent = child if child is not None else ET.SubElement(parent, name)
    for name, value in (('kp', '12000'), ('kd', '12'), ('max_vel', '.03'), ('min_depth', '.0001')):
        element = parent.find(name)
        if element is None:
            element = ET.SubElement(parent, name)
        element.text = value


def grid_walls(link, yaml_path, height):
    """Extrude the occupied PGM runs at their map-server coordinates."""
    path = Path(yaml_path)
    metadata = yaml.safe_load(path.read_text())
    pixels = cv2.imread(str(path.parent / metadata['image']), cv2.IMREAD_GRAYSCALE)
    if pixels is None or metadata.get('mode') != 'trinary':
        raise ValueError(f'expected a readable trinary occupancy map at {path}')
    resolution = metadata['resolution']
    ox, oy, yaw = metadata['origin']
    occupancy = (pixels / 255. if metadata['negate'] else 1. - pixels / 255.) > metadata['occupied_thresh']
    # Start with the row at the map origin. Merge identical horizontal runs
    # vertically, preserving every occupied cell without hundreds of models.
    active = {}
    for row, mask in enumerate([*occupancy[::-1], []]):
        columns = (n for n, occupied in enumerate(mask) if occupied)
        runs = set()
        for _, group in groupby(enumerate(columns), key=lambda item: item[1] - item[0]):
            span = [col for _, col in group]
            runs.add((span[0], span[-1] + 1))
        for start, end in active.keys() - runs:
            bottom = active.pop((start, end))
            dx, dy = (start + end) * resolution / 2, (bottom + row) * resolution / 2
            x, y = ox + dx*cos(yaw) - dy*sin(yaw), oy + dx*sin(yaw) + dy*cos(yaw)
            box(link, f'wall_{bottom}_{start}', (x, y, height/2, 0, 0, yaw),
                ((end-start)*resolution, (row-bottom)*resolution, height), '0.66 0.50 0.34 1')
        for run in runs - active.keys():
            active[run] = row


def make_classroom(world, cfg, pick_shift=0., place_shift=0., wide_b_shelf=False,
                   grid_map=None, practice_room=None):
    """Keep ROBOTIS lighting, physics and ground. Replace its room and saved poses."""
    stand_template = world.find("model[@name='unit_stand_1']")
    for child in list(world):
        if child.tag == 'state' or (child.tag == 'model' and child.get('name') != 'ground_plane'):
            world.remove(child)
    # The reference floor has mu=100 and mu2=50. With the wheel model this
    # produced nonphysical metres-per-second lateral jumps during slow turns.
    friction = world.find("model[@name='ground_plane']/link/collision/surface/friction/ode")
    friction.find('mu').text = friction.find('mu2').text = '0.8'
    model = ET.SubElement(world, 'model', name='classroom')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='layout')
    layout = cfg['classroom']
    if grid_map:
        grid_walls(link, grid_map, layout.get('wall_height', .38))
    else:
        for name, (x, y, sx, sy) in layout['walls'].items():
            box(link, name, (x, y, .19, 0, 0, 0), (sx, sy, .38), '0.66 0.50 0.34 1')
    for room in layout['shelves']:
        if room == 'A' and layout.get('a_training_only') and practice_room != 'A':
            continue
        shift = pick_shift if room == 'A' else place_shift
        face, marker_face = station_faces(layout, room, shift)
        yaw = face[2]
        b_stand = layout.get('b_stand', {})
        if room == 'B' and b_stand.get('open'):
            # A shelf top held by two thin legs against the wall: the LiDAR
            # plane passes underneath and sees the wall behind the objects.
            depth, height, top = b_stand['depth'], b_stand['height'], .02
            width = .52 if wide_b_shelf else .40
            cx, cy = shelf_point(face, depth=depth / 2)
            box(link, 'top_B', (cx, cy, height - top / 2, 0, 0, yaw), (depth, width, top), '0.55 0.55 0.55 1')
            shelf_contact(link.find("collision[@name='top_B_collision']"))
            for i, side in enumerate((1, -1)):
                d = depth - .01
                lx, ly = shelf_point(face, depth=d, left=side * (width / 2 - .01))
                box(link, f'leg_B_{i}', (lx, ly, (height - top) / 2, 0, 0, yaw), (.02, .02, height - top),
                    '0.35 0.35 0.35 1')
            continue
        dimensions = layout.get('supports', {}).get(room, {})
        depth = dimensions.get('depth', .20)
        width = dimensions.get('width', .60)
        height = dimensions.get('height', .20)
        cx, cy = shelf_point(face, depth=depth/2)
        stand = deepcopy(stand_template)
        stand.set('name', 'shelf_' + room)
        stand.find('static').text = 'true'
        cz = (height - .010) / 2
        if room == 'B':
            # The default stand is 0.20 m deep and tall; b_stand can change its size.
            depth, height = b_stand.get('depth', depth), b_stand.get('height', height)
            # The front face must also support a LiDAR plane at both extreme clicks.
            width = dimensions.get('width', .52 if wide_b_shelf else .40)
            cx, cy = shelf_point(face, depth=depth / 2)
            cz = height / 2
        stand.find('link/pose').text = f'{cx} {cy} {cz} 0 0 {yaw}'
        shelf_contact(stand.find('link/collision'))
        world.append(stand)
        color = dimensions.get('color')
        if color:
            for material in stand.findall('link/visual/material'):
                material.clear()
                for prop in ('ambient', 'diffuse'):
                    ET.SubElement(material, prop).text = color
        if room == 'B':
            for size in stand.findall('link/*/geometry/box/size'):
                size.text = f'{depth} {width} {height}'
            continue
        # One continuous support surface, including where the payload straddles
        # an edge of the pedestal. Coplanar collision faces destabilize ODE.
        # Lecture 13 p14 draws Place positions up to 25 cm. The 0.60 m face
        # keeps a marker and payload at ±25 cm in front of a LiDAR-visible face.
        for size in stand.findall('link/*/geometry/box/size'):
            size.text = f'{depth} {width} {height-.010}'
        box(link, 'top_' + room, (cx, cy, height-.005, 0, 0, yaw),
            (depth, width, .010), color or '0.65 0.65 0.65 1')
        shelf_contact(link.find(f"collision[@name='top_{room}_collision']"))
        # Columns run to the camera's right and rows run down towards the floor.
        ident = cfg['stations'][room]['id']
        family = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg['family']))
        cells = int(family.markerSize) + 2
        if hasattr(cv2.aruco, 'generateImageMarker'):
            bits = cv2.aruco.generateImageMarker(family, ident, cells)
        else:
            bits = cv2.aruco.drawMarker(family, ident, cells)
        cell = cfg['marker_size'] / cells
        middle = (cells - 1)/2
        mx, my = shelf_point(marker_face, depth=-.0005)
        marker_z = dimensions.get('marker_z', .094)
        box(link, f'paper_{room}', (mx, my, marker_z, 0, 0, yaw),
            (.0007, (cells+2)*cell, (cells+2)*cell), '1 1 1 1', collision=False)
        for row in range(cells):
            for col in range(cells):
                if bits[row, col] == 0:
                    mx, my = shelf_point(marker_face, depth=-.001, left=(middle-col)*cell)
                    box(link, f'marker_{room}_{row}_{col}', (mx, my, marker_z+(middle-row)*cell, 0, 0, yaw),
                        (.0002, cell, cell), '0.006 0.006 0.006 1', collision=False)
    camera = world.find('gui/camera/pose')
    if camera is not None:
        camera.text = f'1.85 -0.64 6.5 0 {pi/2} {pi/2}'
