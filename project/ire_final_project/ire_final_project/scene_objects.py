"""SDF geometry and initial poses for one home-service practice attempt."""
from math import atan2, cos, hypot, pi, sin
from xml.etree import ElementTree as ET

from .classroom import box, shelf_contact, shelf_point, station_faces


def candidate_visuals(kind):
    """Small bottle with a shoulder and cap, or a blue ceramic cup with a handle."""
    parts = []

    def cylinder(label, radius, length, color, z, y=0., roll=0.):
        parts.append(f'<visual name="{label}"><pose>0 {y} {z} {roll} 0 0</pose><geometry>'
                     f'<cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>'
                     f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>'
                     '<specular>0.35 0.35 0.35 1</specular></material></visual>')

    if kind == 'bottle':
        glass, label = '0.48 0.72 0.82', '0.78 0.08 0.07'
        cylinder('base', .0157, .043, glass, -.0085)
        cylinder('label', .0160, .016, label, -.007)
        cylinder('label_stripe', .0161, .003, '0.94 0.91 0.84', -.003)
        for i in range(6):
            cylinder(f'shoulder_{i}', .0155 - i*.00145, .0016, glass, .0135 + i*.0015)
        cylinder('neck', .0073, .005, glass, .023)
        cylinder('cap', .0085, .006, label, .027)
    else:
        blue = '0.06 0.24 0.69'
        for i in range(8):
            cylinder(f'ceramic_{i}', .0158 + .0006*i, .0048, blue, -.0167 + .00465*i)
        cylinder('lip', .0202, .0017, '0.79 0.86 0.89', .0182)
        cylinder('interior', .0185, .0005, '0.09 0.13 0.21', .0190)
        # The loop lies in the plane facing the camera.
        points = [(.0175 + .015*sin(i*pi/12), .015*cos(i*pi/12)) for i in range(13)]
        for i, ((y, z), (yn, zn)) in enumerate(zip(points, points[1:])):
            cylinder(f'handle_{i}', .0028, hypot(yn-y, zn-z) + .0013, blue,
                     (z+zn)/2, (y+yn)/2, atan2(y-yn, zn-z))
    return ''.join(parts)


def body(name, color, radius, height, kind=None):
    mass = 0.020
    radial = mass * (3 * radius**2 + height**2) / 12
    axial = mass * radius**2 / 2
    geo = f'<geometry><cylinder><radius>{radius}</radius><length>{height}</length></cylinder></geometry>'
    # Match the new cup's 20.2 mm ceramic lip. A 28 mm invisible collar snagged
    # the open fingers on withdrawal and knocked a resting cup off the shelf.
    rim_radius = .0202 if kind == 'cup' else radius + .008
    rim = f'<geometry><cylinder><radius>{rim_radius}</radius><length>0.005</length></cylinder></geometry>'
    rim_pose = f'<pose>0 0 {height / 2 - .003} 0 0 0</pose>'
    stiffness, damping = (1500, 8) if kind == 'cup' else (5000, 5)
    surface = f"""<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>
      <contact><ode><kp>{stiffness}</kp><kd>{damping}</kd><max_vel>0.02</max_vel><min_depth>0.0001</min_depth>
      </ode></contact></surface>"""
    visuals = (candidate_visuals(kind) if kind else
               f'<visual name="visual">{geo}<material><ambient>{color} 1</ambient>'
               f'<diffuse>{color} 1</diffuse></material></visual>'
               f'<visual name="rim">{rim_pose}{rim}<material><ambient>0.8 0.8 0.8 1</ambient>'
               '<diffuse>0.8 0.8 0.8 1</diffuse></material></visual>')
    return f"""<sdf version="1.6"><model name="{name}"><static>false</static>
      <allow_auto_disable>false</allow_auto_disable><link name="body">
      <inertial><mass>{mass}</mass><inertia><ixx>{radial}</ixx><iyy>{radial}</iyy><izz>{axial}</izz>
      <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="body_collision">{geo}{surface}</collision>
      <collision name="rim_collision">{rim_pose}{rim}{surface}</collision>
      {visuals}</link></model></sdf>"""



def field_payload(name, kind, dimensions):
    """Rigid, photo-sized substitutes. One link, with contacts on the pictured surfaces."""
    height, radius, mass = (dimensions[k] for k in ('height', 'radius', 'mass'))
    root = ET.Element('sdf', version='1.6')
    model = ET.SubElement(root, 'model', name=name)
    link = ET.SubElement(model, 'link', name='body')
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = str(mass)
    inertia = ET.SubElement(inertial, 'inertia')
    transverse = mass * (3*radius**2 + height**2)/12
    for key, value in zip(('ixx','iyy','izz','ixy','ixz','iyz'),
                          (transverse, transverse, mass*radius**2/2, 0., 0., 0.)):
        ET.SubElement(inertia, key).text = str(value)

    def segment(label, pose, shape, properties, color):
        for tag in ('collision', 'visual'):
            element = ET.SubElement(link, tag, name=label+'_'+tag)
            ET.SubElement(element, 'pose').text = ' '.join(map(str, pose))
            geometry = ET.SubElement(ET.SubElement(element, 'geometry'), shape)
            for key, value in properties.items():
                ET.SubElement(geometry, key).text = str(value)
            if tag == 'visual':
                material = ET.SubElement(element, 'material')
                for prop in ('ambient', 'diffuse'):
                    ET.SubElement(material, prop).text = color
            else:
                ode = ET.SubElement(ET.SubElement(ET.SubElement(element, 'surface'), 'contact'), 'ode')
                for key, value in [('kp', '5000'), ('kd', '6'), ('max_vel', '0.02')]:
                    ET.SubElement(ode, key).text = value

    def cylinder(label, z, length, r, color):
        segment(label, (0, 0, z, 0, 0, 0), 'cylinder', {'radius': r, 'length': length}, color)

    if kind == 'bottle':
        # The upper 30% includes a stepped shoulder and the narrower blue cap.
        bottle_color = '0.67 0.84 0.89 1'
        cap_radius = dimensions['cap_radius']
        cylinder('bottle', -.15*height, .70*height, radius, bottle_color)
        for i in range(4):
            cylinder(f'shoulder_{i}', (.22+i*.04)*height, .04*height,
                     radius + (cap_radius-radius)*(i+1)/5, bottle_color)
        cylinder('neck', .40*height, .08*height, cap_radius*.92, bottle_color)
        cylinder('cap', .47*height, .06*height, cap_radius, '0.08 0.48 0.82 1')
    else:
        # A thin floor and tapered side panels keep the cup open at its rim.
        r0 = dimensions['base_radius']
        thickness = .0015
        white = '0.90 0.87 0.80 1'
        cylinder('bottom', (thickness-height)/2, thickness, r0, white)
        r_mid = (r0+radius)/2 - thickness/2
        panels = 16
        for i in range(panels):
            theta = i*2*pi/panels
            pose = (r_mid*cos(theta), r_mid*sin(theta), 0, 0, atan2(radius-r0,height), theta)
            width = 2*radius*sin(pi/panels)
            size = f'{thickness} {width} {hypot(height,radius-r0)}'
            segment(f'side_{i}', pose, 'box', {'size': size}, white)
    return ET.tostring(root, encoding='unicode')


def field_pillar(name, dims, static):
    """The broad white foot and narrower stem in the arena photographs."""
    root = ET.Element('sdf', version='1.6')
    model = ET.SubElement(root, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true' if static else 'false'
    link = ET.SubElement(model, 'link', name='body')
    height, lower, stem = dims['height'], dims['base_height'], dims['stem_width']
    shapes = [('foot', (dims['base_depth'], dims['base_width'], lower), (lower-height)/2),
              ('stem', (stem, stem, height-lower), lower/2)]
    for label, size, z in shapes:
        box(link, label, (0, 0, z, 0, 0, 0), size, '0.95 0.95 0.93 1')
        shelf_contact(link.find(f"collision[@name='{label}_collision']"))
    if not static:
        mass = dims['mass']
        volume = sum(x*y*z for _, (x,y,z), _ in shapes)
        pieces = [(mass*x*y*z/volume, x, y, z, center) for _, (x,y,z), center in shapes]
        com = sum(m*center for m, _, _, _, center in pieces)/mass
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = str(mass)
        ET.SubElement(inertial, 'pose').text = f'0 0 {com} 0 0 0'
        inertia = ET.SubElement(inertial, 'inertia')
        ixx = sum(m*((y*y+z*z)/12+(center-com)**2) for m, x, y, z, center in pieces)
        iyy = sum(m*((x*x+z*z)/12+(center-com)**2) for m, x, y, z, center in pieces)
        izz = sum(m*(x*x+y*y)/12 for m, x, y, z, center in pieces)
        for key, value in zip(('ixx','iyy','izz','ixy','ixz','iyz'), (ixx,iyy,izz,0.,0.,0.)):
            ET.SubElement(inertia, key).text = str(value)
    return ET.tostring(root, encoding='unicode')


def practice_entities(layout, room, pick_shift, swap, obstacles, b_left=.060, b_right=.060):
    sites = layout['obstacles'] if layout else [(0.36, 0.16, 0.), (0.50, -0.58, 0.), (-0.55, 0.35, 0.)]
    for i in obstacles:
        x, y, yaw = sites[i - 1]
        name = f'final_obstacle_{i}'
        pillar = layout.get('pillar') if layout else None
        if pillar:
            yield name, field_pillar(name, pillar, static=True), (x, y, pillar['height']/2, yaw)
            continue
        shape = ('<box><size>0.18 0.10 0.25</size></box>' if layout else
                 '<cylinder><radius>0.055</radius><length>0.25</length></cylinder>')
        geo = f'<geometry>{shape}</geometry>'
        sdf = (f'<sdf version="1.6"><model name="{name}"><static>true</static><link name="post">'
               f'<collision name="c">{geo}</collision><visual name="v">{geo}</visual></link></model></sdf>')
        yield name, sdf, (x, y, .125, yaw)
    shift = -.060 if swap else .060
    a, bottle, cup = (1.325, .39), (.9 + shift, -1.322), (.9 - shift, -1.322)
    if layout:
        a_depth = layout['pillar']['base_depth']/2 if 'pillar' in layout else .025
        _, target_face = station_faces(layout, 'A', pick_shift)
        a = shelf_point(target_face, depth=a_depth)
        if not (.04 <= b_left <= .20 and .04 <= b_right <= .20):
            raise ValueError('B objects must be 4–20 cm from the centre on their respective sides')
        if layout.get('payloads'):
            radius = max(v['radius'] for v in layout['payloads'].values())
            if max(b_left, b_right) + radius + .005 > layout['supports']['B']['width'] / 2:
                raise ValueError('B object would overhang the measured support')
        depth = layout.get('b_object_depth', .022)
        left = shelf_point(layout['shelves']['B'], depth=depth, left=b_left)
        right = shelf_point(layout['shelves']['B'], depth=depth, left=-b_right)
        bottle, cup = (right, left) if swap else (left, right)
    specs = ([('final_A', a, .016, .060, '0.85 0.08 0.04', None)] if room == 'A' else
             [('final_B_target', bottle, .016, .060, '0.85 0.08 0.04', 'bottle'),
              ('final_B_other', cup, .020, .038, '0.05 0.20 0.85', 'cup')])
    surface = layout.get('supports', {}).get(room, {}).get('height', .20) if layout else .20
    if layout and room == 'B':
        surface = layout.get('b_stand', {}).get('height', surface)
    for name, (x, y), radius, height, color, kind in specs:
        dims = layout.get('payloads', {}).get(kind) if layout else None
        yaw = 0.
        if dims:
            height = dims['height']
            sdf = field_payload(name, kind, dims)
        elif room == 'A' and layout and layout.get('pillar'):
            height = layout['pillar']['height']
            sdf = field_pillar(name, layout['pillar'], static=False)
            yaw = layout['shelves']['A'][2]
        else:
            sdf = body(name, color, radius, height, kind if layout else None)
        yield name, sdf, (x, y, surface + .001 + height/2, yaw)


def add_practice_entities(world, entities):
    for _, sdf, (x, y, z, yaw) in entities:
        model = ET.fromstring(sdf).find('model')
        ET.SubElement(model, 'pose').text = f'{x} {y} {z} 0 0 {yaw}'
        world.append(model)
