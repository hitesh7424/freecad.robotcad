"""Build an editable differential-drive example using the standard URDF importer."""

from math import isfinite
from xml.etree import ElementTree as ET


def differential_drive_description(length, width, radius, track):
    """Return a primitive URDF. All input dimensions are in millimeters."""
    if not all(isfinite(value) and value > 0 for value in (length, width, radius, track)):
        raise ValueError('Enter positive, finite dimensions.')
    length, width, radius, track = (value / 1000 for value in (length, width, radius, track))
    tire_width = radius / 3
    if track <= width + tire_width:
        raise ValueError('Wheel track must exceed chassis width plus one tire width.')

    thickness = radius / 2
    support_radius = min(radius / 4, length / 6)
    robot = ET.Element('robot', name='diff_drive_robot')

    def add_link(name, geometry, dimensions, mass, inertia, origin='0 0 0', color='0.2 0.4 0.7 1'):
        link = ET.SubElement(robot, 'link', name=name)
        for role in ('visual', 'collision'):
            item = ET.SubElement(link, role)
            ET.SubElement(item, 'origin', xyz=origin)
            ET.SubElement(ET.SubElement(item, 'geometry'), geometry, dimensions)
            if role == 'visual':
                material = ET.SubElement(item, 'material', name=name + '_material')
                ET.SubElement(material, 'color', rgba=color)
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'origin', xyz=origin)
        ET.SubElement(inertial, 'mass', value=str(mass))
        ET.SubElement(inertial, 'inertia', ixx=str(inertia[0]), iyy=str(inertia[1]),
                      izz=str(inertia[2]), ixy='0', ixz='0', iyz='0')

    def add_joint(name, kind, child, xyz, rpy='0 0 0'):
        joint = ET.SubElement(robot, 'joint', name=name, type=kind)
        ET.SubElement(joint, 'parent', link='base_link')
        ET.SubElement(joint, 'child', link=child)
        ET.SubElement(joint, 'origin', xyz=xyz, rpy=rpy)
        if kind == 'continuous':
            ET.SubElement(joint, 'axis', xyz='0 0 1')
            ET.SubElement(joint, 'limit', effort='2', velocity='30')

    mass = 2.0
    add_link('base_link', 'box', {'size': f'{length} {width} {thickness}'}, mass,
             tuple(mass * (a*a + b*b) / 12 for a, b in
                   ((width, thickness), (length, thickness), (length, width))),
             origin=f'0 0 {thickness / 2}')
    for side, sign in (('left', 1), ('right', -1)):
        mass = 0.25
        radial = mass * (3 * radius**2 + tire_width**2) / 12
        name = f'{side}_wheel'
        add_link(name, 'cylinder', {'radius': str(radius), 'length': str(tire_width)},
                 mass, (radial, radial, mass * radius**2 / 2), color='0.12 0.12 0.12 1')
        add_joint(name + '_joint', 'continuous', name, f'0 {sign * track / 2} 0',
                  rpy='-1.5707963267948966 0 0')

    # Two low-friction ball supports stabilize the chassis at rest.
    for end, sign in (('front', 1), ('rear', -1)):
        name = f'{end}_support'
        mass = 0.05
        add_link(name, 'sphere', {'radius': str(support_radius)}, mass,
                 (2 * mass * support_radius**2 / 5,) * 3, color='0.4 0.4 0.4 1')
        add_joint(name + '_joint', 'fixed', name,
                  f'{sign * length / 3} 0 {support_radius - radius}')
    return ET.tostring(robot, encoding='unicode')


def make_differential_drive(doc, length, width, radius, track):
    """Create the starter in the caller's document transaction."""
    from urdf_parser_py.urdf import URDF

    from .controller_proxy import make_controller
    from .robot_from_urdf import robot_from_urdf
    from .wb_utils import ros_name

    description = differential_drive_description(length, width, radius, track)
    robot = robot_from_urdf(doc, URDF.from_xml_string(description), manage_transaction=False)
    joints = {joint.Label2: joint for joint in robot.Proxy.get_joints()}

    parameters = {}
    for name, type_name, value in (
        ('left_wheel_names', 'App::PropertyLinkList', [joints['left_wheel_joint']]),
        ('right_wheel_names', 'App::PropertyLinkList', [joints['right_wheel_joint']]),
        ('wheel_radius', 'App::PropertyFloat', radius / 1000),
        ('wheel_separation', 'App::PropertyFloat', track / 1000),
    ):
        parameters[name] = {'type': type_name, 'type_fc': type_name,
                            'full_name': name, 'default_value': value}
    controller = make_controller({
        'name': 'diff_drive_controller',
        'controller_plugin_class_name': 'diff_drive_controller/DiffDriveController',
        'parameters': parameters,
        'parameters_flatten': {},
    }, doc=doc)
    robot.addObject(controller)
    for link in robot.Proxy.get_links():
        if 'support' in ros_name(link):
            link.GazeboFriction = 0.0
    robot.ExportNav2Slam = False
    robot.AutoStartEkf = False
    robot.SpawnZ = max(0.15, radius / 1000 + 0.02)
    return robot
