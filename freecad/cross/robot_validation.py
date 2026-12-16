"""Validate a RobotCAD model before writing its description package."""

from collections import Counter, defaultdict
from dataclasses import dataclass
from math import isfinite

from .wb_utils import get_valid_urdf_name, ros_name


@dataclass(frozen=True)
class RobotIssue:
    message: str
    obj: object
    blocking: bool = True


def tree_problems(nodes, edges):
    """Return roots, children with multiple parents, and nodes in cycles."""
    incoming = Counter(child for _, child in edges)
    roots = [node for node in nodes if not incoming[node]]
    parents = defaultdict(list)
    for parent, child in edges:
        parents[child].append(parent)

    cyclic = set()
    visited = set()
    for node in nodes:
        path = {}
        while node not in visited and len(parents[node]) == 1:
            if node in path:
                cyclic.update(entry for entry, index in path.items() if index >= path[node])
                break
            path[node] = len(path)
            node = parents[node][0]
        visited.update(path)
    return roots, [node for node in nodes if incoming[node] > 1], cyclic


def check_robot(robot, simulation=False):
    """Return object-specific issues from the model without changing it."""
    links = robot.Proxy.get_links()
    joints = robot.Proxy.get_joints()
    issues = []

    def report(obj, message, blocking=True):
        issues.append(RobotIssue(f'{obj.Label}: {message}', obj, blocking))

    for objects in (links, joints):
        names = [get_valid_urdf_name(ros_name(obj)) for obj in objects]
        counts = Counter(names)
        for obj, name in zip(objects, names):
            if not name or counts[name] > 1:
                report(obj, f'Choose a unique URDF name. Current export name is {name!r}.')
            elif any(char in name.replace('&quot;', '') for char in '&<>'):
                report(obj, 'Remove &, <, or > from the export name.')

    edges = []
    for joint in joints:
        parent = robot.Proxy.get_link(joint.Parent) if joint.Parent else None
        child = robot.Proxy.get_link(joint.Child) if joint.Child else None
        if parent is None:
            report(joint, 'Select a parent link from this robot.')
        if child is None:
            report(joint, 'Select a child link from this robot.')
        if parent is not None and child is not None:
            edges.append((parent.Name, child.Name))
        if joint.Type in ('prismatic', 'revolute'):
            lower, upper = joint.LowerLimit, joint.UpperLimit
            if not all(map(isfinite, (lower, upper))) or lower > upper:
                report(joint, 'Set finite limits with the lower limit at or below the upper limit.')
        if joint.Type in ('prismatic', 'revolute', 'continuous'):
            limits = (joint.Effort, joint.Velocity)
            if not all(isfinite(value) and value >= 0 for value in limits):
                report(joint, 'Set finite, nonnegative effort and velocity limits.')
            elif simulation and 0 in limits:
                report(joint, 'Set positive effort and velocity limits if this joint should move in Gazebo.', False)

    roots, multiple_parents, cyclic = tree_problems([link.Name for link in links], edges)
    if not links:
        report(robot, 'Add at least one link.')
    elif len(roots) > 1:
        for name in roots:
            report(robot.Document.getObject(name), 'Connect the robot into one tree with a single base link.')
    elif not roots:
        report(robot, 'The robot needs one base link without a parent joint.')
    for link in links:
        if link.Name in multiple_parents:
            report(link, 'Keep only one joint with this link as its child.')
        if link.Name in cyclic:
            report(link, 'Remove a joint in this kinematic loop.')

    if simulation:
        for link in links:
            if link.Visual and not link.Collision:
                report(link, 'Add collision geometry if this link should make contact in Gazebo.', False)
            if link.Visual and not (link.Mass.Value > 0 and all(
                isfinite(value) and value > 0 for value in (link.Ixx, link.Iyy, link.Izz)
            )):
                report(link, 'Check mass and inertia before simulating this link in Gazebo.', False)
    return issues
