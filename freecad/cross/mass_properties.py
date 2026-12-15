"""Mass properties shared by the RobotCAD calculator and URDF export."""

from math import isclose, isfinite

import FreeCAD as fc

from .freecad_utils import (
    center_of_gravity_mm, correct_matrix_of_inertia, get_compound, matrix_of_inertia,
    quantity_as, volume_mm3,
)
from .wb_utils import ros_name


def set_link_inertia(link, center, matrix, volume):
    """Scale the geometric inertia to kg m² and locate its frame on the link."""
    inertia = correct_matrix_of_inertia(matrix, volume, link.Mass)
    mount = link.MountedPlacement
    link.CenterOfMass = fc.Placement(mount * center, mount.Rotation, fc.Vector())
    for name in ('Ixx', 'Ixy', 'Ixz', 'Iyy', 'Iyz', 'Izz'):
        link.clearExpression(name)
    link.Ixx = inertia.A11
    link.Ixy = inertia.A12
    link.Ixz = inertia.A13
    link.Iyy = inertia.A22
    link.Iyz = inertia.A23
    link.Izz = inertia.A33
    link.CenterOfMassGlobalCoords = link.Placement * mount.inverse() * link.CenterOfMass


def update_robot_mass(robot):
    """Update the total mass and mass-weighted center from all links."""
    links = robot.Proxy.get_links()
    if any(link.Mass.Value <= 0 for link in links):
        robot.Mass = 0
        return
    total = sum(link.Mass.Value for link in links)
    robot.Mass = total
    if total:
        center = fc.Vector()
        for link in links:
            center += (link.Mass.Value / total) * link.CenterOfMassGlobalCoords.Base
        robot.CenterOfMassGlobalCoords = fc.Placement(center, fc.Rotation())
        for joint in robot.Proxy.get_joints():
            joint.PlacementRelTotalCenterOfMass = robot.CenterOfMassGlobalCoords.inverse() * joint.Placement


def apply_custom_weight(robot):
    """Distribute the target mass across automatic links at a uniform density."""
    target = quantity_as(robot.CustomWeight, 'kg')
    if not isfinite(target) or target <= 0:
        raise ValueError('Custom Weight must be positive, or zero to use materials.')

    reserved = 0.0
    automatic_volume = 0.0
    geometry = []
    for link in robot.Proxy.get_links():
        if link.CalculateInertiaBasedOnMass and link.MaterialNotCalculate:
            raise ValueError(f'{link.Label}: choose one manual mass mode.')
        fixed = link.MaterialNotCalculate or link.CalculateInertiaBasedOnMass
        if fixed:
            mass = quantity_as(link.Mass, 'kg')
            if not isfinite(mass) or mass <= 0:
                raise ValueError(f'{link.Label}: set a positive manual mass.')
            reserved += mass
        if link.MaterialNotCalculate:
            continue

        if not link.Real:
            raise ValueError(f'{link.Label}: no Real geometry for mass calculation.')
        name = ros_name(link)
        compound = get_compound(link.Real, fc.Placement(), 'inert_link_' + name,
                                'inert_el_' + name, zeroing_real_objs_placement=True)
        try:
            volume = volume_mm3(compound)
            center = center_of_gravity_mm(compound)
            matrix = matrix_of_inertia(compound)
            if not volume or not isfinite(volume) or volume <= 0 or center is None or matrix is None:
                raise ValueError(f'{link.Label}: Real geometry must have positive solid volume and inertia.')
        finally:
            if compound is not None:
                robot.Document.removeObject(compound.Name)
        geometry.append((link, volume, center, matrix))
        if not fixed:
            automatic_volume += volume

    remaining = target - reserved
    if automatic_volume:
        if remaining <= 0:
            raise ValueError('Custom Weight must exceed the sum of the manually assigned link masses.')
        density = remaining / automatic_volume  # kg/mm³
    elif isclose(reserved, target, rel_tol=1e-10):
        density = 0.0
    else:
        raise ValueError('All link masses are manual and their sum differs from Custom Weight.')

    for link, volume, center, matrix in geometry:
        if not link.CalculateInertiaBasedOnMass:
            link.clearExpression('Mass')
            link.Mass = density * volume
        set_link_inertia(link, center, matrix, volume)
    robot.CalculatedDensity = fc.Units.Quantity(density * 1e9, 'kg/m^3')
    update_robot_mass(robot)
