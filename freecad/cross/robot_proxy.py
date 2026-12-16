"""Proxy for Cross::Robot FreeCAD objects

A robot is a combination of Cross::Link and Cross::Joint objects that can be
exported as URDF file.

"""

from __future__ import annotations

from math import radians
import os
import re
import shutil
from typing import ForwardRef, List, Optional, Union, cast
import xml.etree.ElementTree as et
from copy import deepcopy

import FreeCAD as fc
from PySide.QtWidgets import QFileDialog  # FreeCAD's PySide
from PySide.QtWidgets import QInputDialog
from PySide.QtWidgets import QMenu
from PySide.QtWidgets import QMessageBox
from PySide import QtCore, QtGui
from freecad.cross.freecadgui_utils import ask_confirmation, get_progress_bar # FreeCAD's PySide
from .gazebo_motion import motion_systems
from . import gazebo_extras
from .mass_properties import apply_custom_weight
from . import wb_globals

from .freecad_utils import ProxyBase, get_first_not_assembly, get_local_path_in_external_assembly, getFreeCADversion, is_assembly_from_assembly_wb, is_body, is_box, is_cylinder, is_grounded_join_from_assembly_wb, is_join_from_assembly_wb, is_lcs, is_link_to_assembly_from_assembly_wb, is_mesh, is_part, is_part_feature, is_sphere, parse_freecad_path, quantity_as
from .freecad_utils import add_property
from .freecad_utils import error
from .freecad_utils import get_properties_of_category
from .freecad_utils import get_valid_property_name
from .freecad_utils import has_type
from .freecad_utils import is_origin
from .freecad_utils import label_or
from .freecad_utils import warn
from .freecad_utils import is_link as is_fc_link
from .freecad_utils import get_first_not_assembly
from .gui_utils import tr
from .ui.file_overwrite_confirmation_dialog import FileOverwriteConfirmationDialog
from .urdf_utils import xml_comment_element
from .utils import get_valid_filename, replace_substring_in_keys
from .utils import grouper
from .utils import save_xml
from .utils import save_yaml
from .utils import save_file
from .utils import warn_unsupported
from .wb_utils import DYNAMIC_WORLD_GENERATOR_REPO_PATH, DYNAMIC_WORLD_GENERATOR_WORLDS_GAZEBO_PATH, ICON_PATH, get_chain, get_comulative_assemblies_placement, get_first_lcs_or_link, get_last_link_to_assembly, is_link
from .wb_utils import RESOURCES_PATH, export_templates
from .wb_utils import get_attached_collision_objects
from .wb_utils import get_chain_from_to
from .wb_utils import get_chains
from .wb_utils import get_joints
from .wb_utils import get_links
from .wb_utils import get_controllers
from .wb_utils import get_broadcasters
from .wb_utils import get_valid_urdf_name
from .wb_utils import get_vacuum_grippers
from .wb_utils import is_joint
from .wb_utils import is_robot
from .wb_utils import is_controller
from .wb_utils import is_broadcaster
from .wb_utils import is_controllers_template_for_param_mapping
from .wb_utils import joint_quantities_from_si_units
from .wb_utils import ros_name
from .wb_utils import get_urdf_path
from .wb_utils import git_init_submodules
from xml.dom.minidom import parseString
from pathlib import Path
from .joint_proxy import make_robot_joint_filled, make_robot_joints_filled
from .link_proxy import make_robot_link_filled, make_robot_links_filled
from . import wb_constants
from .wb_utils import get_xacro_wrapper_file_name
from .wb_utils import get_sensors_file_name
from .wb_utils import get_controllers_config_file_name
from .sdf.sdf_parser.sdf_tree import sdf_dict_to_xml

# Stubs and type hints.
from .attached_collision_object import AttachedCollisionObject as CrossAttachedCollisionObject  # A Cross::AttachedCollisionObject, i.e. a DocumentObject with Proxy "Joint". # noqa: E501
from .joint import Joint as CrossJoint  # A Cross::Joint, i.e. a DocumentObject with Proxy "Joint". # noqa: E501
from .link import Link as CrossLink  # A Cross::Link, i.e. a DocumentObject with Proxy "Link". # noqa: E501
from .robot import Robot as CrossRobot  # A Cross::Robot, i.e. a DocumentObject with Proxy "Robot". # noqa: E501
from .controller import Controller as CrossController  # A Cross::Controller, i.e. a DocumentObject with Proxy "Controller". # noqa: E501
BasicElement = Union[CrossJoint, CrossLink]
DO = fc.DocumentObject
DOList = List[DO]
VPDO = ForwardRef('FreeCADGui.ViewProviderDocumentObject')  # Don't want to import FreeCADGui here. # noqa: E501
AppLink = DO  # TypeId == 'App::Link'.


def _add_joint_variable(
        robot: CrossRobot,
        joint: CrossJoint,
        category: str,
) -> str:
    """Add a property for the actuator value to `robot` and return its name.

    Add a property starting with "joint.Label" to represent the actuation
    value of a joint. Supported types are 'prismatic', 'revolute', and
    'continuous'. There is no actuation value for mimicking joints.

    """
    if not is_joint(joint):
        warn(
            f'Wrong object type. {joint.Name} ({joint.Label})'
            ' is not a Cross::Joint',
        )
        return ''
    if joint.Mimic:
        # No actuator for mimic joints.
        return ''
    if joint.Type == 'prismatic':
        unit = 'mm'
    elif joint.Type in ['revolute', 'continuous']:
        unit = 'deg'
    else:
        # Non-simple joints not supported yet.
        return ''
    rname = ros_name(joint)
    # e.g. name_candidate = "q0_deg" or "q0".
    name_candidate = f'{rname}{f"_{unit}" if unit else ""}'
    var_name = get_valid_property_name(name_candidate)
    # e.g. help_txt = "q0 in deg" or "q0".
    label = joint.Label
    id_ = rname if rname == label else f'{rname} ({label})'
    help_txt = f'{id_}{f" in {unit}" if unit else ""}'
    if joint.Type in ['prismatic', 'revolute']:
        prop_type = 'App::PropertyFloatConstraint'
    else:
        prop_type = 'App::PropertyFloat'

    # recreate prop in case of type was changed
    prop = getattr(robot, var_name, False)
    if prop is not False:
        robot.removeProperty(var_name)

    _, used_var_name = add_property(
        robot,
        prop_type,
        var_name,
        category,
        help_txt,
    )

    try:
        # try to set old value in case of type was changed
        setattr(robot, used_var_name, prop)
    except:
        pass
    
    if joint.Type in ['prismatic', 'revolute']:
        # Set the default value to the current value to set min/max.
        value = robot.getPropertyByName(used_var_name)
        if (joint.LowerLimit == 0.0) and (joint.UpperLimit == 0.0):
            # Properties are not set.
            min_, max_ = -1e999, 1e999
        else:
            min_, max_ = joint.LowerLimit, joint.UpperLimit
            if value > max_:
                warn('Joint (' + var_name + ') value can not be more Upper limit. Value set as Upper limit.')
                value = max_
            if value < min_:
                warn('Joint (' + var_name + ') value can not be less Lower limit. Value set as Lower limit.')
                value = min_
            if max_ < min_:
                error('Joint (' + var_name + ') Upper limit can not be less LowerLimit limit')
        # Deactivate callback on change.
        robot.setPropertyStatus(used_var_name, ['NoRecompute'])
        setattr(robot, used_var_name, (value, min_, max_, 1.0))
        robot.setPropertyStatus(used_var_name, [])
    value: Optional[float] = None
    if joint.Type == 'prismatic':
        value = robot.getPropertyByName(used_var_name) * 0.001
    elif joint.Type in ['revolute', 'continuous']:
        value = radians(robot.getPropertyByName(used_var_name))
    if ((value is not None)
            and (joint.Position != value)
            and (not joint.Mimic)):
        # Avoid recursive recompute.
        joint.Position = value
    return used_var_name


def _dispatch_to_joint_view_objects(
        robot: CrossRobot,
        prop: str,
        joint_prop: str,
) -> None:
    """Dispatch a property to the view objects of the joints of `robot`."""
    if not is_robot(robot):
        return
    if (not hasattr(robot, 'Proxy')) or (not robot.Proxy.is_execute_ready()):
        return
    prop_value = getattr(robot.ViewObject, prop)
    for joint in get_joints(robot.Group):
        if hasattr(joint.ViewObject, 'Proxy') and (joint.ViewObject.Proxy is not None):
            joint.ViewObject.Proxy.update_prop(joint_prop, prop_value)


def _dispatch_to_link_view_objects(
        robot: CrossRobot,
        prop: str,
        link_prop: str,
) -> None:
    if not is_robot(robot):
        return
    if (not hasattr(robot, 'Proxy')) or (not robot.Proxy.is_execute_ready()):
        return
    prop_value = getattr(robot.ViewObject, prop)
    for link in robot.Proxy.get_links():
        if hasattr(link.ViewObject, 'Proxy') and (link.ViewObject.Proxy is not None):
            link.ViewObject.Proxy.update_prop(link_prop, prop_value)


class RobotProxy(ProxyBase):
    """The proxy for CROSS::Robot objects."""

    # The member is often used in workbenches, particularly in the Draft
    # workbench, to identify the object type.
    Type = 'Cross::Robot'

    # Name of the category (or group) for the joint values, which are saved as
    # properties of `self.robot`.
    _category_of_joint_values = 'JointValues'

    def __init__(self, obj: CrossRobot):
        # Implementation note: 'Group' is not required because
        # DocumentObjectGroupPython.
        super().__init__(
            'robot', [
                'CreatedObjects',
                'ExportTo',
                'ROSWorkspace',
                'CustomFolder',
                'PackageName',
                'MaterialCardName',
                'MaterialCardPath',
                'MaterialDensity',
                'RobotType',
                'GenerateCodeForRosVersion',
                'BuildType',
                '_Type',
                'Mass',
            ],
        )

        if obj.Proxy is not self:
            obj.Proxy = self
        self.robot = obj

        # List of objects created for the robot.
        # Used for example by `robot_from_urdf` to keep track of imported
        # meshes.
        # This class doesn't add any object to this list itself.
        # TODO: remove `_created_objects` and use `robot.CreatedObjects` instead.
        self._created_objects: DOList = []

        # Map of CROSS joints to joint variable names.
        # Only for actuated non-mimicking joints.
        self._joint_variables: dict[CrossJoint, str] = {}

        # Map of ROS names to joint variable names.
        # Used to restore the joint variables from the dumped state because
        # DocumentObject instances cannot be saved.
        # Defined in onDocumentRestored().
        # TODO: Maybe save as two lists (App::PropertyLinkListGlobal and App::PropertyStringList).
        self._joint_variables_ros_map: dict[str, str]

        # Save the children to speed-up get_links() and get_joints().
        self._attached_collision_objects: Optional[list[CrossAttachedCollisionObject]] = None
        self._links: Optional[list[CrossLink]] = None
        self._joints: Optional[list[CrossJoint]] = None
        self._joints_old: Optional[list[CrossJoint]] = []

        self._controllers: Optional[list[CrossController]] = None
        self._broadcasters: Optional[list[CrossController]] = None

        # When True, `onChanged` does not run the expensive `execute()` on
        # every `Group` change. Used during bulk creation (e.g. URDF import)
        # to avoid the O(N^2) behavior of recomputing all joints/poses after
        # each single object addition. The caller must run `execute()` once
        # after all objects have been added.
        self._suppress_execute: bool = False

        self._initializing_properties = True
        try:
            self._init_properties(obj)
        finally:
            self._initializing_properties = False

    @property
    def created_objects(self) -> DOList:
        """List of objects created for the robot."""
        return self._created_objects

    @property
    def joint_variables(self) -> dict[CrossJoint, str]:
        """Map of CROSS joints to joint variable names."""
        return self._joint_variables

    def _init_properties(self, obj: CrossRobot):
        add_property(
            obj, 'App::PropertyString', '_Type', 'Internal',
            'The type of object',
        )
        obj.setPropertyStatus('_Type', ['Hidden', 'ReadOnly'])
        obj._Type = self.Type

        # store created objects to PropertyLinkListGlobal leads to error - 'Object can only be in a single Group'
        # looks like PropertyLinkListGlobal perceived as the group and brokes other object`s group
        # used PropertyLinkListHidden instead
        add_property(
            obj, 'App::PropertyLinkListHidden', 'CreatedObjects', 'Internal',
            'Objects created for the robot',
        )

        add_property(
            obj, 'App::PropertyQuantity', 'Mass', 'Inertial Parameters',
            'Mass of the link',
        )
        obj.Mass = fc.Units.Mass

        add_property(
            obj, 'App::PropertyQuantity', 'CustomWeight', 'Inertial Parameters',
            'Measured total robot mass. Zero uses materials. A positive mass is shared by '
            'solid volume after subtracting manually assigned link masses.',
        )
        add_property(
            obj, 'App::PropertyQuantity', 'CalculatedDensity', 'Inertial Parameters',
            'Effective density of the volume-weighted links at the last calculation.',
        )
        # FreeCAD serializes dynamic PropertyQuantity values without their units.
        obj.CustomWeight = fc.Units.Mass
        obj.CalculatedDensity = fc.Units.Unit('kg/m^3')
        obj.setPropertyStatus('CalculatedDensity', ['ReadOnly'])

        add_property(
            obj, 'App::PropertyPlacement', 'CenterOfMassGlobalCoords', 'Inertial Parameters',
            'Center of mass of the link, with orientation determining the principal axes of inertia \
                        in global coordinates.',
        )

        # Managed in self.reset_group().
        obj.setPropertyStatus('Group', 'ReadOnly')

        self._init_export_properties(obj)
        self._init_gazebo_properties(obj)

        add_property(
                obj,
                'App::PropertyString',
                'MaterialCardName',
                'Material',
                (
                    'Default material of robot. Used to calculate mass and inertia'
                    ' if link has not its own material. Use "Set material" tool to'
                    ' change'
                ),
        )
        obj.setPropertyStatus('MaterialCardName', ['ReadOnly'])
        add_property(
            obj, 'App::PropertyPath', 'MaterialCardPath', 'Material',
            'Default material of robot. Used to calculate mass and inertia',
        )
        obj.setPropertyStatus('MaterialCardPath', ['Hidden', 'ReadOnly'])
        add_property(
                obj,
                'App::PropertyString',
                'MaterialDensity',
                'Material',
                (
                    'Default density of the robot. Used to calculate mass and'
                    ' inertia of the links that have no own material. When no'
                    ' material card is set, this density is used directly.'
                    ' Otherwise it may be outdated if you updated the material'
                    ' density outside RobotCAD workbench: the actual density is'
                    ' taken from the material (material editor) at the mass'
                    ' calculation moment.'
                ),
        )
        obj.setPropertyStatus('MaterialDensity', ['ReadOnly'])

        add_property(
            obj, 'App::PropertyEnumeration', 'RobotType', 'Robot',
            # this description will be persisted for old projects (saved in project) and will be updated only for new created Robot.
            'Used by extended code generator. Sverk is available only for ROS2 Jazzy and upper.', 
        )
        obj.RobotType=["nonspecific","multicopter","multicopter_sverk"]

        add_property(
            obj, 'App::PropertyEnumeration', 'GenerateCodeForRosVersion', 'Robot',
            'Generate code for choosed ROS version.',
        )
        obj.GenerateCodeForRosVersion=["lyrical", "jazzy", "iron"]

        add_property(
            obj, 'App::PropertyEnumeration', 'BuildType', 'Export',
            'ROS 2 package build type (ament_cmake or ament_python).',
        )
        obj.BuildType = ['ament_cmake', 'ament_python']
        
        # Initialize RobotType enum based on GenerateCodeForRosVersion
        self._update_robot_type_enum(obj)

        add_property(
            obj, 'App::PropertyStringList', 'ExplodeViewStates', 'Internal',
            'Saved explode view states. Each state is a JSON string with sorted link names and their MountedPlacement.Base positions.',
        )
        obj.setPropertyStatus('ExplodeViewStates', ['Hidden'])


        # The `Placement` is not used directly by the robot but it is used to
        # transform the pose of its links.
        add_property(
            obj, 'App::PropertyPlacement', 'Placement',
            'Base', 'Placement',
        )

    @staticmethod
    def _default_package_name(name: str) -> str:
        name = re.sub(r'[^a-z0-9_]+', '_', name.lower()).strip('_')
        if not name:
            return 'robot'
        return name if name[0].isalpha() else f'robot_{name}'

    def _init_export_properties(self, obj: CrossRobot) -> None:
        migrate = 'ExportTo' not in obj.PropertiesList and 'OutputPath' in obj.PropertiesList
        add_property(
            obj, 'App::PropertyEnumeration', 'ExportTo', 'Export',
            'Export to a ROS workspace or directly into a custom folder.',
            ['Workspace', 'Custom Folder'],
        )
        add_property(
            obj, 'App::PropertyPath', 'ROSWorkspace', 'Export',
            'Root of this robot’s ROS workspace. Exports go into src/<package name>.',
        )
        add_property(
            obj, 'App::PropertyPath', 'CustomFolder', 'Export',
            'Folder to write the package files directly into.',
        )
        add_property(
            obj, 'App::PropertyString', 'PackageName', 'Export',
            'ROS package name. Clear it to use the current robot name.',
            self._default_package_name(ros_name(obj)),
        )
        if migrate:
            workspace = wb_globals.g_ros_workspace.expanduser()
            if workspace != Path():
                obj.ROSWorkspace = str(workspace.absolute())
            old_path = Path(obj.OutputPath).expanduser()
            if old_path != Path():
                old_name = old_path.name
                obj.PackageName = self._default_package_name(old_name)
                if old_path.is_absolute() or old_path != Path(obj.PackageName):
                    obj.ExportTo = 'Custom Folder'
                    if not old_path.is_absolute() and workspace != Path():
                        old_path = workspace.absolute() / 'src' / old_path
                    obj.CustomFolder = str(old_path)
        if 'OutputPath' in obj.PropertiesList:
            obj.setPropertyStatus('OutputPath', ['Hidden', 'ReadOnly'])
        self._update_export_editor_modes(obj)

    @staticmethod
    def _update_export_editor_modes(obj: CrossRobot) -> None:
        workspace_mode = obj.ExportTo == 'Workspace'
        obj.setEditorMode('ROSWorkspace', 0 if workspace_mode else 1)
        obj.setEditorMode('CustomFolder', 1 if workspace_mode else 0)

    def _init_gazebo_properties(self, obj: CrossRobot) -> None:
        add_property(
            obj, 'App::PropertyEnumeration', 'GazeboWorld', 'Gazebo',
            'Default world to launch in Gazebo.',
            ['empty.sdf', 'cars_and_trees.sdf', 'Custom'],
        )
        add_property(
            obj, 'App::PropertyFile', 'CustomWorldFile', 'Gazebo',
            'Path to a custom .sdf/.world file (used when GazeboWorld is Custom).',
            '',
        )
        add_property(
            obj, 'App::PropertyPath', 'CustomWorldMeshesDir', 'Gazebo',
            'Optional folder of meshes/models used by the custom world (copied into worlds/meshes on export).',
            '',
        )
        add_property(
            obj, 'App::PropertyBool', 'GazeboHeadless', 'Gazebo',
            'Launch Gazebo in headless mode by default (no 3D GUI).',
            False,
        )
        add_property(
            obj, 'App::PropertyFloat', 'GazeboPhysicsRate', 'Gazebo',
            'Gazebo physics update rate in Hz (e.g. 250.0 or 125.0).',
            250.0,
        )
        add_property(
            obj, 'App::PropertyFloat', 'GazeboRealTimeFactor', 'Gazebo',
            'Gazebo target real-time factor (1.0 = real-time).',
            1.0,
        )
        add_property(
            obj, 'App::PropertyBool', 'GenerateDemoScript', 'Gazebo',
            'Generate scripts/demo_joints.py to cycle through all actuated joints automatically.',
            True,
        )
        add_property(
            obj, 'App::PropertyFloat', 'SpawnX', 'Gazebo',
            'Default X spawn coordinate in Gazebo.',
            0.0,
        )
        add_property(
            obj, 'App::PropertyFloat', 'SpawnY', 'Gazebo',
            'Default Y spawn coordinate in Gazebo.',
            0.0,
        )
        add_property(
            obj, 'App::PropertyFloat', 'SpawnZ', 'Gazebo',
            'Default Z spawn coordinate in Gazebo.',
            0.15,
        )
        if 'SpawnYaw' in obj.PropertiesList and obj.getTypeIdOfProperty('SpawnYaw') != 'App::PropertyAngle':
            old_yaw_rad = float(getattr(obj, 'SpawnYaw', 0.0) or 0.0)
            obj.removeProperty('SpawnYaw')
        else:
            old_yaw_rad = None
        add_property(
            obj, 'App::PropertyAngle', 'SpawnYaw', 'Gazebo',
            'Default Yaw spawn orientation in Gazebo (degrees by default; supports deg/rad units).',
            0.0,
        )
        if old_yaw_rad is not None:
            obj.SpawnYaw = f'{old_yaw_rad} rad'
        add_property(
            obj, 'App::PropertyBool', 'UseRviz', 'Gazebo',
            'Launch RViz alongside Gazebo by default.',
            True,
        )
        add_property(
            obj, 'App::PropertyEnumeration', 'RvizFixedFrame', 'Gazebo',
            'Default Fixed Frame in RViz (odom, map, base_footprint, or base_link).',
            ['odom', 'map', 'base_footprint', 'base_link'],
        )
        add_property(
            obj, 'App::PropertyBool', 'AddBaseFootprint', 'Gazebo',
            'Add base_footprint at the bottom of the modeled robot in its zero-joint pose.',
            True,
        )
        add_property(
            obj, 'App::PropertyFloat', 'SensorUpdateRateScale', 'Gazebo',
            'Scale factor applied to all sensor update_rate values (e.g. 0.5 halves sensor FPS).',
            1.0,
        )
        add_property(
            obj, 'App::PropertyStringList', 'MergedScanLidars', 'Gazebo',
            'Lidar topics included in /scan. Right-click the robot and choose Configure Merged Scan Topics.',
            ['*'],
        )
        add_property(
            obj, 'App::PropertyBool', 'EnableSensorsVisualize', 'Gazebo',
            'Enable <visualize>true</visualize> on Gazebo sensors.',
            False,
        )
        add_property(
            obj, 'App::PropertyBool', 'EnableGazeboImu', 'Gazebo',
            'Inject Gazebo IMU sensor plugin when imu_link or imu_sensor_broadcaster exists.',
            True,
        )
        add_property(
            obj, 'App::PropertyBool', 'ExportNav2Slam', 'Gazebo',
            'Export Nav2, SLAM Toolbox, and EKF config/launch files.',
            True,
        )
        add_property(
            obj, 'App::PropertyBool', 'ExportControlScripts', 'Gazebo',
            'Export demo_joints.py, ekf_fusion_node.py, and adrc_controller.py scripts.',
            True,
        )
        add_property(
            obj, 'App::PropertyBool', 'AutoStartEkf', 'Gazebo',
            'Automatically run ekf_fusion_node.py in gazebo.launch.py to fuse /wheel/odom + /imu into drift-corrected /odom and /tf.',
            True,
        )
        add_property(
            obj, 'App::PropertyStringList', 'GazeboGuiPlugins', 'Gazebo',
            'Gazebo GUI plugins to include in exported world SDF (right-click Robot -> Configure Gazebo & RViz Panels).',
            list(gazebo_extras.DEFAULT_GAZEBO_GUI_PLUGINS),
        )
        add_property(
            obj, 'App::PropertyStringList', 'RvizPanels', 'Gazebo',
            'RViz panels and core displays to include (right-click Robot -> Configure Gazebo & RViz Panels).',
            list(gazebo_extras.DEFAULT_RVIZ_ITEMS),
        )

    def _resolve_gazebo_export_args(self) -> tuple[str, str, str]:
        world_choice = getattr(self.robot, 'GazeboWorld', 'empty.sdf')
        custom_world = str(getattr(self.robot, 'CustomWorldFile', '') or '').strip()
        if world_choice == 'Custom' and custom_world and Path(custom_world).is_file():
            world_file = Path(custom_world).name
        else:
            world_file = world_choice if world_choice != 'Custom' else 'empty.sdf'
        headless = 'true' if getattr(self.robot, 'GazeboHeadless', False) else 'false'
        demo_enabled = bool(getattr(self.robot, 'GenerateDemoScript', True)) or bool(getattr(self.robot, 'ExportControlScripts', True))
        demo_install_cmake = (
            '\ninstall(PROGRAMS\n  scripts/demo_joints.py\n  scripts/ekf_fusion_node.py\n  scripts/adrc_controller.py\n  DESTINATION lib/${PROJECT_NAME}\n)\n'
            if demo_enabled else ''
        )
        return world_file, headless, demo_install_cmake

    def _finalize_gazebo_world_and_demo(
        self,
        description_package_path: Path,
        package_name: str,
        world_file: str,
        motion_bridges: list[str],
        joints: list,
        odom_base_frame: str,
    ) -> None:
        worlds_dir = description_package_path / 'worlds'
        worlds_dir.mkdir(parents=True, exist_ok=True)

        world_choice = getattr(self.robot, 'GazeboWorld', 'empty.sdf')
        custom_world = str(getattr(self.robot, 'CustomWorldFile', '') or '').strip()
        if world_choice == 'Custom' and custom_world and Path(custom_world).is_file():
            shutil.copy2(custom_world, worlds_dir / Path(custom_world).name)

        custom_meshes = str(getattr(self.robot, 'CustomWorldMeshesDir', '') or '').strip()
        if custom_meshes and Path(custom_meshes).is_dir():
            shutil.copytree(custom_meshes, worlds_dir / 'meshes', dirs_exist_ok=True)

        target_world = worlds_dir / world_file
        rate = float(getattr(self.robot, 'GazeboPhysicsRate', 250.0) or 0.0)
        rtf = float(getattr(self.robot, 'GazeboRealTimeFactor', 1.0) or 0.0)
        if target_world.is_file() and (rate > 0 or rtf > 0):
            try:
                tree = et.parse(target_world)
                root = tree.getroot()
                phys = root.find('.//physics')
                if phys is not None:
                    if rate > 0:
                        step_el = phys.find('max_step_size')
                        if step_el is None:
                            step_el = et.SubElement(phys, 'max_step_size')
                        step_el.text = f'{1.0 / rate:.6g}'
                        rate_el = phys.find('real_time_update_rate')
                        if rate_el is None:
                            rate_el = et.SubElement(phys, 'real_time_update_rate')
                        rate_el.text = f'{rate:.6g}'
                    if rtf > 0:
                        rtf_el = phys.find('real_time_factor')
                        if rtf_el is None:
                            rtf_el = et.SubElement(phys, 'real_time_factor')
                        rtf_el.text = f'{rtf:.6g}'
                    tree.write(target_world, encoding='utf-8', xml_declaration=True)
            except Exception as e:  # noqa: BLE001
                warn(f'Could not update physics rate in {target_world}: {e}')

        if getattr(self.robot, 'GenerateDemoScript', True) or getattr(self.robot, 'ExportControlScripts', True):
            gazebo_extras.export_control_scripts(
                description_package_path,
                motion_bridges,
                joints,
                lambda j: get_valid_urdf_name(ros_name(j)),
            )

        selected_gz = list(getattr(self.robot, 'GazeboGuiPlugins', []) or [])
        if selected_gz and target_world.is_file():
            gazebo_extras.filter_world_gui_plugins(target_world, selected_gz)

        selected_rviz = list(getattr(self.robot, 'RvizPanels', []) or [])
        rviz_path = description_package_path / 'rviz' / 'robot_description.rviz'
        if selected_rviz and rviz_path.is_file():
            gazebo_extras.filter_rviz_config(rviz_path, selected_rviz)

        if getattr(self.robot, 'ExportNav2Slam', True):
            gazebo_extras.export_nav2_slam_files(
                description_package_path,
                package_name,
                get_valid_urdf_name(ros_name(self.robot)),
                str(getattr(self.robot, 'RvizFixedFrame', 'odom') or 'odom'),
                odom_base_frame=odom_base_frame,
            )

    @staticmethod
    def _write_demo_script(
        description_package_path: Path,
        motion_bridges: list[str],
        joints: list,
    ) -> None:
        joint_limits = {}
        for j in joints:
            jname = get_valid_urdf_name(ros_name(j))
            scale = 0.001 if j.Type == 'prismatic' else 3.141592653589793 / 180.0
            joint_limits[jname] = (j.LowerLimit * scale, j.UpperLimit * scale)

        joint_topics = []
        has_cmd_vel = any(b.startswith('/cmd_vel@') for b in motion_bridges)
        for b in motion_bridges:
            if '@std_msgs/msg/Float64]' in b:
                topic = b.split('@', 1)[0]
                parts = topic.strip('/').split('/')
                jname = parts[1] if len(parts) >= 2 else ''
                low, high = joint_limits.get(jname, (0.0, 0.5))
                if low == high:
                    low, high = 0.0, 0.5
                joint_topics.append((topic, low, high))

        script_path = description_package_path / 'scripts' / 'demo_joints.py'
        script_path.parent.mkdir(parents=True, exist_ok=True)
        script_code = f'''#!/usr/bin/env python3
"""Auto-generated demo script that cycles through all actuated joints."""

import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64


JOINT_TOPICS = {joint_topics!r}
HAS_CMD_VEL = {has_cmd_vel!r}


class DemoJointsNode(Node):
    def __init__(self):
        super().__init__('demo_joints')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10) if HAS_CMD_VEL else None
        self.joint_pubs = [
            (self.create_publisher(Float64, topic, 10), low, high, topic)
            for topic, low, high in JOINT_TOPICS
        ]

    def run_demo(self):
        self.get_logger().info('Starting joint demo...')
        for pub, low, high, topic in self.joint_pubs:
            for target in (high, low):
                self.get_logger().info(f'Moving {{topic}} -> {{target:.3f}}')
                msg = Float64()
                msg.data = float(target)
                pub.publish(msg)
                time.sleep(2.0)

        if self.cmd_vel_pub is not None:
            twist = Twist()
            self.get_logger().info('Driving forward...')
            twist.linear.x = 0.4
            self.cmd_vel_pub.publish(twist)
            time.sleep(2.0)

            self.get_logger().info('Turning...')
            twist.linear.x = 0.0
            twist.angular.z = 0.5
            self.cmd_vel_pub.publish(twist)
            time.sleep(2.0)

            self.get_logger().info('Stopping.')
            self.cmd_vel_pub.publish(Twist())


def main():
    rclpy.init()
    node = DemoJointsNode()
    try:
        time.sleep(1.0)
        node.run_demo()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
'''
        script_path.write_text(script_code, encoding='utf-8')
        script_path.chmod(0o755)

    def execute(self, obj: CrossRobot) -> None:
        self._cleanup_group()
        self.set_joint_enum()
        self.add_joint_variables()
        self.compute_poses()
        # self.reset_group()

    def set_batch_mode(self, batch: bool) -> None:
        """Enable or disable batch mode.

        In batch mode, `onChanged` does not run the expensive `execute()`
        after each `Group` change. This is used during bulk creation (e.g.
        URDF import) to avoid the O(N^2) behavior of recomputing all joints
        and poses after every single object addition. When disabling batch
        mode, `execute()` is run once to bring the robot up to date.

        """
        self._suppress_execute = batch
        if not batch:
            self.execute(self.robot)

    def onChanged(self, obj: CrossRobot, prop: str) -> None:
        # print(f'{obj.Name}.onChanged({prop})') # DEBUG
        if not self.is_execute_ready():
            return
        if prop in ['Group']:
            # Reset _links and _joints to provoke a recompute.
            self._links = None
            self._joints_old = self._joints
            self._joints = None
            self._controllers = None
            self._broadcasters = None
            if not self._suppress_execute:
                self.execute(obj)
        if prop == 'CustomWeight' and not self._initializing_properties:
            if obj.CustomWeight.Value:
                try:
                    apply_custom_weight(obj)
                except ValueError as exc:
                    warn(str(exc), False)
            else:
                obj.CalculatedDensity = '0 kg/m^3'
        if prop == 'ExportTo':
            self._update_export_editor_modes(obj)
        if prop == 'Placement':
            self.compute_poses()
        if prop == 'GenerateCodeForRosVersion':
            # Update RobotType enum based on GenerateCodeForRosVersion
            self._update_robot_type_enum(obj)

    def onDocumentRestored(self, obj):
        """Handle the object after a document restore.

        Required by FreeCAD.

        """
        # `self.__init__()` is not called on document restore, do it manually.
        self.__init__(obj)
        self._created_objects = obj.CreatedObjects
        # Rebuild self._joint_variables from the map {ros_name: joint_variable_name}.
        self._joint_variables = {
            self.get_joint(name): var
            for name, var in self._joint_variables_ros_map.items()
        }

    def dumps(self):
        if self.robot.CreatedObjects != self._created_objects:
            self.robot.CreatedObjects = self._created_objects
        # Map {ros_name: joint_variable_name}.
        var_map = {ros_name(joint): var for joint, var in self.joint_variables.items()}
        return self.Type, var_map

    def loads(self, state) -> None:
        if state:
            self.Type, self._joint_variables_ros_map = state

    def _reset_group(self) -> None:
        """Add FreeCAD links in CrossLinks for Real, Visual, and Collision."""
        if ((not self.is_execute_ready())
                or (not hasattr(self.robot.ViewObject, 'Proxy'))
                or (not self.robot.ViewObject.Proxy.is_execute_ready())):
            return

        links: list[CrossLink] = self.get_links()
        for link in links:
            link.Proxy.update_fc_links()

    def _cleanup_group(self) -> Optional[DO]:
        """Remove the objects not supported by CROSS::Robot.

        Actually removes only one object but recursion provoked by modifying
        `Group` will take care of removing the remaining unsupported objects.

        """
        allowed_types = [
                'Cross::Link',
                'Cross::Joint',
                'Cross::AttachedCollisionObject',
                'Cross::RgbCamera',
                'Cross::rgbd_camera',                
                'Cross::Lidar2d',
                'Cross::Ultrasound',
                'Cross::Controller',
                'Cross::Broadcaster',
        ]

        def is_allowed(o: DO) -> bool:
            for t in allowed_types:
                if has_type(o, t):
                    return True
            return False

        if not self.is_execute_ready():
            return None
        for o in self.robot.Group[::-1]:
            if is_allowed(o):
                # Supported.
                continue
            warn_unsupported(o, by='CROSS::Robot', gui=True)
            return self.robot.removeObject(o)
        return None

    def _is_exclusive_to_robot(self, obj: DO) -> bool:
        """Return True if `obj` was created for the Robot."""
        if not self.is_execute_ready():
            return False

        # Special case for Origin objects that are auto-generated by FreeCAD.
        if is_origin(obj):
            return self._is_exclusive_to_robot(obj.InList[0])

        show_objects: DOList = []
        for link in self.get_links():
            if not link.Proxy.is_execute_ready():
                continue
            for o in link.Group:
                show_objects.append(o)
        robot_objects = (
            self.get_links()
            + self.get_joints()
            + self.created_objects
            + show_objects
        )
        return (obj in robot_objects) and len(set(obj.InList) - set(robot_objects)) == 0

    def delete_created_objects(self) -> None:
        """Delete all objects created for the Robot object.

        Objects that are used somewhere else should not be deleted but they are
        removed from `created_objects`.

        Calling this method may create broken links in FreeCAD links added for
        the Real, Visual, and Collision objects. Setting Robot.ViewObject.ShowReal
        and similars to False fixes the issue (deletes the objects) and should
        ideally be done before calling this method.

        This methods does not use any FreeCAD transaction.

        """
        for obj in self.created_objects[::-1]:
            try:
                name = obj.Name
            except RuntimeError:
                # Already deleted.
                continue
            if (
                self._is_exclusive_to_robot(obj)
                and all([self._is_exclusive_to_robot(o) for o in obj.OutList])
            ):
                # Object without "external" parent in the dependency graph.
                # "External" means not in self.created_objects.
                self.robot.Document.removeObject(name)
        self.created_objects.clear()

    def clear_attached_collision_objects(self) -> None:
        """Remove all attached collision objects."""
        acos = self.get_attached_collision_objects()
        for aco in acos:
            aco.removeObjectsFromDocument()  # Remove children.
            self.robot.Document.removeObject(aco.Name)

    def _update_robot_type_enum(self, obj: CrossRobot) -> None:
        """Update RobotType enum based on GenerateCodeForRosVersion.
        
        multicopter_sverk is only available when GenerateCodeForRosVersion is 'jazzy' or upper.
        """
        if obj.GenerateCodeForRosVersion in ('lyrical', 'jazzy'):
            # Include multicopter_sverk for jazzy and upper
            robot_types = ["nonspecific", "multicopter", "multicopter_sverk"]
        else:
            # Exclude multicopter_sverk for other versions
            robot_types = ["nonspecific", "multicopter"]
            # If current value is multicopter_sverk, reset to nonspecific
            if obj.RobotType == "multicopter_sverk":
                obj.RobotType = "multicopter"
        
        # Update the enumeration
        obj.RobotType = robot_types

    def set_joint_enum(self) -> None:
        """Set the enum for Child and Parent of all joints."""
        if self._suppress_execute:
            # During batch creation (e.g. URDF import) the enums are set
            # explicitly by the caller and the full recompute is deferred to
            # `execute()`, which runs once when batch mode is disabled.
            return
        def get_possible_parent_links(joint: CrossJoint) -> list[str]:
            links: list[str] = []
            for link in self.get_links():
                link_name = ros_name(link)
                if ((joint.Parent in [link_name])
                    or (
                        hasattr(link, 'Proxy')
                        and link.Proxy.is_execute_ready()
                        and (joint.Child not in [link_name])
                    )):
                    links.append(link_name)
            return links

        def get_possible_child_links(joint: CrossJoint) -> list[str]:
            links: list[str] = []
            for link in self.get_links():
                link_name = ros_name(link)
                if ((joint.Child in [link_name])
                    or (
                        hasattr(link, 'Proxy')
                        and link.Proxy.is_execute_ready()
                        and link.Proxy.may_be_base_link()
                        and (not link.Proxy.is_in_chain_to_joint(joint))
                        and (joint.Parent not in [link_name])
                    )):
                    links.append(link_name)
            return links

        joints_old = self.get_joints_old()
        if joints_old is None:
            joints_old = []

        # sym_diff_joints = set(self.get_joints()).symmetric_difference(set(joints_old)) # only new joints
        joints_all = set(self.get_joints())
        for joint in joints_all:
            # We add the empty string to show that the child or parent
            # was not set yet.
            parent_links: list[str] = ['']
            parent_links += get_possible_parent_links(joint)
            child_links: list[str] = ['']
            child_links += get_possible_child_links(joint)
            # Implementation note: setting to a list sets the enumeration.
            if joint.getEnumerationsOfProperty('Parent') != parent_links:

                # backward compatability with label2 Parent name
                if joint.Parent not in parent_links:
                    joint.ParentOldTmp = ros_name(self.get_link(joint.Parent))

                # Avoid recursive recompute.
                # Doesn't change the value if in the new enum.
                joint.Parent = parent_links

                # backward compatability with label2 Child name
                if joint.ParentOldTmp != '':
                    try:
                        joint.Parent = joint.ParentOldTmp
                        joint.ParentOldTmp = ''
                    except ValueError:
                        pass
            if joint.getEnumerationsOfProperty('Child') != child_links:

                # backward compatability with label2 Child name
                if joint.Child not in child_links and len(child_links) > 1: # len 1 is empty value - '', Child is empty if Parent not set yet
                    joint.ChildOldTmp = ros_name(self.get_link(joint.Child))

                # Avoid recursive recompute.
                # Doesn't change the value if in the new enum.
                joint.Child = child_links

                # backward compatability with label2 Child name
                if joint.ChildOldTmp != '':
                    try:
                        joint.Child = joint.ChildOldTmp
                        joint.ChildOldTmp = ''
                    except ValueError:
                        pass

    def get_joint_values(
            self,
    ) -> dict[CrossJoint, fc.Units.Quantity]:
        """Get the joint values."""
        source_units = {
                'Length': 'mm',
                'Angle': 'deg',
        }
        joint_values: dict[CrossJoint, fc.Units.Quantity] = {}
        for joint, var_name in self.joint_variables.items():
            unit_type = joint.Proxy.get_unit_type()
            quantity = fc.Units.Quantity(f'{getattr(self.robot, var_name)} {source_units[unit_type]}')
            joint_values[joint] = quantity
        return joint_values

    def set_joint_values(
            self,
            joint_values: dict[CrossJoint, float | fc.Units.Quantity],
    ) -> None:
        """Set the joint values from values in meters and radians.

        Set the joint values of the robot from values in meters and radians or
        from FreeCAD's `Quantity` objects.

        """
        joint_quantities = joint_quantities_from_si_units(joint_values)
        for joint, quantity in joint_quantities.items():
            if not (var_name := self.joint_variables.get(joint, '')):
                raise RuntimeError(f'No variable for joint {joint.Name} ({joint.Label})')
            self.update_prop(var_name, quantity.Value)

    def add_joint_variables(self) -> None:
        """Add a property for each actuated joint."""
        if not self.is_execute_ready():
            return
        self._joint_variables.clear()
        # Get all old variables.
        old_vars: set[str] = set(
            get_properties_of_category(
                self.robot,
                self._category_of_joint_values,
            ),
        )
        # Add a variable for each actuated (supported) joint.
        for joint in self.get_joints():
            var = _add_joint_variable(
                self.robot,
                joint,
                self._category_of_joint_values,
            )
            if var:
                self._joint_variables[joint] = var
        # Remove obsoleted variables.
        for p in old_vars - set(self._joint_variables.values()):
            self.robot.removeProperty(p)
        return

    def compute_poses(self) -> None:
        """Set `Placement` of CROSS objects.

        Compute and set the pose of all joints, links, attached collision
        objects, and sensors in the same frame as the robot.

        """
        joint_cache: dict[CrossJoint, fc.Placement] = {}
        for chain in self.get_chains():
            placement = self.robot.Placement  # A copy.
            for link, joint in grouper(chain, 2):
                if joint in joint_cache:
                    placement = joint_cache[joint]
                    # No need to update the link's placement because we support
                    # only tree structures.
                    continue
                if hasattr(link, 'MountedPlacement'):
                    new_link_placement = placement * link.MountedPlacement
                else:
                    # TODO: find out why `MountedPlacement` is not set.
                    new_link_placement = link.Placement
                if link.Placement != new_link_placement:
                    # Avoid recursive recompute.
                    link.Placement = new_link_placement
                if joint:
                    new_joint_placement = placement * joint.Origin
                    if joint.Placement != new_joint_placement:
                        # Avoid recursive recompute.
                        joint.Placement = new_joint_placement
                    # For next link.
                    placement = (
                        new_joint_placement
                        * joint.Proxy.get_actuation_placement()
                    )
                    joint_cache[joint] = placement
        for aco in self.get_attached_collision_objects():
            if not aco.Link:
                continue
            if aco.Placement != aco.Link.Placement:
                # Avoid recursive recompute.
                aco.Placement = aco.Link.Placement
        # Update sensors attached to links and joints.
        for elem in self.get_links() + self.get_joints():
            for sensor in elem.Proxy.get_sensors():
                if not hasattr(sensor, 'Placement'):
                    continue
                if sensor.Placement != elem.Placement:
                    # Avoid recursive recompute.
                    sensor.Placement = elem.Placement
        for o in self.robot.Group:
            if (not (has_type(o, 'Cross::RgbCamera')
                    or has_type(o, 'Cross::Lidar2d')
                    or has_type(o, 'Cross::Ultrasound'))):
                continue
            if not o.Link:
                continue
            if o.Placement != o.Link.Placement:
                # Avoid recursive recompute.
                o.Placement = o.Link.Placement

    def get_attached_collision_objects(self) -> list[CrossAttachedCollisionObject]:
        # TODO: as property.
        if self._attached_collision_objects is not None:
            return list(self._attached_collision_objects)  # A copy.
        if not self.is_execute_ready():
            return []
        self._attached_collision_objects = get_attached_collision_objects(
                self.robot.Group,
        )
        return list(self._attached_collision_objects)  # A copy.

    def get_links(self) -> list[CrossLink]:
        """Return the list of CROSS links in the order of creation."""
        # TODO: as property.
        if getattr(self, '_links', None) is not None:
            return list(self._links)  # A copy.
        if not self.is_execute_ready():
            return []
        self._links = get_links(self.robot.Group)
        return list(self._links)  # A copy.

    def get_joints(self) -> list[CrossJoint]:
        """Return the list of CROSS joints in the order of creation."""
        # TODO: as property.
        if self._joints is not None:
            # self._joints is updated in self.onChanged().
            return list(self._joints)  # A copy.
        if not self.is_execute_ready():
            return []
        self._joints = get_joints(self.robot.Group)
        return list(self._joints)  # A copy.

    def get_joints_old(self) -> list[CrossJoint]:
        """Return the list of CROSS old (before onChanged()) joints in the order of creation."""
        return self._joints_old

    def get_controllers(self) -> list[CrossController]:
        """Return the list of CROSS controllers in the order of creation."""
        # TODO: as property.
        if (self._controllers is not None):
            # self._controllers is updated in self.onChanged().
            return list(self._controllers)  # A copy.
        if not self.is_execute_ready():
            return []
        self._controllers = get_controllers(self.robot.Group)
        return list(self._controllers)  # A copy.


    def get_broadcasters(self) -> list[CrossController]:
        """Return the list of CROSS broadcasters in the order of creation."""
        # TODO: as property.
        if (self._broadcasters is not None):
            # self._broadcasters is updated in self.onChanged().
            return list(self._broadcasters)  # A copy.
        if not self.is_execute_ready():
            return []
        self._broadcasters = get_broadcasters(self.robot.Group)
        return list(self._broadcasters)  # A copy.


    def get_actuated_joints(self) -> list[CrossJoint]:
        """Return the list of CROSS actuated joints in the order of creation."""
        return [j for j in self.get_joints() if j.Type != 'fixed']

    def get_actuated_joints_to(self, to_link: str) -> list[CrossJoint]:
        """Return the list of actuated joints from the root link to `to_link`."""
        root_link = self.get_root_link()
        if not root_link:
            return []
        root_link_name = ros_name(root_link)
        return self.get_actuated_joints_from_to(root_link_name, to_link)

    def get_actuated_joints_from_to(
        self,
        from_link: str,
        to_link: str,
    ) -> list[CrossJoint]:
        """Return the list of actuated joints from `from_link` to `to_link`."""
        from_ = self.get_link(from_link)
        if not from_:
            return []
        to = self.get_link(to_link)
        if not to:
            return []
        chain = get_chain_from_to(self.robot, from_link, to_link)
        actuated_joints = self.get_actuated_joints()
        return [o for o in chain if o in actuated_joints]

    def get_link(self, name: str, label1_first:bool = True) -> Optional[CrossLink]:
        """Return the link with ROS name `name`.

        The ROS name is the object's description, or its label if the
        description is empty.

        """
        if not name:
            # Shortcut.
            return None
        for link in self.get_links():
            if ros_name(link, label1_first) == name:
                return link
        return None

    def get_joint(self, name: str) -> Optional[CrossJoint]:
        """Return the joint with ROS name `name`.

        The ROS name is the object's description, or its label if the
        description is empty.

        """
        if not name:
            # Shortcut.
            return None
        for joint in self.get_joints():
            if ros_name(joint) == name:
                return joint
        return None

    def get_base_footprint_offset(self) -> float:
        """Return the height of the URDF root over the modeled ground in meters."""
        lowest = None
        visited = set()
        for chain in self.get_chains():
            pose = fc.Placement()
            for link, joint in grouper(chain, 2):
                if link not in visited:
                    visited.add(link)
                    height = link.Proxy.minimum_geometry_z(pose)
                    if height is not None:
                        lowest = height if lowest is None else min(lowest, height)
                if joint:
                    pose = pose * joint.Origin
        return round(-lowest * 0.001, 9) if lowest is not None else 0.0

    def get_root_link(self) -> Optional[CrossLink]:
        """Return the root link of the robot."""
        chains = self.get_chains(check_kinematics=False)
        if chains is None:
            return None
        chains_most_longest_first = sorted(chains, key=len, reverse=True)
        if not chains_most_longest_first or not chains_most_longest_first[0]:
            return None
        return chains_most_longest_first[0][0]

    def get_chains(self, check_kinematics=False) -> list[list[BasicElement]]:
        """Return the list of chains.

        A chain starts at the root link, alternates links and joints, and ends
        at the last link of the chain.

        If the last element of a chain would be a joint, that chain is not
        considered.

        """
        if not self.is_execute_ready():
            return []
        if not is_robot(self.robot):
            warn(f'Internal error, {label_or(self.robot)} is not a CROSS::Robot', True)
            return []
        links = self.get_links()
        joints = self.get_joints()
        return get_chains(links, joints, check_kinematics)

    def get_links_fixed_with(self, link_name: str) -> list[CrossLink]:
        """Return the list of links fixed with the specified link.

        The order of the links can be considered as arbitrary.
        If not empty, the returned list contains the specified link itself.
        An empty list indicated an error (link not found).

        """
        if not self.is_execute_ready():
            return []
        link = self.get_link(link_name)
        if not link:
            return []
        chains = self.get_chains()
        out_links: set[CrossLink] = set([link])
        for chain in chains:
            if link not in chain:
                # Shortcut.
                continue
            subchain: list[CrossLink] = []
            # Iterate over joints.
            joints = cast(list[CrossJoint], chain[1::2])
            for joint in joints:
                # No need to check the parent- and child link validity because
                # the joint is part of a chain.
                parent = cast(CrossLink, self.get_link(joint.Parent))
                child = cast(CrossLink, self.get_link(joint.Child))
                if not subchain:
                    # Add the first link.
                    subchain.append(parent)
                if joint.Proxy.is_fixed():
                    subchain.append(child)
                    if (joint is chain[-2]):
                        # Last joint of the chain.
                        out_links.update(subchain)
                        # Next subchain.
                else:
                    if link in subchain:
                        out_links.update(subchain)
                        # Next subchain.
                        break
                    # Link not in subchain, wrong subchain, start a new one.
                    subchain.clear()
                # Next element in the chain.
            # Next chain.
        return list(out_links)

    def get_transform(self, from_link: str, to_link: str) -> Optional[fc.Placement]:
        """Return the current transform between two links.

        Return the current transform, i.e. with the current joint values,
        from link `from_link` to link `to_link`.

        """
        if not self.is_execute_ready():
            return None
        from_ = self.get_link(from_link)
        if not from_:
            return None
        to = self.get_link(to_link)
        if not to:
            return None
        if from_ is to:
            return fc.Placement()
        chains = self.get_chains()
        for chain in chains:
            if from_ not in chain:
                continue
            if to not in chain:
                continue
            # TODO(Gaël): simplify this with chain.index() or `wb_utils.get_chain_from_to()`.
            from_or_to_found = False
            first_transform = fc.Placement()
            second_transform = fc.Placement()
            for link, joint in grouper(chain, 2):
                if ((not ((link is from_) or (link is to)))
                        and (not from_or_to_found)):
                    continue
                if not from_or_to_found:
                    first_transform = link.Placement
                if (link is from_) and (not from_or_to_found):
                    second = to
                if (link is to) and (not from_or_to_found):
                    second = from_
                from_or_to_found = True
                if link is second:
                    first_to_second = first_transform.inverse() * second_transform
                    if second is to:
                        return first_to_second
                    else:
                        return first_to_second.inverse()
                child = self.get_link(joint.Child)
                if not child:
                    return None
                parent = self.get_link(joint.Parent)
                if not parent:
                    return None
                if (child is second) or (parent is second):
                    second_transform = (
                        joint.Placement
                        * joint.Proxy.get_actuation_placement()
                    )
        return None

    def get_export_destination(self) -> tuple[Path, str]:
        """Return the package directory and ROS package name."""
        robot = self.robot
        package_name = robot.PackageName.strip() or self._default_package_name(ros_name(robot))
        if not re.fullmatch(r'[a-z][a-z0-9_]*', package_name):
            raise ValueError(tr('Package Name must start with a lowercase letter and contain only lowercase letters, digits, and underscores.'))

        workspace = Path(robot.ROSWorkspace).expanduser()
        if robot.ExportTo == 'Workspace':
            if not workspace.is_absolute():
                raise ValueError(tr('Set ROS Workspace to the full path of a workspace in the robot’s Export properties.'))
            folder = workspace / 'src' / package_name
        else:
            folder = Path(robot.CustomFolder).expanduser()
            if not folder.is_absolute():
                # Older documents could store the destination relative to the workbench workspace.
                if (robot.CustomFolder != getattr(robot, 'OutputPath', None)
                        or folder == Path() or wb_globals.g_ros_workspace == Path()):
                    raise ValueError(tr('Set Custom Folder to the full path of an output folder in the robot’s Export properties.'))
                folder = wb_globals.g_ros_workspace.expanduser() / 'src' / folder

        folder = folder.resolve()
        if folder.exists() and not folder.is_dir():
            raise ValueError(tr(f'Export destination is not a directory: {folder}'))
        return folder, package_name

    def export_urdf(self, interactive: bool = False) -> Optional[et.Element]:
        """Export the robot as URDF, writing files."""
        if not self.is_execute_ready():
            return None

        while True:
            try:
                description_package_path, package_name = self.get_export_destination()
                has_files = (
                    interactive and fc.GuiUp and description_package_path.is_dir()
                    and next(description_package_path.iterdir(), None) is not None
                )
            except (OSError, ValueError, RuntimeError) as exc:
                warn(str(exc), interactive)
                return None
            if not has_files:
                break

            msg = QMessageBox()
            msg.setWindowTitle(tr('Export folder contains files'))
            msg.setIcon(QMessageBox.Question)
            msg.setText(tr(f"Export '{package_name}' to {description_package_path}?\n\n"
                           "Generated files may overwrite existing files."))
            overwrite_btn = msg.addButton(tr('Overwrite'), QMessageBox.AcceptRole)
            rename_btn = None
            if self.robot.ExportTo == 'Workspace':
                rename_btn = msg.addButton(tr('Rename package'), QMessageBox.ActionRole)
            cancel_btn = msg.addButton(tr('Cancel'), QMessageBox.RejectRole)
            msg.setDefaultButton(cancel_btn)
            msg.exec_()
            clicked = msg.clickedButton()
            if clicked == overwrite_btn:
                break
            if rename_btn is None or clicked != rename_btn:
                return None
            new_name, ok = QInputDialog.getText(
                None, tr('Rename package'), tr('Enter new ROS package name:'),
                text=package_name,
            )
            if not ok or not new_name.strip():
                return None
            self.robot.PackageName = self._default_package_name(new_name.strip())

        if self.robot.CustomWeight.Value:
            try:
                apply_custom_weight(self.robot)
            except ValueError as exc:
                warn(str(exc), interactive)
                return None

        build_type = getattr(self.robot, 'BuildType', 'ament_cmake')
        if build_type == 'ament_python':
            build_files = [
                'ament_python/package.xml',
                'ament_python/setup.py',
                'ament_python/setup.cfg',
                'ament_python/resource_marker',
                'ament_python/pkg_init.py',
            ]
        else:
            build_files = [
                'package.xml',
                'CMakeLists.txt',
            ]

        template_files = build_files + [
            'launch/description.launch.py',
            'launch/display.launch.py',
            'launch/gazebo.launch.py',
            'launch/scan_merger.launch.py',
            'rviz/robot_description.rviz',
            'urdf/xacro_wrapper_template.urdf.xacro',
            'urdf/sensors_template.urdf.xacro',
            'worlds/cars_and_trees.sdf',
            'worlds/empty.sdf',
        ]
        # TODO: warn if package name doesn't end with `_description`.
        xml = et.fromstring('<robot/>')
        xml.attrib['name'] = get_valid_urdf_name(self.robot.Label)
        xml.append(
            xml_comment_element(
            'Generated by RobotCAD, a ROS Workbench for FreeCAD ('
            'https://github.com/drfenixion/freecad.robotcad)',
            ),
        )

        links = self.get_links()
        joints = self.get_joints()
        progress_bar = None
        if fc.GuiUp:
            progress_bar = get_progress_bar(
                title=f'Exporting {package_name}...',
                min=0,
                max=max(len(links) + len(joints) + 1, 1),
            )
            QtCore.QCoreApplication.processEvents()

        step = 0
        try:
            for link in links:
                if not hasattr(link, 'Proxy'):
                    error(
                        f"Internal error with '{link.Label}', has no 'Proxy' attribute",
                        True,
                    )
                    return
                link_xml = link.Proxy.export_urdf(description_package_path, package_name)
                xml.append(link_xml)
                friction = getattr(link, 'GazeboFriction', -1.0)
                if friction >= 0:
                    surface = et.SubElement(xml, 'gazebo', reference=link_xml.get('name'))
                    for coefficient in ('mu1', 'mu2'):
                        et.SubElement(surface, coefficient).text = str(friction)
                step += 1
                if progress_bar is not None:
                    progress_bar.setValue(step)
                    QtCore.QCoreApplication.processEvents()

            for joint in joints:
                if not joint.Parent:
                    error(f"Joint '{joint.Label}' has no parent link", True)
                    continue
                if not joint.Child:
                    error(f"Joint '{joint.Label}' has no child link", True)
                    continue
                if hasattr(joint, 'Proxy') and joint.Proxy:
                    xml.append(joint.Proxy.export_urdf())
                else:
                    error(
                        f"Internal error with joint '{joint.Label}'"
                        ", has no 'Proxy' attribute", True,
                    )
                step += 1
                if progress_bar is not None:
                    progress_bar.setValue(step)
                    QtCore.QCoreApplication.processEvents()

            # Save the xml into a file.
            description_package_path.mkdir(parents=True, exist_ok=True)
            urdf_path = get_urdf_path(self.robot, description_package_path)
            urdf_file = urdf_path.name
            root_link=self.get_root_link()

            if root_link == None:
                error('Bad kinematics. Double root link or link not in joint ralationship or empty kinematic chain detected. Fix it and repeat.', True)
                return

            meshes_dir = (
                'meshes '
                if (description_package_path / 'meshes').is_dir()
                else ''
            )

            robot_name = get_valid_urdf_name(ros_name(self.robot))
            controllers_config_file_name = get_controllers_config_file_name(robot_name)
            xacro_wrapper_file = get_xacro_wrapper_file_name(robot_name)
            sensors_file = get_sensors_file_name(robot_name)

            sensors = self.get_sensors_data()
            all_scan_topics, scan_topics, scan_cloud_topics, scan_aliases = (
                gazebo_extras.scan_merge_export_options(
                    sensors, getattr(self.robot, 'MergedScanLidars', ['*']),
                )
            )
            for name, (topic, _) in gazebo_extras.lidar_sensor_topics(sensors).items():
                if topic in scan_aliases:
                    sensors[name]['gazebo']['sensor']['topic'] = scan_aliases[topic]
            sensors_urdf = self.get_sensors_xml(sensors)
            imu_link_name = ''
            for lnk in links:
                if 'imu' in ros_name(lnk).lower():
                    imu_link_name = get_valid_urdf_name(ros_name(lnk))
                    break
            sensors_urdf, extra_sensor_bridges = gazebo_extras.apply_sensor_overrides(
                sensors_urdf,
                rate_scale=float(getattr(self.robot, 'SensorUpdateRateScale', 1.0) or 1.0),
                visualize=bool(getattr(self.robot, 'EnableSensorsVisualize', False)),
                imu_link_name=imu_link_name,
                enable_imu=bool(getattr(self.robot, 'EnableGazeboImu', True)),
            )

            auto_ekf = bool(getattr(self.robot, 'AutoStartEkf', True))
            root_name = get_valid_urdf_name(ros_name(root_link))
            add_footprint = (
                getattr(self.robot, 'AddBaseFootprint', True)
                and xml.find("./link[@name='base_footprint']") is None
            )
            odom_base_frame = 'base_footprint' if add_footprint else root_name
            robot_controllers_yaml = self.get_robot_controllers_yaml()
            motion_xml, motion_bridges = motion_systems(
                robot_controllers_yaml, {
                    get_valid_urdf_name(ros_name(j)): {
                        'stiffness': getattr(j, 'GazeboPositionStiffness', 0.0),
                        'damping': getattr(j, 'GazeboPositionDamping', 0.0),
                        'effort': j.Effort,
                        'velocity': j.Velocity * 0.001 if j.Type == 'prismatic' else radians(j.Velocity),
                    } for j in joints
                },
                root_name,
                self._get_gz_msgs_prefix(),
                odom_base_frame=odom_base_frame if odom_base_frame == 'base_footprint' else None,
                raw_odom_topic='/wheel/odom' if auto_ekf else '/odom',
                raw_tf_topic='/wheel/tf' if auto_ekf else '/tf',
            )
            for b in extra_sensor_bridges:
                if b not in motion_bridges:
                    motion_bridges.append(b)
            save_yaml(robot_controllers_yaml, description_package_path / 'config' / f'{controllers_config_file_name}')

            gazebo_world_file, gazebo_headless, demo_install_cmake = self._resolve_gazebo_export_args()

            if add_footprint:
                gazebo_extras.inject_base_footprint(
                    xml, root_name, z_offset=self.get_base_footprint_offset(),
                )

            save_xml(xml, urdf_path)
            if fc.GuiUp:
                QtCore.QCoreApplication.processEvents()
            rviz_fixed_frame = str(getattr(self.robot, 'RvizFixedFrame', 'odom') or 'odom')
            spawn_yaw_prop = getattr(self.robot, 'SpawnYaw', 0.0)
            try:
                spawn_yaw_rad = float(spawn_yaw_prop.getValueAs('rad'))
            except AttributeError:
                spawn_yaw_rad = float(spawn_yaw_prop or 0.0)
            scan_script = description_package_path / 'scripts' / 'scan_merger.py'
            scan_script.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(RESOURCES_PATH / 'scripts' / scan_script.name, scan_script)
            scan_script.chmod(scan_script.stat().st_mode | 0o111)
            export_templates(
                template_files,
                description_package_path,
                meshes_dir=meshes_dir,
                package_name=package_name,
                urdf_file=urdf_file,
                fixed_frame=rviz_fixed_frame,
                xacro_wrapper_file=xacro_wrapper_file,
                sensors_file=sensors_file,
                sensors_urdf=sensors_urdf,
                motion_xml=motion_xml,
                motion_bridges=''.join('\n            ' + repr(arg) + ',' for arg in motion_bridges),
                simulated_joint_states=bool(motion_bridges),
                robot_name=robot_name,
                cameras_topics_comma_sep=self.get_sensors_topics_by_types(sensor_types = ['camera','depth_camera','wideanglecamera','rgbd_camera','thermal_camera']),
                sensors_bridge_args=self.get_sensors_bridge_args(sensors),
                gz_msgs_prefix=self._get_gz_msgs_prefix(),
                px4AirframeId=self.get_px4_airframe_id(),
                vacuum_gripper_plugins=self.get_vacuum_gripper_plugins_xml(),
                sensor_displays=self.get_rviz_sensor_displays(sensors, bool(all_scan_topics)),
                has_lidars=str(bool(all_scan_topics)).lower(),
                scan_available_topics=repr(all_scan_topics),
                scan_topics_default=repr(scan_topics),
                scan_pointcloud_topics=repr(scan_cloud_topics),
                scan_target_frame=repr(root_name),
                native_gazebo_scan=str(self._get_gz_msgs_prefix() == 'gz.msgs').lower(),
                scan_gazebo_bridge=(
                    '\n            ' + repr('/scan@sensor_msgs/msg/LaserScan]ignition.msgs.LaserScan') + ','
                    if all_scan_topics and self._get_gz_msgs_prefix() == 'ignition.msgs' else ''
                ),
                tf_enabled=('true' if self.get_sensors_data() else 'false'),
                gazebo_world_file=gazebo_world_file,
                gazebo_headless=gazebo_headless,
                demo_install_cmake=demo_install_cmake,
                use_rviz_default=('true' if getattr(self.robot, 'UseRviz', True) else 'false'),
                spawn_x=str(getattr(self.robot, 'SpawnX', 0.0)),
                spawn_y=str(getattr(self.robot, 'SpawnY', 0.0)),
                spawn_z=str(getattr(self.robot, 'SpawnZ', 0.15)),
                spawn_yaw=f'{spawn_yaw_rad:.6g}',
                use_ekf_default=('true' if auto_ekf else 'false'),
                ekf_base_frame=odom_base_frame,
            )
            self._finalize_gazebo_world_and_demo(
                description_package_path,
                package_name,
                gazebo_world_file,
                motion_bridges,
                joints,
                odom_base_frame,
            )
            if progress_bar is not None:
                progress_bar.setValue(step + 1)
                QtCore.QCoreApplication.processEvents()
        finally:
            if progress_bar is not None:
                progress_bar.deleteLater()

        if interactive and fc.GuiUp:
            self.copy_custom_worlds(description_package_path / 'worlds')

        return xml
    

    def copy_custom_worlds(self, destination_path:str = None):
        
        def copy_directory_with_confirmation(source, destination):
            # Check if the destination directory already exists
            if os.path.exists(destination):
                # Show confirmation dialog
                result = QMessageBox.question(
                    None,
                    "Confirmation",  # Window title
                    "The destination directory already exists. Do you want to overwrite it?",  # Message text
                    QMessageBox.Yes | QMessageBox.No  # Available buttons
                )
                
                if result == QMessageBox.No:
                    print("Copy directory of "+source.name+" cancelled by user")
                    return
                    
                # Remove existing directory
                shutil.rmtree(destination)
                
            try:
                # Copy directory with all contents
                shutil.copytree(source, destination)
                print("Successfully copied: directory of "+source.name)
                
            except Exception as e:
                # Handle any errors during copying
                print(f"An error occurred: {e}")
        
        if ask_confirmation(title = "Confirm", text = "Do you want to copy custom world maps?") and destination_path:
            def copy_worlds_files_wrapper(destination_path:str = destination_path):

                gazebo_version = 'fortress'
                if ask_confirmation(
                    title = "What Gazebo version maps to copy?",
                    text = "'Yes' - Harmonic / Jetty, 'No' - Fortress."
                ):
                    gazebo_version = 'harmonic'
                print(f"Gazebo {gazebo_version.capitalize()} is selected")
                source_path = DYNAMIC_WORLD_GENERATOR_WORLDS_GAZEBO_PATH / gazebo_version
                files = source_path.glob('*.sdf')
                for sdf_file in files:
                    destination_file = destination_path / sdf_file.name
                    
                    try:
                        shutil.copy2(sdf_file, destination_file)
                        print(f"Successfully copied: {sdf_file.name}")
                    except Exception as e:
                        print(f"Error of coping {sdf_file.name}: {str(e)}")

                source_move_code_path = source_path / 'move_code'
                
                copy_directory_with_confirmation(source_move_code_path, destination_path / 'move_code')

            git_init_submodules(
                submodule_repo_path = DYNAMIC_WORLD_GENERATOR_REPO_PATH,
                callback = copy_worlds_files_wrapper
            )    

    def get_sensors_xml(self, sensors=None) -> str:

        sensors_xml = ''
        if sensors is None:
            sensors = self.get_sensors_data()
        for sensor_xml_as_dict in sensors.values():
            sensors_xml += '\n\n' + sdf_dict_to_xml(sensor_xml_as_dict, full_document = False, pretty = True)

        return sensors_xml

    def get_vacuum_gripper_plugins_xml(self) -> str:
        """Return the SDF XML for all vacuum gripper plugins on links."""
        from .vacuum_gripper_proxy import get_vacuum_gripper_plugin_xml

        plugins_xml = ''
        for link in self.get_links():
            for vg in link.Proxy.get_vacuum_grippers():
                link_urdf_name = get_valid_urdf_name(ros_name(link))
                plugins_xml += '\n' + get_vacuum_gripper_plugin_xml(vg, link_urdf_name)
                plugins_xml += '\n'

        return plugins_xml
    
    def get_sensors_topics_by_types(self, sensor_types: list) -> str:
        """Return comma separated sensors topics by sensors type"""

        topics = []
        for sensor_xml_as_dict in self.get_sensors_data().values():
            for sensor_type in sensor_types:
                try:
                    type = sensor_xml_as_dict['gazebo']['sensor']['@type']
                    if type == sensor_type:
                        topic = sensor_xml_as_dict['gazebo']['sensor']['topic']
                        if type == 'rgbd_camera':
                            topics.append("'"+topic+"/image'")
                            topics.append("'"+topic+"/depth_image'")
                        else:
                            topics.append("'"+topic+"'")
                except KeyError:
                    pass                    

        return ', '.join(topics)

    def get_px4_airframe_id(self) -> str:
        """Return PX4 airframe ID.
        """
        return '104001'

    def _get_gz_msgs_prefix(self) -> str:
        """Return Gazebo message namespace prefix for the selected ROS version."""
        if getattr(self.robot, 'GenerateCodeForRosVersion', None) == 'iron':
            return 'ignition.msgs'
        return 'gz.msgs'

    def get_sensors_bridge_args(self, sensors=None) -> str:
        """Return comma-separated parameter_bridge arguments for all non-camera sensors.

        Maps Gz sensor topics to ROS2 topics with correct message types for
        parameter_bridge node. Camera-type sensors are handled separately by
        image_bridge.

        Each argument follows the format: /topic@ROS2_MSG_TYPE[<gz_msgs_prefix>.GZ_MSG_TYPE
        where '[' indicates Gz-to-ROS2 direction.
        """
        gz_msgs_prefix = self._get_gz_msgs_prefix()
        # Mapping of Gz sensor types to (ROS2 msg type, Gz msg type).
        sensor_bridge_mapping = {
            'gpu_lidar': ('sensor_msgs/msg/LaserScan', f'{gz_msgs_prefix}.LaserScan'),
            'gpu_ray': ('sensor_msgs/msg/LaserScan', f'{gz_msgs_prefix}.LaserScan'),
            'lidar': ('sensor_msgs/msg/LaserScan', f'{gz_msgs_prefix}.LaserScan'),
            'ray': ('sensor_msgs/msg/LaserScan', f'{gz_msgs_prefix}.LaserScan'),
            'imu': ('sensor_msgs/msg/Imu', f'{gz_msgs_prefix}.IMU'),
            'magnetometer': ('sensor_msgs/msg/MagneticField', f'{gz_msgs_prefix}.Magnetometer'),
            'navsat': ('sensor_msgs/msg/NavSatFix', f'{gz_msgs_prefix}.NavSat'),
            'altimeter': ('sensor_msgs/msg/Altimeter', f'{gz_msgs_prefix}.Altimeter'),
            'contact': ('ros_gz_interfaces/msg/Contacts', f'{gz_msgs_prefix}.Contacts'),
            'force_torque': ('geometry_msgs/msg/WrenchStamped', f'{gz_msgs_prefix}.Wrench'),
            'air_pressure': ('sensor_msgs/msg/FluidPressure', f'{gz_msgs_prefix}.FluidPressure'),
        }

        # Camera types handled by image_bridge (parameter_bridge adds camera_info / points).
        camera_types = ['camera', 'depth_camera', 'wideanglecamera', 'rgbd_camera', 'thermal_camera']
        pointcloud_types = ['depth_camera', 'rgbd_camera', 'gpu_lidar', 'gpu_ray', 'lidar', 'ray']

        args = []
        if sensors is None:
            sensors = self.get_sensors_data()
        for sensor_xml_as_dict in sensors.values():
            try:
                sensor_type = sensor_xml_as_dict['gazebo']['sensor']['@type']
                topic = sensor_xml_as_dict['gazebo']['sensor']['topic']

                if sensor_type in camera_types:
                    info_topic = sensor_xml_as_dict['gazebo']['sensor'].get('camera', {}).get('camera_info_topic') or f'{topic}/camera_info'
                    args.append(f"'{info_topic}@sensor_msgs/msg/CameraInfo[{gz_msgs_prefix}.CameraInfo'")
                elif sensor_type in sensor_bridge_mapping:
                    ros_msg, gz_msg = sensor_bridge_mapping[sensor_type]
                    args.append(f"'{topic}@{ros_msg}[{gz_msg}'")

                if sensor_type in pointcloud_types:
                    args.append(f"'{topic}/points@sensor_msgs/msg/PointCloud2[{gz_msgs_prefix}.PointCloudPacked'")
            except KeyError:
                pass

        return ''.join('\n            ' + arg + ',' for arg in args)

    def get_rviz_sensor_displays(self, sensors=None, show_merged_scan=False) -> str:
        """Return YAML display entries for RViz2 based on the robot's sensors."""
        displays: list[str] = []
        if show_merged_scan:
            displays.append(
                '    - Class: rviz_default_plugins/PointCloud2\n'
                '      Color Transformer: FlatColor\n'
                '      Enabled: true\n'
                '      Name: Merged lidar points\n'
                '      Size (m): 0.03\n'
                '      Style: Flat Squares\n'
                '      Topic:\n'
                '        Reliability Policy: Best Effort\n'
                '        Value: /scan/points\n'
                '      Value: true'
            )
        if sensors is None:
            sensors = self.get_sensors_data()
        for sensor_name, sensor_xml_as_dict in sensors.items():
            try:
                sensor = sensor_xml_as_dict['gazebo']['sensor']
                sensor_type = sensor['@type']
                topic = sensor['topic']
            except KeyError:
                continue

            if not topic.startswith('/'):
                topic = '/' + topic

            if sensor_type in ('gpu_lidar', 'gpu_ray', 'lidar', 'ray'):
                displays.append(
                    f"    - Class: rviz_default_plugins/LaserScan\n"
                    f"      Enabled: true\n"
                    f"      Name: {sensor_name} (LaserScan)\n"
                    f"      Size (m): 0.05\n"
                    f"      Style: Flat Squares\n"
                    f"      Topic:\n"
                    f"        Reliability Policy: Best Effort\n"
                    f"        Value: {topic}\n"
                    f"      Value: true"
                )
            elif sensor_type in ('camera', 'wideanglecamera', 'thermal_camera'):
                displays.append(
                    f"    - Class: rviz_default_plugins/Image\n"
                    f"      Enabled: true\n"
                    f"      Name: {sensor_name} (Image)\n"
                    f"      Topic:\n"
                    f"        Value: {topic}\n"
                    f"      Value: true"
                )
            elif sensor_type == 'depth_camera':
                displays.append(
                    f"    - Class: rviz_default_plugins/Image\n"
                    f"      Enabled: true\n"
                    f"      Name: {sensor_name} (Depth Image)\n"
                    f"      Topic:\n"
                    f"        Value: {topic}\n"
                    f"      Value: true\n"
                    f"    - Class: rviz_default_plugins/PointCloud2\n"
                    f"      Enabled: true\n"
                    f"      Name: {sensor_name} (PointCloud2)\n"
                    f"      Size (m): 0.03\n"
                    f"      Topic:\n"
                    f"        Reliability Policy: Best Effort\n"
                    f"        Value: {topic}/points\n"
                    f"      Value: true"
                )
            elif sensor_type == 'rgbd_camera':
                displays.append(
                    f"    - Class: rviz_default_plugins/Image\n"
                    f"      Enabled: true\n"
                    f"      Name: {sensor_name} (RGB)\n"
                    f"      Topic:\n"
                    f"        Value: {topic}/image\n"
                    f"      Value: true\n"
                    f"    - Class: rviz_default_plugins/Image\n"
                    f"      Enabled: false\n"
                    f"      Name: {sensor_name} (Depth)\n"
                    f"      Topic:\n"
                    f"        Value: {topic}/depth_image\n"
                    f"      Value: true\n"
                    f"    - Class: rviz_default_plugins/PointCloud2\n"
                    f"      Enabled: true\n"
                    f"      Name: {sensor_name} (PointCloud2)\n"
                    f"      Size (m): 0.03\n"
                    f"      Topic:\n"
                    f"        Reliability Policy: Best Effort\n"
                    f"        Value: {topic}/points\n"
                    f"      Value: true"
                )
            elif sensor_type == 'force_torque':
                displays.append(
                    f"    - Class: rviz_default_plugins/Wrench\n"
                    f"      Enabled: true\n"
                    f"      Name: {sensor_name} (Wrench)\n"
                    f"      Topic:\n"
                    f"        Value: {topic}\n"
                    f"      Value: true"
                )

        if not displays:
            return ''
        return '\n' + '\n'.join(displays)

    def get_sensors_data(self, parameter_full_name_glue: str = wb_constants.ROS2_CONTROLLERS_PARAM_FULL_NAME_GLUE) -> dict:
        """Get sensors data as sensors dictionaries from all elements (links, joints) of robot"""
        def construct_dict_branch(sensor_data: dict, param_name_level: str, param_full_name_stlited: list, param_value):
            """Construct dict branch dict branch line by recursive travese dict deep levels."""
            if len(param_full_name_stlited):
                param_name_level_deeper = param_full_name_stlited.pop(0)
                if param_name_level in sensor_data:
                    param_level_data = sensor_data[param_name_level]
                else:
                    param_level_data = {}
                sensor_data[param_name_level] = construct_dict_branch(
                    deepcopy(param_level_data), param_name_level_deeper, param_full_name_stlited, param_value,
                )
            else:
                sensor_data[param_name_level] = param_value

            return sensor_data

        def get_sensors(elem: CrossJoint | CrossLink | CrossRobot) -> dict:
            """Get sensors data from element (CrossJoint, CrossLink, CrossRobot)"""
            sensors = {}
            for sensor in elem.Proxy.get_sensors():
                sensor_data = {}
                for param_full_name in sensor.sensor_parameters_fullnames_list:
                    param_full_name_stlited = param_full_name.split(parameter_full_name_glue)
                    try:
                        param = getattr(sensor, param_full_name)
                    except AttributeError:
                        # the parameter exists in the meta list but has no
                        # property on the object (f.e. the sensor was created
                        # by an older version of the sensor config)
                        warn(
                            'Parameter "' + param_full_name + '" not found on sensor "'
                            + ros_name(sensor) + '". Parameter was skipped. '
                            'Recreate the sensor to get it.',
                        )
                        continue

                    # f.e. level1_name/level1_name/level1_name nested sctruct names in dict
                    param_name_level = param_full_name_stlited.pop(0)
                    sensor_data = construct_dict_branch(sensor_data, param_name_level, param_full_name_stlited, param)

                # sensor_data['@type'] = sensor.sensor_type
                sensor_data['@name'] = get_valid_urdf_name(ros_name(sensor))

                if is_link(elem) and not sensor_data.get('gz_frame_id'):
                    sensor_data.setdefault('frame_id', get_valid_urdf_name(ros_name(elem)))

                # Pin the calibration topic so the sensor and bridge agree.
                camera = sensor_data.get('camera')
                topic = sensor_data.get('topic')
                if isinstance(camera, dict) and topic and not camera.get('camera_info_topic'):
                    sensor_type = sensor_data[wb_constants.XMLTODICT_ATTR_PREFIX_FIXED_FOR_PROP_NAME + 'type']
                    namespace = topic if sensor_type == 'rgbd_camera' else topic.rpartition('/')[0]
                    prefix = namespace + '/' if namespace else ('/' if topic.startswith('/') else '')
                    camera['camera_info_topic'] = prefix + 'camera_info'

                # special case of contact sensor
                # construct collision name (link_name_collision is default collision name)
                if sensor_data[wb_constants.XMLTODICT_ATTR_PREFIX_FIXED_FOR_PROP_NAME + 'type'] == 'contact':
                    sensor_data['contact']['collision'] = get_valid_urdf_name(ros_name(elem)) + '_collision'

                # assemble sensors
                sensors[get_valid_urdf_name(ros_name(sensor))] = {
                    'gazebo':
                        {
                            '@reference': get_valid_urdf_name(ros_name(elem)),
                            'sensor': sensor_data,
                        },
                }

                # revert replace attr prefix to it is origin symbol (@)
                sensors = replace_substring_in_keys(
                    sensors,
                    wb_constants.XMLTODICT_ATTR_PREFIX_FIXED_FOR_PROP_NAME,
                    wb_constants.XMLTODICT_ATTR_PREFIX_ORIGIN,
                )

            return sensors

        sensors = {}
        for link in self.get_links():
            sensors.update(get_sensors(link))
        for joint in self.get_joints():
            sensors.update(get_sensors(joint))

        return sensors


    def get_robot_controllers_yaml(
        self,
        parameter_full_name_glue: str = wb_constants.ROS2_CONTROLLERS_PARAM_FULL_NAME_GLUE,
        parameter_full_name_glue_yaml: str = wb_constants.ROS2_CONTROLLERS_PARAM_FULL_NAME_GLUE_YAML,
    ) -> dict:
        """Make robot controllers data in yaml format"""

        def add_controllers_types_to_yaml(controller: CrossController, yaml_data: dict):
            plugin_class_name = getattr(controller, 'plugin_class_name')
            yaml_data['controller_manager']['ros__parameters'][get_valid_urdf_name(ros_name(controller))] = {'type': plugin_class_name}
            return yaml_data


        def separate_controllers_from_other_elements(param: list) -> tuple[list, list]:
            """ Separate controllers and broadcasters from other elements (joints) in param elements list"""

            controllers_broadcasters = []
            others = []
            for el in param:
                if is_controller(el) or is_broadcaster(el):
                    controllers_broadcasters.append(el)
                else:
                    others.append(el)

            return controllers_broadcasters, others


        def add_controllers_data_to_yaml(controller: CrossController, yaml_data: dict):
            yaml_data[get_valid_urdf_name(ros_name(controller))] = {'ros__parameters': {}}
            controller_parameters_fullnames = list(controller.controller_parameters_fullnames_list)

            # The meta list of parameter names comes from the ros2_controllers
            # config and grows when the config is extended, while the
            # properties of a controller are created only once (on its
            # creation). Restore such properties before reading them.
            missing_full_names = [
                param_full_name for param_full_name in controller_parameters_fullnames
                if not hasattr(controller, param_full_name)
            ]
            if missing_full_names:
                from .controller_proxy import restore_controller_parameters
                restored_full_names = restore_controller_parameters(controller)
                for param_full_name in missing_full_names:
                    if param_full_name not in restored_full_names:
                        warn(
                            'Parameter "' + param_full_name + '" not found on controller "'
                            + ros_name(controller) + '". Parameter was skipped. '
                            'Recreate the controller to get it.',
                        )

            for param_full_name in controller_parameters_fullnames:
                try:
                    param = getattr(controller, param_full_name)
                except AttributeError:
                    # not restorable (f.e. the controller type is not found in
                    # the current ros2_controllers config) - skip it instead of
                    # interrupting the whole export
                    continue

                if not is_controllers_template_for_param_mapping(param_full_name):
                    param_full_name_yaml = param_full_name.replace(parameter_full_name_glue, parameter_full_name_glue_yaml)

                    if isinstance(param, (float, int, str, type(None))):
                        yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml] = param

                        # case of parallel_gripper_action_controller
                        # clear empty interfaces for use some default value for interface if posible (don`t sure there is any default)
                        if param_full_name_yaml in ['max_effort_interface', 'max_velocity_interface'] \
                        and yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml] == '':
                            del yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml]

                    elif isinstance(param, DO):
                        yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml] = get_valid_urdf_name(ros_name(param))
                    else:
                        yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml] = []
                        controllers_broadcasters, others = separate_controllers_from_other_elements(param)

                        # make chain reference names - ex: controller_name/joint_name
                        if len(controllers_broadcasters):
                            for cont_broad in controllers_broadcasters:
                                cont_broad_name = cont_broad
                                if isinstance(cont_broad, DO):
                                    cont_broad_name = get_valid_urdf_name(ros_name(cont_broad))
                                for other_el in others:
                                    other_el_name = other_el
                                    if isinstance(other_el, DO):
                                        other_el_name = get_valid_urdf_name(ros_name(other_el))
                                    chain_name = cont_broad_name + '/' + other_el_name
                                    yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml].append(chain_name)

                        # make regular names - ex: joint_name
                        else:
                            for other_el in others:
                                other_el_name = other_el
                                if isinstance(other_el, DO):
                                    other_el_name = get_valid_urdf_name(ros_name(other_el))
                                elif isinstance(other_el, str):
                                    other_el_name = other_el.strip().strip("'\"")
                                yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml].append(other_el_name)

                        # clear empty list
                        if not len(yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml]):
                            # control manager throw error when detect empty list
                            # delete empty element
                            del yaml_data[get_valid_urdf_name(ros_name(controller))]['ros__parameters'][param_full_name_yaml]

            return yaml_data


        from .wb_utils import ROS2_CONTROLLERS_PATH
        if not ROS2_CONTROLLERS_PATH.is_dir() or not any(ROS2_CONTROLLERS_PATH.iterdir()):
            git_init_submodules()

        yaml_data = {}
        yaml_data['controller_manager'] = {'ros__parameters': {}}
        # controller manager and controllers plugin types
        yaml_data['controller_manager']['ros__parameters'] = {'update_rate': 250}
        for controller in self.get_controllers():
            yaml_data = add_controllers_types_to_yaml(controller, yaml_data)
        for controller in self.get_broadcasters():
            yaml_data = add_controllers_types_to_yaml(controller, yaml_data)

        # controllers and their params
        for controller in self.get_controllers():
            yaml_data = add_controllers_data_to_yaml(controller, yaml_data)
        for controller in self.get_broadcasters():
            yaml_data = add_controllers_data_to_yaml(controller, yaml_data)
        return yaml_data


    def get_robot_meta(self, package_name: str, urdf_file_name: str, meshes_dir: str, controllers_config_file_name: str) -> str:
        """Return robot meta info as xml. It can be used by external code generators"""

        robotMetaXml = f"""<?xml version="1.0" ?>
<robotMeta>
    <robotName>{get_valid_urdf_name(ros_name(self.robot))}</robotName>
    <urdfFileName>{urdf_file_name}</urdfFileName>
    <packageName>{package_name}</packageName>
    <meshesDir>{meshes_dir}</meshesDir>
    <robotType>{self.robot.RobotType}</robotType>
    <generateCodeForRosVersion>{self.robot.GenerateCodeForRosVersion}</generateCodeForRosVersion>
    <rootLinkName>{get_valid_urdf_name(ros_name(self.get_root_link()))}</rootLinkName>
    <xacroWrapperFileName>{get_xacro_wrapper_file_name(ros_name(self.robot))}</xacroWrapperFileName>
    <controllersConfigFileName>{controllers_config_file_name}</controllersConfigFileName>
</robotMeta>
        """

        jointsXml = f"""
    <joints>
        """

        for joint in self.get_joints():

            jointsXml += f"""
        <joint>
            <name>{get_valid_urdf_name(ros_name(joint))}</name>
            <jointSpecific>{joint.JointSpecific}</jointSpecific>
            <jointRotationDirection>{joint.JoinRotationDirection}</jointRotationDirection>
            <jointRelTotalCenterOfMass_x>{quantity_as(fc.Units.Quantity(str(joint.PlacementRelTotalCenterOfMass.Base.x) + ' mm'), 'm')}</jointRelTotalCenterOfMass_x>
            <jointRelTotalCenterOfMass_y>{quantity_as(fc.Units.Quantity(str(joint.PlacementRelTotalCenterOfMass.Base.y) + ' mm'), 'm')}</jointRelTotalCenterOfMass_y>
            <jointRelTotalCenterOfMass_z>{quantity_as(fc.Units.Quantity(str(joint.PlacementRelTotalCenterOfMass.Base.z) + ' mm'), 'm')}</jointRelTotalCenterOfMass_z>
        </joint>
        """

        jointsXml += f"""
    </joints>
        """


        robotMetaXmlDoc = parseString(robotMetaXml)
        jointsXmlDoc = parseString(jointsXml)
        robotMetaXmlDoc.getElementsByTagName("robotMeta").item(0).appendChild(jointsXmlDoc.getElementsByTagName("joints").item(0))

        # Reuse get_vacuum_gripper_plugins_xml() to avoid duplicating iteration logic.
        vacuum_gripper_plugins = self.get_vacuum_gripper_plugins_xml()
        if vacuum_gripper_plugins.strip():
            vacuum_grippers_xml = f"""<?xml version="1.0" ?>
    <vacuum_grippers>
{vacuum_gripper_plugins}
    </vacuum_grippers>
            """
            vacuum_grippers_xml_doc = parseString(vacuum_grippers_xml)
            robotMetaXmlDoc.getElementsByTagName("robotMeta").item(0).appendChild(
                vacuum_grippers_xml_doc.getElementsByTagName("vacuum_grippers").item(0),
            )

        robotMetaXml = robotMetaXmlDoc.toprettyxml(indent=' ', newl='\n', encoding=None, standalone=None)

        return robotMetaXml


class _ViewProviderRobot(ProxyBase):
    """A view provider for the Robot container object """

    def __init__(self, vobj: VPDO):
        super().__init__(
            'view_object',
            [
                'JointAxisLength',
                'ShowCollision',
                'ShowJointAxes',
                'ShowReal',
                'ShowVisual',
                'Visibility',
            ],
        )
        if vobj.Proxy is not self:
            # Implementation note: triggers `self.attach`.
            vobj.Proxy = self
        self._init(vobj)

    def _init(self, vobj: VPDO) -> None:
        self.view_object = vobj
        self.robot = vobj.Object
        self._init_properties(vobj)

    def _init_properties(self, vobj: VPDO) -> None:
        # Level of detail.
        add_property(
            vobj, 'App::PropertyBool', 'ShowReal', 'ROS Display Options',
            'Whether to show the real parts',
        )
        add_property(
            vobj, 'App::PropertyBool', 'ShowVisual', 'ROS Display Options',
            'Whether to show the parts for URDF visual',
        )
        add_property(
            vobj, 'App::PropertyBool', 'ShowCollision', 'ROS Display Options',
            'Whether to show the parts for URDF collision',
        )

        # Joint display options.
        add_property(
            vobj, 'App::PropertyBool', 'ShowJointAxes',
            'ROS Display Options',
            'Toggle the display of the Z-axis for all child joints',
            True,
        )
        add_property(
            vobj, 'App::PropertyLength', 'JointAxisLength',
            'ROS Display Options',
            "Length of the arrow for the joints axes",
            150.0,
        )

    def getIcon(self):
        # Implementation note: "return 'robot.svg'" works only after
        # workbench activation in GUI.
        return str(ICON_PATH / 'robot.svg')

    def attach(self, vobj: VPDO):
        # `self.__init__()` is not called on document restore, do it manually.
        self.__init__(vobj)

        # vobj.addExtension('Gui::ViewProviderGeoFeatureGroupExtensionPython')

    def updateData(self, obj: CrossRobot, prop: str):
        return

    def onChanged(self, vobj: VPDO, prop: str):
        robot: CrossRobot = vobj.Object

        if prop == 'ShowJointAxes':
            _dispatch_to_joint_view_objects(robot, prop, 'ShowAxis')
        if prop == 'JointAxisLength':
            _dispatch_to_joint_view_objects(robot, prop, 'AxisLength')
        if prop in ['ShowReal', 'ShowVisual', 'ShowCollision']:
            _dispatch_to_link_view_objects(robot, prop, prop)
            # robot.Proxy.execute(robot)

    def setupContextMenu(self, vobj: VPDO, menu: QMenu) -> None:
        action = menu.addAction("Load trajectories from YAML...")
        action.triggered.connect(
            lambda checked=False, v=vobj: self.load_trajectories_from_yaml(v)
        )
        gui_action = menu.addAction("Configure Gazebo & RViz Panels...")
        gui_action.triggered.connect(
            lambda checked=False, v=vobj: self._open_gui_plugins_dialog(v)
        )

        scan_action = menu.addAction("Configure Merged Scan Topics...")
        scan_action.triggered.connect(
            lambda checked=False, v=vobj: self._open_merged_scan_dialog(v)
        )

    def _open_merged_scan_dialog(self, vobj: VPDO) -> None:
        from .ui.dynamic_ui.merged_scan_dialog import MergedScanDialog
        dialog = MergedScanDialog(vobj.Object)
        dialog.exec_()

    def _open_gui_plugins_dialog(self, vobj: VPDO) -> None:
        from .ui.dynamic_ui.gui_plugins_dialog import GuiPluginsDialog
        dialog = GuiPluginsDialog(vobj.Object)
        dialog.exec_()

    def doubleClicked(self, vobj: VPDO):
        gui_doc = vobj.Document
        if not gui_doc.getInEdit():
            gui_doc.setEdit(vobj.Object.Name)
        else:
            error('Task dialog already active')
        return True

    def setEdit(self, vobj: VPDO, mode):
        return False

    def unsetEdit(self, vobj: VPDO, mode):
        import FreeCADGui as fcgui
        fcgui.Control.closeDialog()

    def dumps(self):
        return None

    def loads(self, state) -> None:
        pass

    def load_trajectories_from_yaml(self, vobj: VPDO) -> None:
        # Import late to avoid slowing down workbench start-up.
        import FreeCADGui as fcgui
        import yaml
        from .trajectory_proxy import make_trajectory

        dialog = QFileDialog(
            fcgui.getMainWindow(),
            'Select a multi-doc YAML file to import trajectories from',
        )
        dialog.setNameFilter('YAML *.yaml;;All files (*.*)')
        if dialog.exec_():
            filename = str(dialog.selectedFiles()[0])
        else:
            return

        display_trajs = yaml.safe_load_all(open(filename))

        fcgui.Selection.clearSelection()
        for display_traj in display_trajs:
            if not display_traj:
                continue
            traj_obj = make_trajectory('Trajectory', vobj.Object.Document)
            traj_obj.Robot = vobj.Object
            traj_obj.Proxy.load_display_trajectory_dict(display_traj)
            fcgui.Selection.addSelection(traj_obj)

        vobj.Object.Document.recompute()
        fcgui.runCommand('Std_ToggleFreeze', 0)


def make_robot(name, doc: Optional[fc.Document] = None) -> CrossRobot:
    """Add a Cross::Robot to the current document."""
    if doc is None:
        doc = fc.activeDocument()
    if doc is None:
        warn('No active document, doing nothing', False)
        return
    robot: CrossRobot = doc.addObject('App::DocumentObjectGroupPython', name)
    # robot = doc.addObject('Part::FeaturePython', name)
    RobotProxy(robot)

    if hasattr(fc, 'GuiUp') and fc.GuiUp:
        _ViewProviderRobot(robot.ViewObject)
        robot.ViewObject.ShowReal = True
        robot.ViewObject.ShowVisual = False
        robot.ViewObject.ShowCollision = True

    doc.recompute()
    return robot


def make_filled_robot(name:str = 'Robot') -> CrossRobot:
    """Add a Cross::Robot to the current document and fill it with links and joints."""

    robot = make_robot(name)
    links = make_robot_links_filled(robot = robot)
    fc.ActiveDocument.recompute()

    if len(links):
        make_robot_joints_filled(links, robot)

    fc.ActiveDocument.recompute()
    return robot


def get_assembly_reference_as_in_fc_1_0(assembly_joint):
    """Construct old (fc 1.0) assembly Reference with backward compatibility. In fc 1.1+ Reference was changed."""
    major, minor = getFreeCADversion()
    if (major, minor) >= (1, 1):
        r1 = assembly_joint.Reference1[0].Name + '.' + assembly_joint.Reference1[1][0]
        r2 = assembly_joint.Reference2[0].Name + '.' + assembly_joint.Reference2[1][0]
    else:
        r1 = assembly_joint.Reference1[1][0]
        r2 = assembly_joint.Reference2[1][0]

    return (r1, r2)

def get_assembly_elements(
        assembly:DO,
        root_grounded_joint_of_root_assembly:DO = None,
        assembly_link:DO = None,
        assembly_hierarhy: list[DO] = None,
    ) -> tuple:
    """Get assemble links, joints, grounded_joints from
    from assembly (default Assembly WB)."""

    progressBar = get_progress_bar(
        title = "Get assembly ("+assembly.Name+") elements...",
        min = 0,
        max = len(assembly.Group),
        show_percents = False,
    )
    progressBar.show()

    i = 0
    progressBar.setValue(i)
    QtGui.QApplication.processEvents()

    if not is_assembly_from_assembly_wb(assembly) and not is_link_to_assembly_from_assembly_wb(assembly):
        raise TypeError('Not an assembly from Assembly WB')

    doc = assembly.Document

    # separate assembly sub elements
    assembly_links = []
    assembly_joints = []
    grounded_joints = []

    # Assembly in other assembly does not included joints 
    # it need to get linked assembly for it joints.
    for el in assembly.Group:
        if is_grounded_join_from_assembly_wb(el) and not root_grounded_joint_of_root_assembly:
            root_grounded_joint_of_root_assembly = el
            obj_to_ground = root_grounded_joint_of_root_assembly.ObjectToGround
            # if grounded assembly go deeper to find grounded joint in it
            if is_link_to_assembly_from_assembly_wb(obj_to_ground):
                for el in obj_to_ground.LinkedObject.Group:
                    if is_grounded_join_from_assembly_wb(el):
                        root_grounded_joint_of_root_assembly = el
                        break
            i+=1
            progressBar.setValue(i)
            QtGui.QApplication.processEvents()
            break

    for el in assembly.Group:
        if is_fc_link(el):
            assembly_links.append(el)
            i+=1
            progressBar.setValue(i)
            QtGui.QApplication.processEvents()
        elif is_join_from_assembly_wb(el):
            
            # # construct old (fc 1.0) assembly Reference
            r1, r2 =  get_assembly_reference_as_in_fc_1_0(el)

            r1_name_path = r1.split('.')
            r1_obj0_link = doc.getObject(r1_name_path[0])
            
            r2 = el.Reference2[0].Name + '.' + el.Reference2[1][0]
            r2_name_path = r2.split('.')
            r2_obj0_link = doc.getObject(r2_name_path[0])

            is_link2_root_assembly_link = False
            is_link1_root_assembly_link = False

            if root_grounded_joint_of_root_assembly.ObjectToGround.Name in [r2_name_path[0], r2_name_path[1]]:
                is_link2_root_assembly_link = True
            if root_grounded_joint_of_root_assembly.ObjectToGround.Name in [r1_name_path[0], r1_name_path[1]]:
                is_link1_root_assembly_link = True
            
            r2_obj_link = r2_obj0_link
            r1_obj_link = r1_obj0_link
            new_assembly_branch_r2 = None
            new_assembly_branch_r1 = None
            new_assembly_branch_link_r2 = None
            new_assembly_branch_link_r1 = None
            r1_local_reference_in_external_assembly = None
            r2_local_reference_in_external_assembly = None
            if is_link_to_assembly_from_assembly_wb(r1_obj0_link):
                new_assembly_branch_link_r1 = r1_obj0_link
                new_assembly_branch_r1 = r1_obj0_link.LinkedObject
                r1_link = get_first_not_assembly(r1_name_path)
                # get child link (root of new assembly branch) from it source assembly not from assembly link
                r1_obj_link = r1_link.getLinkedObject(False)

                # resolve local reference by external reference assemble3.object3.face1 -> object2.face1 (in other external assembly)
                r1_local_reference_in_external_assembly = get_local_path_in_external_assembly(r1, assembly.Document)
            if is_link_to_assembly_from_assembly_wb(r2_obj0_link):
                new_assembly_branch_link_r2 = r2_obj0_link
                new_assembly_branch_r2 = r2_obj0_link.LinkedObject
                r2_link = get_first_not_assembly(r2_name_path)
                # get child link (root of new assembly branch) from it source assembly not from assembly link
                r2_obj_link = r2_link.getLinkedObject(False)

                # resolve local reference by external reference assemble3.object3.face1 -> object2.face1 (in other external assembly)
                r2_local_reference_in_external_assembly = get_local_path_in_external_assembly(r2, assembly.Document)

            assembly_joints.append({
                'joint': el,
                'assembly': assembly,
                'assembly_hierarhy': assembly_hierarhy if assembly_hierarhy else [assembly],
                'assembly_link': assembly_link,
                'new_assembly_branch_r2': new_assembly_branch_r2,
                'new_assembly_branch_r1': new_assembly_branch_r1,
                'new_assembly_branch_link_r2': new_assembly_branch_link_r2,
                'new_assembly_branch_link_r1': new_assembly_branch_link_r1,
                'link2': r2_obj_link,
                'link1': r1_obj_link,
                'link2_name': r2_obj_link.Name,
                'link1_name': r1_obj_link.Name,
                'joint_reference_2_obj_0_name': r2_obj0_link.Name,
                'joint_reference_1_obj_0_name': r1_obj0_link.Name,
                'is_link2_root_assembly_link': is_link2_root_assembly_link,
                'is_link1_root_assembly_link': is_link1_root_assembly_link,
                'reference1_1_0': r1,
                'reference2_1_0': r2,
                'r1_local_reference_in_external_assembly': r1_local_reference_in_external_assembly,
                'r2_local_reference_in_external_assembly': r2_local_reference_in_external_assembly,
                'chain_direction': None,
                'new_branch_way': False,
            })

            i+=1
            progressBar.setValue(i)
            QtGui.QApplication.processEvents()
        elif is_grounded_join_from_assembly_wb(el):
            grounded_joints.append(el)
            i+=1
            progressBar.setValue(i)
            QtGui.QApplication.processEvents()
        elif is_link_to_assembly_from_assembly_wb(el):
            assembly_links_rec, assembly_joints_rec, grounded_joint_rec = get_assembly_elements(
                el.LinkedObject,
                root_grounded_joint_of_root_assembly,
                el,
                assembly_hierarhy = assembly_hierarhy + [el] if assembly_hierarhy else [assembly] + [el],
                )
            assembly_links = assembly_links + assembly_links_rec
            assembly_joints = assembly_joints + assembly_joints_rec
            grounded_joints = grounded_joints + grounded_joint_rec
            i+=1
            progressBar.setValue(i)
            QtGui.QApplication.processEvents()

    progressBar.close()
    QtGui.QApplication.processEvents()

    return assembly_links, assembly_joints, grounded_joints


def is_volumed_in_certain_types(obj: DO) -> bool:
    """Return True if the object is in types list and has volume."""
    if is_body(obj) or is_box(obj) or is_sphere(obj) or is_cylinder(obj) or is_mesh(obj) or is_part_feature(obj):
        try:
            if obj.Shape.Volume > 0:
                return True
        except:
            pass
    return False


def get_volumed_elements_cumulative_placement(r1_name_path: list, doc):
    """cut started assembly and part paths and sum cumulative volumed elements placement.
    r1_name_path is list of paths from assembly reference."""
    inside_part_cumulative_plcm = fc.Placement()
    if len(r1_name_path) > 2:
        r1_name_path_wo_assembly = []
        for p in r1_name_path:
            p_obj = doc.getObject(p)
            if not is_link_to_assembly_from_assembly_wb(p_obj): # and not is_part(p_obj):
                r1_name_path_wo_assembly.append(p)

        if len(r1_name_path) > 2:
            for p in r1_name_path_wo_assembly:
                p_obj = doc.getObject(p)
                if is_volumed_in_certain_types(p_obj):
                    inside_part_cumulative_plcm = inside_part_cumulative_plcm * p_obj.Placement
    return inside_part_cumulative_plcm

def make_filled_robot_from_assembly(assembly:DO, robot:CrossRobot = None) -> CrossRobot:
    """Add a Cross::Robot to the current document and fill it with links and joints
    from assembly (default Assembly WB)."""

    if not robot:
        robot = make_robot(ros_name(assembly))
    
    doc = assembly.Document

    ### get assembly elements
    assembly_links, assembly_joints, grounded_joints = get_assembly_elements(assembly)
    ### create robot links based on assembly links
    progressBar = get_progress_bar(
        title = "Make robot links...",
        min = 0,
        max = len(assembly_links),
        show_percents = False,
    )
    progressBar.show()

    i = 0
    progressBar.setValue(i)
    QtGui.QApplication.processEvents()


    robot_links:list[CrossLink] = []
    references = {}
    for joint in assembly_joints:
        
        if joint['r1_local_reference_in_external_assembly']:
            parsed_path = parse_freecad_path(joint['r1_local_reference_in_external_assembly'], assembly.Document)
        else:
            parsed_path = parse_freecad_path(joint['reference1_1_0'], assembly.Document)
        
        ref = parsed_path['base_name']
        if ref not in references:
            references[ref] = ref

            obj = joint['link1'].getLinkedObject(True)
            res = make_robot_link_filled(obj, True, assembly_reference=joint['reference1_1_0'])
            if is_link(res):
                robot_link = res
                robot_links.append(robot_link)
                if robot:
                    robot_link.adjustRelativeLinks(robot)
                    robot.addObject(robot_link)
            i += 1
            progressBar.setValue(i)
        
        if joint['r2_local_reference_in_external_assembly']:
            parsed_path = parse_freecad_path(joint['r2_local_reference_in_external_assembly'], assembly.Document)
        else:
            parsed_path = parse_freecad_path(joint['reference2_1_0'], assembly.Document)

        ref = parsed_path['base_name']
        if ref not in references:
            references[ref] = ref

            obj = joint['link2'].getLinkedObject(True)
            res = make_robot_link_filled(obj, True, assembly_reference=joint['reference2_1_0'])
            if is_link(res):
                robot_link = res
                robot_links.append(robot_link)
                if robot:
                    robot_link.adjustRelativeLinks(robot)
                    robot.addObject(robot_link)
            i += 1
            progressBar.setValue(i)            
    progressBar.close()
    QtGui.QApplication.processEvents() 

    
    def get_next_child_joint(joint) -> DO:
        for i in assembly_joints_sorted:
            if i['is_link1_root_assembly_link'] == True:
                i['chain_direction'] = 'reverse'
            elif i['is_link2_root_assembly_link'] == True:
                i['chain_direction'] = 'forward'

            if joint['link1'].Name == i['link1'].Name:
                assembly_joints_sorted.remove(i)
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'reverse'
                yield i
            elif joint['link2'].Name == i['link1'].Name:
                assembly_joints_sorted.remove(i)
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'reverse'
                yield i
            elif joint['link1'].Name == i['link2'].Name:
                assembly_joints_sorted.remove(i)
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'forward'
                yield i
            elif joint['link2'].Name == i['link2'].Name:
                assembly_joints_sorted.remove(i)
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'forward'
                yield i
                

    def get_next_branch_root_joint(joint) -> DO:
        for i in assembly_joints_sorted:
            if i['is_link1_root_assembly_link'] == True:
                i['chain_direction'] = 'reverse'
            elif i['is_link2_root_assembly_link'] == True:
                i['chain_direction'] = 'forward'

            if joint['link1'].Name == i['link1'].Name:
                assembly_joints_sorted.remove(i)
                i['new_branch_way'] = True
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'reverse'
                yield i
            elif joint['link2'].Name == i['link1'].Name:
                assembly_joints_sorted.remove(i)
                i['new_branch_way'] = True
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'reverse'
                yield i
            elif joint['link1'].Name == i['link2'].Name:
                assembly_joints_sorted.remove(i)
                i['new_branch_way'] = True
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'forward'
                yield i
            elif joint['link2'].Name == i['link2'].Name:
                assembly_joints_sorted.remove(i)
                i['new_branch_way'] = True
                if i['chain_direction'] == None:
                    i['chain_direction'] = 'forward'
                yield i

    ### make joint chain tree (not looped kinematic chain tree)
    # make root joint sorted on top
    assembly_joints_sorted = sorted(
        assembly_joints, 
        key=lambda x: x['is_link2_root_assembly_link'] or x['is_link1_root_assembly_link'],
        reverse=True
    )
    # separated root joint
    root_joint = None
    if len(assembly_joints_sorted):
        root_joint = assembly_joints_sorted[0]
        if root_joint['is_link1_root_assembly_link'] == True:
            root_joint['chain_direction'] = 'reverse'
        elif root_joint['is_link2_root_assembly_link'] == True:
            root_joint['chain_direction'] = 'forward'    
        assembly_joints_sorted.remove(root_joint) # we will use root_joint separetly 
    

    progressBar = get_progress_bar(
        title = "Calc kinematic chain tree...",
        min = 0,
        max = len(assembly_joints_sorted),
        show_percents = False,
    )
    progressBar.show()

    i = 0
    progressBar.setValue(i)
    QtGui.QApplication.processEvents()

    joint_chain_tree = []
    if root_joint:
        joint_chain_tree.append(root_joint)
        i+=1
        progressBar.setValue(i)
        QtGui.QApplication.processEvents()
        child_joint = root_joint
    else:
        error('Add any joint to FreeCAD Assembly for convertation to RobotCAD Robot.', True)
    while len(assembly_joints_sorted):
        try:
            child_joint = next(get_next_child_joint(child_joint))
            joint_chain_tree.append(child_joint)
            i+=1
            progressBar.setValue(i)
            QtGui.QApplication.processEvents()
        except StopIteration:
            for chain_joint in joint_chain_tree:
                try:
                    child_joint = next(get_next_branch_root_joint(chain_joint))
                    joint_chain_tree.append(child_joint)
                    i+=1
                    progressBar.setValue(i)
                    QtGui.QApplication.processEvents()
                    break
                except StopIteration:
                    pass
    progressBar.close()
    QtGui.QApplication.processEvents()


    ### create robot joints based on assembly joints
    progressBar = get_progress_bar(
        title = "Make robot joints...",
        min = 0,
        max = len(joint_chain_tree),
        show_percents = False,
    )
    progressBar.show()

    i = 0
    progressBar.setValue(i)
    QtGui.QApplication.processEvents()
    try:
        is_root_link_mounted_placed = False
        for joint in joint_chain_tree:
            # prepare data
            r1, r2 =  get_assembly_reference_as_in_fc_1_0(joint['joint'])
            p1 = joint['joint'].Placement1
            p2 = joint['joint'].Placement2
            o1 = joint['joint'].Offset1
            o2 = joint['joint'].Offset2
            r1_name_path = r1.split('.')
            r2_name_path = r2.split('.')
            r1_path = parse_freecad_path(r1, assembly.Document)
            r2_path = parse_freecad_path(r2, assembly.Document)
            if joint['r1_local_reference_in_external_assembly']:
                r1_path = parse_freecad_path(joint['r1_local_reference_in_external_assembly'], assembly.Document)
            if joint['r2_local_reference_in_external_assembly']:
                r2_path = parse_freecad_path(joint['r2_local_reference_in_external_assembly'], assembly.Document)

            r1_obj_link = get_first_not_assembly(r1_name_path)
            r2_obj_link = get_first_not_assembly(r2_name_path)
            # r1_obj = r1_obj_link.getLinkedObject(True)
            # r2_obj = r2_obj_link.getLinkedObject(True)
            parent_robot_link = None
            child_robot_link = None
            for robot_link in robot_links:
                if is_part(robot_link.Real[0]):
                    
                    assembly_ref_path = parse_freecad_path(robot_link.AssemblyReference, assembly.Document)
                    for real_sub_el in robot_link.Real[0].Group:
                        if is_fc_link(real_sub_el):
                            real_sub_el_link = real_sub_el
                            real_sub_el = real_sub_el.getLinkedObject(True)
                            
                        if r1_path['base_name'] == assembly_ref_path['base_name']:
                            if not joint['chain_direction'] or joint['chain_direction'] == 'forward':
                                child_robot_link = robot_link
                            else:
                                parent_robot_link = robot_link
                        elif r2_path['base_name'] == assembly_ref_path['base_name']:
                            if joint['chain_direction'] == 'reverse':
                                child_robot_link = robot_link
                            else:
                                parent_robot_link = robot_link                        
            
            if not child_robot_link:
                break

            ### calc robot link MountedPlacement
            # it need to adding assembly link placement to it`s elements (links)
            # when assembly in other assembly case
            # for get placement of elements relative to assembly link
            r2_link_assembly_placement = fc.Placement()
            r2_link_assembly_placement = get_comulative_assemblies_placement(r2_name_path)

            r1_link_assembly_placement = fc.Placement()
            r1_link_assembly_placement = get_comulative_assemblies_placement(r1_name_path)

            sub_el_r2 = get_first_lcs_or_link(r2_name_path)
            sub_el_r1 = get_first_lcs_or_link(r1_name_path)
            
            mounted_placement = fc.Placement()
            if not joint['chain_direction'] or joint['chain_direction'] == 'forward':
                link_assembly_placement = r1_link_assembly_placement
                
                if not is_root_link_mounted_placed:               
                    parent_robot_link.MountedPlacement = doc.getObject(r2_path['base_name']).Placement
                    is_root_link_mounted_placed = True

                inside_part_cumulative_plcm = get_volumed_elements_cumulative_placement(r1_name_path, doc)
                            
                if is_lcs(sub_el_r1):
                    mounted_placement = inside_part_cumulative_plcm * sub_el_r1.Placement
                else: # face of obj case
                    mounted_placement = inside_part_cumulative_plcm * p1 

                child_robot_link.MountedPlacement = mounted_placement.inverse()
                origin_mounted_placement_correction = mounted_placement
                origin_obj_link_correction = r1_obj_link.Placement

            else: # reverse chain direction
                link_assembly_placement = r2_link_assembly_placement

                if not is_root_link_mounted_placed:            
                    parent_robot_link.MountedPlacement = doc.getObject(r1_path['base_name']).Placement
                    is_root_link_mounted_placed = True

                inside_part_cumulative_plcm = get_volumed_elements_cumulative_placement(r2_name_path, doc)

                if is_lcs(sub_el_r2):
                    mounted_placement = inside_part_cumulative_plcm * sub_el_r2.Placement 
                else: # face of obj case
                    mounted_placement = inside_part_cumulative_plcm * p2 

                child_robot_link.MountedPlacement = mounted_placement.inverse()
                origin_mounted_placement_correction = mounted_placement
                origin_obj_link_correction = r2_obj_link.Placement

            ### calc joint Origin
            robot_joint = make_robot_joint_filled(parent_robot_link, child_robot_link, robot)
            chain = get_chain(child_robot_link)
            comulative_joint_placement = fc.Placement()
            for el in chain:
                if is_joint(el):
                    comulative_joint_placement = comulative_joint_placement * el.Origin

            assembly_link_cumulative_placement = fc.Placement()
            for assembly_hierarhy_el in joint['assembly_hierarhy']:
                    assembly_link_cumulative_placement = assembly_link_cumulative_placement * assembly_hierarhy_el.Placement
            
            # link_assembly_placement - used for first joint that connected new assembly with old one
            # (becase technically this joint is in parent assembly and links to child assembly)
            # assembly_link_placement - used for all other joints in new assembly
            # (becase technically this joint is in child assembly and links directly to object)
            # In other words: link_assembly_placement uses for joints between assemblies and assembly_link_placement in same assembly

            robot_joint.Origin = comulative_joint_placement.inverse() * assembly_link_cumulative_placement * link_assembly_placement \
                * origin_obj_link_correction * origin_mounted_placement_correction
            
            ### set joint type
            assembly_wb_joint_type = joint['joint'].JointType
            joint_match = wb_constants.ASSEMBLY_WB_JOINTS_MATCHING[assembly_wb_joint_type]
            
            if assembly_wb_joint_type == 'Revolute' \
            and getattr(joint['joint'], 'EnableAngleMin') == False \
            and getattr(joint['joint'], 'EnableAngleMax') == False:
                assembly_wb_joint_type = 'Revolute_unlimited'
                joint_match = wb_constants.ASSEMBLY_WB_JOINTS_MATCHING[assembly_wb_joint_type]
            
            if joint_match['type'] != 'undefined':
                robot_joint.Type = joint_match['type']
                if joint_match['limits']:
                    for limit in joint_match['limits']:
                        if getattr(joint['joint'], limit['assembly_enable_param']) == True:
                            try:
                                setattr(robot_joint, limit['robotcad_value_param'], getattr(joint['joint'], limit['assembly_value_param']))
                            except:
                                setattr(robot_joint, limit['robotcad_value_param'], float(getattr(joint['joint'], limit['assembly_value_param'])))
            else:
                warn('Can`t automatically match joint type ' + joint['joint'].JointType + ' of joint '+ joint['joint'].Name +' \
to RobotCAD joint type. Set joint type manually in resulting structure or change joint type to supported by URDF in assembly.')

            i+=1
            progressBar.setValue(i)
            QtGui.QApplication.processEvents()
    except Exception as e:
        progressBar.close()
        QtGui.QApplication.processEvents()
        raise e
    
    progressBar.close()
    QtGui.QApplication.processEvents()

    return robot
