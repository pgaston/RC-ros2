"""Perception bring-up: the three composable nodes live in one file and honour
the module's small interface (camera profile, obstacle band lower edge, robot
frame). Runs under `colcon test` in the container; needs launch and launch_ros.
"""
import importlib.util
import pathlib

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.utilities import evaluate_parameters

PACKAGE_DIR = pathlib.Path(__file__).resolve().parents[1]
LAUNCH_DIR = PACKAGE_DIR / 'launch'
PERCEPTION = LAUNCH_DIR / 'perception.launch.py'


def load_perception_module():
    spec = importlib.util.spec_from_file_location('perception_launch', PERCEPTION)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def params_of(node):
    (evaluated,) = evaluate_parameters(LaunchContext(), node.parameters)
    return evaluated


@pytest.fixture
def nodes():
    # Built per test: a ComposableNode's remappings can be read only once.
    module = load_perception_module()
    camera, splitter, vslam, nvblox = module.perception_nodes(
        camera_profile='640x480x15',
        obstacle_band_lower_edge=0.07,
        robot_frame='base_footprint',
    )
    return {'camera': camera, 'splitter': splitter, 'vslam': vslam, 'nvblox': nvblox}


def test_camera_profile_reaches_both_stereo_streams(nodes):
    p = params_of(nodes['camera'])
    assert p['depth_module.depth_profile'] == '640x480x15'
    assert p['depth_module.infra_profile'] == '640x480x15'


def remap_table(node):
    def text(name):
        return name if isinstance(name, str) else ''.join(s.perform(LaunchContext()) for s in name)
    return {text(src): text(dst) for src, dst in node.remappings}


def test_camera_stamps_are_mapped_to_host_time_on_every_module(nodes):
    # Without it the stamps follow the camera's 32-bit microsecond clock: they
    # drift ~5 ms a minute and jump back ~4295 s when it wraps, and visual SLAM
    # stops (issue #18).
    p = params_of(nodes['camera'])
    for module in ('depth_module', 'motion_module', 'rgb_camera'):
        assert p[f'{module}.global_time_enabled'] is True, module


def test_the_emitter_alternates_frame_by_frame(nodes):
    p = params_of(nodes['camera'])
    assert p['depth_module.emitter_enabled'] == 1
    assert p['depth_module.emitter_on_off'] is True


def outdoor_nodes(value):
    """Nodes with outdoor given as a launch argument string, evaluated in a context."""
    from launch.substitutions import LaunchConfiguration
    module = load_perception_module()
    context = LaunchContext()
    context.launch_configurations['outdoor'] = value
    nodes = module.perception_nodes('848x480x30', 0.06, 'base_footprint', False, LaunchConfiguration('outdoor'))
    return module, context, dict(zip(('camera', 'splitter', 'vslam', 'nvblox'), nodes))


def remaps_in(node, context):
    def text(name):
        return name if isinstance(name, str) else ''.join(s.perform(context) for s in name)
    return {text(src): text(dst) for src, dst in node.remappings}


@pytest.mark.parametrize('value', ['true', 'True', '1'])
def test_outdoors_the_emitter_is_off_and_nvblox_reads_the_camera_depth(value):
    # #47: every frame is emitter-off, so the splitter passes all of them to
    # visual SLAM (30 Hz) and none as depth.
    module, context, nodes = outdoor_nodes(value)
    (camera,) = evaluate_parameters(context, nodes['camera'].parameters)
    assert camera['depth_module.emitter_enabled'] == 0
    assert camera['depth_module.emitter_on_off'] is False
    remaps = remaps_in(nodes['nvblox'], context)
    assert remaps['camera_0/depth/image'] == module.CAMERA_DEPTH
    assert remaps_in(nodes['camera'], context)['/camera/depth/image_rect_raw'] == module.CAMERA_DEPTH
    vslam = remaps_in(nodes['vslam'], context)
    assert vslam['visual_slam/image_0'] == module.EMITTER_OFF_INFRA1


def test_outdoor_false_is_the_indoor_setup():
    module, context, nodes = outdoor_nodes('false')
    (camera,) = evaluate_parameters(context, nodes['camera'].parameters)
    assert camera['depth_module.emitter_enabled'] == 1
    assert camera['depth_module.emitter_on_off'] is True
    remaps = remaps_in(nodes['nvblox'], context)
    assert remaps['camera_0/depth/image'] == module.EMITTER_ON_DEPTH


def test_visual_slam_tracks_emitter_off_infra_and_nvblox_maps_emitter_on_depth(nodes):
    splitter = remap_table(nodes['splitter'])
    vslam = remap_table(nodes['vslam'])
    nvblox = remap_table(nodes['nvblox'])
    assert vslam['visual_slam/image_0'] == splitter['/realsense_splitter_node/output/infra_1']
    assert vslam['visual_slam/image_1'] == splitter['/realsense_splitter_node/output/infra_2']
    assert nvblox['camera_0/depth/image'] == splitter['/realsense_splitter_node/output/depth']
    # The splitter reads what the camera publishes, and each image with its own metadata.
    camera = remap_table(nodes['camera'])
    assert splitter['input/infra_1'] == camera['/camera/infra1/image_rect_raw']
    assert splitter['input/infra_2'] == camera['/camera/infra2/image_rect_raw']
    assert splitter['input/depth'] == camera['/camera/depth/image_rect_raw']
    assert splitter['input/infra_1_metadata'] == '/camera/infra1/metadata'
    assert splitter['input/infra_2_metadata'] == '/camera/infra2/metadata'
    assert splitter['input/depth_metadata'] == '/camera/depth/metadata'


def test_camera_remappings_name_the_driver_topics(nodes):
    # realsense2_camera 4.56.4 publishes under its node name; a rule written
    # for a relative name matches nothing and the stack silently gets no images.
    sources = list(remap_table(nodes['camera']))
    assert sources
    assert all(s.startswith('/camera/') for s in sources), sources


def test_obstacle_band_lower_edge_is_the_nvblox_slice_floor(nodes):
    p = params_of(nodes['nvblox'])
    assert p['static_mapper.esdf_slice_min_height'] == pytest.approx(0.07)
    assert isinstance(p['static_mapper.esdf_slice_min_height'], float)


def test_robot_frame_is_used_everywhere_the_stack_reads_it(nodes):
    assert params_of(nodes['vslam'])['base_frame'] == 'base_footprint'
    nvblox = params_of(nodes['nvblox'])
    assert nvblox['pose_frame'] == 'base_footprint'
    assert nvblox['map_clearing_frame_id'] == 'base_footprint'


def test_imu_fusion_is_pinned_off(nodes):
    assert params_of(nodes['vslam'])['enable_imu_fusion'] is False
    camera = params_of(nodes['camera'])
    assert camera['enable_gyro'] is False
    assert camera['enable_accel'] is False


def test_nvblox_maps_in_odom_per_adr_0001(nodes):
    assert params_of(nodes['nvblox'])['global_frame'] == 'odom'


def test_launch_declares_the_interface_arguments():
    module = load_perception_module()
    declared = {
        e.name for e in module.generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument)
    }
    assert declared == {'camera_profile', 'obstacle_band_lower_edge', 'robot_frame', 'camera_reset',
                        'outdoor'}


def test_the_camera_is_not_reset_unless_asked(nodes):
    assert params_of(nodes['camera'])['initial_reset'] is False


def test_camera_reset_reaches_the_driver_as_a_bool():
    # The watchdog passes camera_reset:=true on the command line, a string.
    module = load_perception_module()
    context = LaunchContext()
    context.launch_configurations['camera_reset'] = 'true'
    from launch.substitutions import LaunchConfiguration
    camera = module.perception_nodes('848x480x30', 0.06, 'base_footprint',
                                     LaunchConfiguration('camera_reset'))[0]
    (evaluated,) = evaluate_parameters(context, camera.parameters)
    assert evaluated['initial_reset'] is True


def test_a_dead_container_ends_the_bring_up():
    # The perception watchdog restarts the bring-up when it exits.
    module = load_perception_module()
    handlers = [
        e.event_handler for e in module.generate_launch_description().entities
        if isinstance(e, RegisterEventHandler)
    ]
    assert any(isinstance(h, OnProcessExit) for h in handlers)


REGISTERED = {
    'realsense2_camera': 'realsense2_camera::RealSenseNodeFactory;lib/librealsense2_camera.so',
    'realsense_splitter': 'nvblox::RealsenseSplitterNode;lib/librealsense_splitter_component.so',
    'isaac_ros_visual_slam': 'nvidia::isaac_ros::visual_slam::VisualSlamNode;lib/libvisual_slam_node.so',
    'nvblox_ros': 'nvblox::NvbloxNode;lib/libnvblox_ros_lib.so',
}


def lookup_in(registered):
    def lookup(resource_type, package):
        assert resource_type == 'rclcpp_components'
        if package not in registered:
            raise LookupError(package)
        return registered[package], '/fake/prefix'
    return lookup


def test_every_composable_node_found_in_the_ament_index_is_no_problem(nodes):
    module = load_perception_module()
    assert module.missing_components(nodes.values(), LaunchContext(), lookup_in(REGISTERED)) == []


def test_a_package_or_plugin_missing_from_the_ament_index_is_named(nodes):
    module = load_perception_module()
    registered = dict(REGISTERED)
    del registered['realsense_splitter']
    registered['nvblox_ros'] = 'nvblox::SomethingElse;lib/libnvblox_ros_lib.so'
    assert module.missing_components(nodes.values(), LaunchContext(), lookup_in(registered)) == [
        'realsense_splitter is not in the ament index',
        'nvblox_ros does not register nvblox::NvbloxNode',
    ]


def test_the_component_check_runs_before_anything_starts():
    module = load_perception_module()
    assert isinstance(module.generate_launch_description().entities[0], OpaqueFunction)


def test_composable_nodes_are_defined_in_exactly_one_file():
    defining = sorted(
        f.name for f in LAUNCH_DIR.glob('*.launch.py')
        if 'ComposableNode(' in f.read_text()
    )
    assert defining == ['perception.launch.py']


def test_launch_directory_holds_only_the_known_launches():
    names = sorted(f.name for f in LAUNCH_DIR.glob('*.launch.py'))
    assert names == ['l2_record.launch.py', 'l2_test.launch.py', 'perception.launch.py',
                     'perception_only.launch.py', 'rccarauto.launch.py', 'ui.launch.py']


def test_the_goal_relay_holds_goals_in_map():
    # ADR-0002 (superseding ADR-0001): Goals live in map.
    text = (LAUNCH_DIR / 'rccarauto.launch.py').read_text()
    relay = text[text.index('goal_pose_relay_node = Node('):]
    relay = relay[:relay.index('\n    )\n')]
    assert "'global_frame': 'map'," in relay
