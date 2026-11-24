import math
import struct
import subprocess
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import xacro

from pick_place.scene import (
    CUBE, DEFAULT_CONFIG, GRIPPER, JAW_JOINTS, JAW_LINKS, SHUTTLE, SHUTTLE_DECK_SIZE_XY,
    SHUTTLE_DECK_XY, cube_sdf, docked_shuttle_sdf, load_config, shuttle_box,
)


def test_cube_is_free_and_has_uniform_box_inertia():
    config = load_config(DEFAULT_CONFIG)
    model = ET.fromstring(cube_sdf(config)).find('model')
    assert model.attrib['name'] == CUBE
    assert model.findtext('static', 'false') == 'false'
    size = config['cube']['size_m']
    assert model.findtext('link/collision/geometry/box/size').split() == [str(size)] * 3
    assert model.findtext('link/visual/geometry/box/size').split() == [str(size)] * 3
    mass = config['cube']['mass_kg']
    assert math.isclose(float(model.findtext('link/inertial/inertia/ixx')), mass * size**2 / 6)


def test_contact_sensor_targets_the_converted_pad_collision(tmp_path):
    root = get_package_share_path('mfja_yaskawa_description')
    urdf = root / 'robots' / 'hc10_robot.urdf.xacro'
    doc = xacro.process_file(str(urdf), mappings={
        'gz_sim': 'true', 'gripper_description_file': str(GRIPPER),
    })
    path = tmp_path / 'with_tool.urdf'
    path.write_text(doc.toxml(), encoding='utf-8')
    sdf = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', str(path)], text=True))
    model = sdf.find('model')
    for name, joint in zip(JAW_LINKS, JAW_JOINTS, strict=True):
        assert model.find(f"./joint[@name='{joint}']").attrib['type'] == 'prismatic'
        link = model.find(f"./link[@name='{name}']")
        pad = link.findtext('sensor/contact/collision')
        assert link.find(f"./collision[@name='{pad}']") is not None
        assert link.findtext('sensor/contact/topic') == link.findtext('sensor/topic')


def test_standard_hc10_description_still_has_no_gripper():
    root = get_package_share_path('mfja_yaskawa_description')
    robot = ET.fromstring(xacro.process_file(str(root / 'robots/hc10_robot.urdf.xacro')).toxml())
    assert robot.find("./link[@name='gripper']") is None
    assert [joint.attrib['name'] for joint in robot.findall("./joint[@type='revolute']")] == [
        f'joint_{index}' for index in range(1, 7)
    ]


def test_shuttle_deck_and_cube_support_sensor():
    config = load_config(DEFAULT_CONFIG)
    shuttle = ET.fromstring(docked_shuttle_sdf()).find('model')
    assert shuttle.attrib['name'] == SHUTTLE
    assert shuttle.findtext('static') == 'true'
    center, dimensions = shuttle_box()
    assert math.isclose(center[2] + dimensions[2] / 2, 0.0785)
    assert math.isclose(center[2] - dimensions[2] / 2, -0.085)
    model = ET.fromstring(cube_sdf(config, shuttle=True)).find('model')
    assert model.findtext('link/sensor/contact/collision') == model.find('link/collision').attrib['name']


def test_shuttle_aims_at_the_center_of_the_visible_deck():
    root = get_package_share_path('mfja_3rd_floor_description') / 'models/room315_shuttle'
    mesh = (root / 'meshes/shuttle.STL').read_bytes()
    triangles = struct.unpack_from('<I', mesh, 80)[0]
    points = [
        point for index in range(triangles)
        for point in struct.iter_unpack('<3f', mesh[96 + 50 * index:132 + 50 * index])
    ]
    top = max(point[2] for point in points)
    upper_face = [point for point in points if math.isclose(point[2], top, abs_tol=1e-6)]
    visual_pose = ET.fromstring(docked_shuttle_sdf()).findtext('model/link/visual/pose')
    translations = [float(value) for value in visual_pose.split()[:2]]
    for axis, translation in enumerate(translations):
        lower = min(point[axis] for point in upper_face)
        upper = max(point[axis] for point in upper_face)
        assert math.isclose(SHUTTLE_DECK_XY[axis], (lower + upper) / 2 + translation, abs_tol=1e-6)
        assert math.isclose(SHUTTLE_DECK_SIZE_XY[axis], upper - lower, abs_tol=1e-6)
    assert load_config(DEFAULT_CONFIG)['shuttle']['deck_offset_xy_m'] == [0.0, 0.0]
