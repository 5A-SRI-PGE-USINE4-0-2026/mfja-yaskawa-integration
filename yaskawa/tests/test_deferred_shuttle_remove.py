import os
from concurrent.futures import Future
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[2]
SOURCE = Path(os.environ.get('MFJA_RAIL_SOURCE', ROOT))
sys.path.insert(0, str(SOURCE / 'mfja_robot_control_config/scripts'))
from room_315_kinematic_shuttle_node import Room315KinematicShuttleNode as RailNode


def test_remove_command_waits_for_in_flight_create():
    create = Future()
    shuttle = SimpleNamespace(
        entity_name='shuttle', removal_requested=False, pending_spawn=create,
        pending_visual_spawn=None, pending_visual_delete=None,
    )
    node = SimpleNamespace(
        shuttles=[shuttle], _shuttle_request_in_flight=RailNode._shuttle_request_in_flight,
        _remove_shuttle=Mock(), _set_shuttle_enabled=Mock(), get_logger=Mock(),
    )

    RailNode._apply_shuttle_action(node, shuttle, 'REMOVE')
    node._set_shuttle_enabled.assert_called_once_with(shuttle, False)
    assert shuttle.removal_requested
    RailNode._remove_ready_shuttles(node)
    node._remove_shuttle.assert_not_called()

    create.set_result(SimpleNamespace(success=True))
    RailNode._remove_ready_shuttles(node)
    node._remove_shuttle.assert_called_once_with(shuttle)
    assert not shuttle.removal_requested
