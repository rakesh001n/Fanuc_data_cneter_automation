import json
from threading import Event

import rclpy
from datacenter_server_control.srv import HddDashboardCommand
from std_srvs.srv import Trigger
from std_msgs.msg import String

from datacenter_task_manager.hdd_dashboard_coordinator import HddDashboardCoordinator


def test_occupancy_tracks_gazebo_across_selection_and_reseating():
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'dashboard_inspection:=true'])
    node = HddDashboardCoordinator()
    try:
        node._bay_state(String(data='PLACED'))
        original = node.bay_id
        assert node.select_bay(HddDashboardCommand.Request(bay_id=17),
                               HddDashboardCommand.Response()).success
        node._bay_state(String(data='LATCHED'))
        assert json.loads(node._status())['placed_bays'] == [original]
        assert node.select_bay(HddDashboardCommand.Request(bay_id=original),
                               HddDashboardCommand.Response()).success
        node._bay_state(String(data='LATCHED'))
        assert json.loads(node._status())['placed_bays'] == []
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_dashboard_serializes_inspection_and_removal(monkeypatch):
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'dashboard_inspection:=true'])
    node = HddDashboardCoordinator()
    finish = Event()
    monkeypatch.setattr(node, '_inspect', finish.wait)
    monkeypatch.setattr(node, '_run', finish.wait)
    monkeypatch.setattr(node, '_bay_ready', lambda: True)
    monkeypatch.setattr(node, '_visible', lambda: True)
    request = HddDashboardCommand.Request(bay_id=1)
    try:
        assert node.reserve_manual_move()
        assert not node.inspect(Trigger.Request(), Trigger.Response()).success
        assert not node.prepare(request, HddDashboardCommand.Response()).success
        node.finish_manual_move(False)
        assert node.inspect(Trigger.Request(), Trigger.Response()).success
        assert not node.reserve_manual_move()
        assert not node.prepare(request, HddDashboardCommand.Response()).success
        assert not json.loads(node._status())['can_prepare']
        finish.set()
        node.worker.join(2)
        finish.clear()
        assert node.prepare(request, HddDashboardCommand.Response()).success
        assert not node.reserve_manual_move()
        assert not node.inspect(Trigger.Request(), Trigger.Response()).success
        assert not json.loads(node._status())['can_inspect']
        finish.set()
        node.worker.join(2)
        assert node.reserve_manual_move()
        node.finish_manual_move(True)
        assert not node.reserve_manual_move()
        assert not node.inspect(Trigger.Request(), Trigger.Response()).success
    finally:
        finish.set()
        if node.worker:
            node.worker.join(2)
        node.destroy_node()
        rclpy.shutdown()
