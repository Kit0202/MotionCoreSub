"""Camera-driven conveyor pickup, loaded walking and supported placement."""
import numpy as np
import pytest
from fastapi.testclient import TestClient

pytest.importorskip('mujoco')
pytest.importorskip('torch')

from backend import server
from backend.pickup_controller import PickupController


@pytest.mark.parametrize(('kind', 'pause_walk'), [('cola', True), ('pepsi', False)])
def test_conveyor_can_walks_to_receiving_table(monkeypatch, kind, pause_walk):
    monkeypatch.setenv('MOTIONCORE_CONVEYOR', '1')
    controller = PickupController(auto_start=False, viewer=False)
    monkeypatch.setattr(server, 'create_controller', lambda: controller)
    monkeypatch.setattr('backend.pickup_controller.random.sample',
                        lambda pool, size: [kind, *[item for item in pool if item != kind]])

    with TestClient(server.app) as client:
        def action(name):
            result = client.post('/robot/action', json={'action': name}).json()
            assert result['success'], result
            return result['status']

        assert action('START_SEQUENCE') == 'FEEDING'
        for _ in range(1800):
            controller.step()
        assert controller.get_status()['status'] == 'READY'
        assert action('GRAB') == 'SCANNING'
        demo = controller.demo
        takeoff_y = float(demo.data.qpos[1])
        single_support = paused = saw_placement = False
        for _ in range(28500):
            controller.step()
            status = controller.get_status()
            assert status['status'] not in {'ERROR', 'FALLEN'}, status['message']
            if status['status'] == 'CARRYING':
                telemetry = controller.get_telemetry()
                single_support |= telemetry['leftFoot'] != telemetry['rightFoot']
                if pause_walk and not paused and telemetry['y'] < takeoff_y - .10:
                    assert action('STOP') == 'STOPPING'
                    paused = True
            elif status['status'] == 'STOPPED':
                assert status['holding']
                telemetry = controller.get_telemetry()
                assert telemetry['leftFoot'] and telemetry['rightFoot']
                for _ in range(250):
                    controller.step()
                assert action('RESUME') == 'CARRYING'
            elif status['status'] == 'PLACING' and not saw_placement:
                saw_placement = True
                assert demo.data.qpos[1] < takeoff_y - .65
                assert demo.support_geom_name == 'delivery_table'
            elif status['status'] == 'READY':
                break

        assert single_support and saw_placement and paused == pause_walk
        assert status['sortedZone'] == status['vision']['detectedCan'] == kind
        assert not status['holding']
        assert demo.data.xmat[demo.can_body, 8] > .98
        assert np.max(np.abs(demo.data.xpos[demo.can_body, :2] - demo.SORT_XY[kind])) < .018
        assert demo.delivery_support_force > 2.
        assert 'NEXT_CAN' in status['availableActions']


def test_carry_retries_once_if_robot_drifts_during_settle():
    from types import SimpleNamespace
    from unittest.mock import Mock

    from backend.carry_walk import CarryWalk

    data = SimpleNamespace(
        qpos=np.array([0., 0., .76]),
        xmat=np.eye(3).reshape(1, 9),
    )
    demo = SimpleNamespace(
        data=data, model=SimpleNamespace(opt=SimpleNamespace(timestep=.002)),
        standing=SimpleNamespace(pelvis=0), failure=None,
    )
    policy = Mock()
    walk = CarryWalk(demo, policy, [0., -.72])
    standing = Mock()
    telemetry = {'leftFoot': True, 'rightFoot': True, 'holding': True}
    data.qpos[1] = -.63
    walk.standing = standing
    walk.settle_elapsed = 1.4

    assert walk.torque(telemetry) is standing.torque.return_value
    assert walk.standing is None and walk.recentered
    assert policy.reset_gait.call_count == 2
    np.testing.assert_array_equal(walk.goal, [0., -.72])
    assert demo.failure is None

    walk.standing = standing
    walk.settle_elapsed = 1.4
    assert walk.torque(telemetry) is standing.torque.return_value
    assert 'Could not settle' in demo.failure
    assert policy.reset_gait.call_count == 2
