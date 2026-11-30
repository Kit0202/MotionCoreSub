"""Long-duration real contact holds, plus pause/resume and release after holding."""
import numpy as np
import pytest
from backend.pickup_controller import PickupController


def local_can(demo):
    rotation=demo.data.xmat[demo.hand].reshape(3,3)
    return rotation.T@(demo.data.xpos[demo.can_body]-demo.data.xpos[demo.hand])


@pytest.mark.parametrize('kind',['cola','tuna','100plus','pepsi'])
def test_holds_can_for_sixty_seconds_then_releases(kind):
    c=PickupController(auto_start=False,viewer=False)
    try:
        c.select_can(kind)
        for _ in range(1000):c.step()
        assert c.execute_action('GRAB')['success']
        for _ in range(9005):c.step()
        assert c.status=='HOLDING',c.get_status()
        assert c.demo.model.opt.noslip_iterations==2
        local=local_can(c.demo);target=c.demo.wrist_target.copy()
        for tick in range(30000):
            c.step()
            assert c.status=='HOLDING',(kind,tick,c.get_status())
            if tick%25==0:
                contact=c.demo.hand_contacts()
                assert contact['opposing'] and contact['thumb']>.05 and contact['fingers']>.05
                assert contact['table']==0
                assert np.linalg.norm(local_can(c.demo)-local)<.008
                assert not c.get_telemetry()['fallen']
        # STOP must keep carrying the can, not enter the release phase.
        assert c.execute_action('STOP')['success']
        for _ in range(1500):c.step()
        assert c.get_status()['holding']
        np.testing.assert_array_equal(c.demo.wrist_target,target)
        assert c.execute_action('PLACE')['success']
        assert c.demo.model.opt.noslip_iterations==2
        for _ in range(20000):
            c.step()
            if c.status in {'READY','ERROR','FALLEN'}:break
        assert c.status=='READY',(c.message,c.demo.place_phase,c.demo.place_age)
        assert c.demo.hand_contacts()['table']>1.
        assert not c.get_status()['holding']
        assert c.demo.model.neq==c.demo.model.nmocap==0
        assert not np.any(c.demo.data.xfrc_applied)
    finally:c.shutdown()


def test_stop_during_verification_retains_grip_and_resume_uses_motion_solver():
    c=PickupController(auto_start=False,viewer=False)
    try:
        c.execute_action('GRAB')
        for _ in range(8005):c.step()
        assert c.status=='GRABBING' and c.get_status()['holding']
        clock=c._clock
        c.execute_action('STOP')
        assert c.demo.model.opt.noslip_iterations==2
        for _ in range(15000):c.step()
        assert c._clock==clock and c.get_status()['holding']
        assert c.execute_action('RESUME')['success']
        assert c.demo.model.opt.noslip_iterations==0
        for _ in range(1100):c.step()
        assert c.status=='HOLDING'
        c.execute_action('RESET')
        assert c.demo.model.opt.noslip_iterations==0
        assert c.demo.wrist_target is None
    finally:c.shutdown()
