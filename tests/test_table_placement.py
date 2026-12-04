"""Place only after measured table support; the released can must never be lifted."""
import numpy as np
import pytest
from backend.pickup_controller import PickupController


@pytest.mark.parametrize('kind',['cola','tuna','100plus','pepsi'])
def test_lowers_onto_table_before_release_and_withdraws_empty_hand(kind):
    c=PickupController(auto_start=False,viewer=False)
    try:
        c.select_can(kind)
        for _ in range(1000):c.step()
        c.execute_action('GRAB')
        for _ in range(9005):c.step()
        assert c.status=='HOLDING',c.get_status()
        assert c.execute_action('PLACE')['success']
        opened=False;max_gap=0.;descent=0.
        qvel=c.demo.model.jnt_dofadr[c.demo.model.body_jntadr[c.demo.can_body]]+2
        for _ in range(11000):
            c.step()
            assert c.status not in {'ERROR','FALLEN'},c.message
            if c.demo.place_phase=='LOWER':
                descent=max(descent,-float(c.demo.data.qvel[qvel]))
            if c.demo.place_phase=='OPEN_THUMB':opened=True
            if opened:max_gap=max(max_gap,c.demo.can_table_gap())
            if c.status=='READY':break
        assert c.status=='READY'
        events={e['phase']:e for e in c.demo.placement_events}
        release=events['OPEN_THUMB'];support=events['VERIFY_SUPPORT']
        assert release['tableForce']>=c.demo.spec.mass*9.81*.6
        assert release['gap']<.003 and release['up']>.98
        assert release['time']-support['time']>=.19
        assert descent<.1 # Slow commanded lowering, not a gravity drop.
        assert max_gap<.003 # Can stays on the table while the fingers retreat.
        empty=events['NEUTRAL_THUMB']
        assert empty['thumbForce']+empty['fingerForce']<.1
        assert empty['tableForce']>=c.demo.spec.mass*9.81*.6
        assert c.demo.data.xmat[c.demo.can_body,8]>.98
        assert c.demo.hand_contacts()['table']>c.demo.spec.mass*8
        assert c.demo.model.neq==c.demo.model.nmocap==0
        assert not np.any(c.demo.data.xfrc_applied)
    finally:c.shutdown()


def test_missing_table_never_opens_the_hand():
    c=PickupController(auto_start=False,viewer=False)
    try:
        c.execute_action('GRAB')
        for _ in range(9005):c.step()
        assert c.status=='HOLDING'
        table=c.demo.model.geom('table').id
        c.demo.model.geom_contype[table]=c.demo.model.geom_conaffinity[table]=0
        c.execute_action('PLACE')
        for _ in range(6500):
            c.step()
            if c.status in {'ERROR','FALLEN'}:break
        assert c.status=='ERROR',c.get_status()
        assert c.demo.hand_contacts()['table'] == pytest.approx(0.0)
        assert not any(e['phase']=='OPEN_THUMB' for e in c.demo.placement_events)
        thumb=c.demo.model.actuator(c.demo.arm_side+'_hand_thumb_1_joint').id
        expected=c.demo.grasp_spec.grip[1]*(1 if c.demo.arm_side=='right' else -1)
        assert c.demo.ctrl[thumb]==pytest.approx(expected)
    finally:c.shutdown()
