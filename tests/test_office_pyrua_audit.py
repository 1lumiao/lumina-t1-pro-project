from time import perf_counter
from types import SimpleNamespace

import pytest

from sim_nav.office_pyrua_trial import OfficeTrial


@pytest.mark.parametrize('case', ['verified', 'printer_first', 'contradictory_report', 'tray'])
def test_isaac_office_acceptance_requires_order_matching_report_and_arm_contact(case):
    trial = OfficeTrial.__new__(OfficeTrial)
    trial.args = SimpleNamespace(engine='isaac', door='open', backend='mailbox',
                                 arm_skill=case != 'tray', minimum_room_span_m=0.)
    trial.props = SimpleNamespace(door_status=lambda: 'open', blue_box_on_printer=lambda: True,
                                  bag_status=lambda: {'location': 'recipient'})
    trial.station = 'meeting_dropoff'
    trial.start_pose = (0., 0., 0.)
    trial.visits = ['reception', 'printer', 'meeting_door', 'meeting_dropoff']
    trial.decisions = []
    trial.carried_after_navigation = [True] * 3
    trial.arm_ready = trial.received = trial.delivered = True
    trial.notes = {'blue_box': {'state': 'present'}, 'meeting_door': {'state': 'open'}}
    trial.film = SimpleNamespace(steps=1, sim_start=0, start=perf_counter())
    trial.scene = SimpleNamespace(data=SimpleNamespace(time=1), contact_reports=[], human_clearance_limit_m=.2)

    def goto(station):
        return dict(action='goto', station=station, status='reached', stopped=True, actual_pose=(1., 1., 0.),
                    nearest_person={'gap_m': .5})

    trial.history = [
        goto('reception'), dict(action='extend_arm', station='reception', ok=True),
        dict(action='receive_bag', station='reception', ok=True,
             receipt={'grip': {'contact': {'bag_collider': 'HandleBridge'}}}),
        goto('printer'), dict(action='note', station='printer', subject='blue_box', state='present'),
        goto('meeting_door'), dict(action='note', station='meeting_door', subject='meeting_door', state='open'),
        goto('meeting_dropoff'), dict(action='deliver_bag', station='meeting_dropoff', ok=True),
        dict(action='report', station='meeting_dropoff', blue_box='present', meeting_door='open', text='蓝盒还在。'),
    ]
    if case == 'printer_first':
        trial.history[:5] = trial.history[3:5] + trial.history[:3]
    elif case == 'contradictory_report':
        trial.history[-1].update(blue_box='missing', text='蓝盒不在。')
    elif case == 'tray':
        trial.history[2]['receipt'] = {'robot_support': 'tipping_tray'}
    result = trial.evaluate('finished')
    if case == 'verified':
        assert result['status'] == 'passed'
    else:
        failed_check = {'printer_first': 'surveyed_printer_on_route', 'contradictory_report': 'reported_blue_box',
                        'tray': 'physical_arm_transfer'}[case]
        assert result['status'] == 'incomplete' and result['checks'][failed_check] is False
