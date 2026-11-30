import json
from threading import Thread
from types import SimpleNamespace

import numpy as np
import pytest

from lumina.t1_handoff_observation import BAG_TRANSFER_READY, FACTS, MODEL, FrameQueue, HandoffEvidence, HandoffObserver
from lumina.t1_handoff_prompts import BAG_QUERY, FOREARM_QUERY, HAND_QUERY, HANDLE_QUERY, Detection
from lumina.t1_handoff_vision import HandoffTrack
from lumina.t1_program_perception import ProgramPerception
from tools.t1_handoff_observe import HandoffServer


def scene(held=False, hidden=False, helper=False):
    masks = {name: np.zeros((480, 640), dtype=bool)
             for name in ('bag', 'forearm', 'handle', 'helper_hand')}
    masks['forearm'][380:470, 200:290] = True
    if not hidden:
        masks['handle'][370:412, 260:302] = True
    if helper:
        masks['helper_hand'][405:470, 200:225] = True
    hands = [np.full((21, 2), [272, 398] if held else [335, 350])]
    return hands, masks, True


def test_receive_pose_requires_stable_exposed_forearm_on_requested_side():
    inputs = {}
    def observe(name, stamps, rows):
        frames = FrameQueue()
        for stamp, mask in zip(stamps, rows, strict=True):
            hands, masks, _ = scene(hidden=True)
            masks['forearm'].fill(False)
            if mask is not None:
                top, left, right = mask
                masks['forearm'][top:, left:right] = True
            inputs[stamp] = hands, masks, True
            frames.publish(stamp, stamp)
        frames.close()
        service = HandoffObserver(frames, lambda: lambda rgb, stamp: inputs[stamp],
                                  clock_ns=lambda: stamps[-1], timeout_s=2)
        return service.observe(dict(model=MODEL, step=1, run_id='run', request_id='pose',
                                    after_ns=stamps[0], facts=[name]))['facts'][name]

    for index, (mask, expected) in enumerate([
            ((380, 162, 249), True), ((451, 160, 238), False), (None, None),
            ((380, 392, 460), None)]):
        stamps = [(index * 3 + i + 1) * 100_000_000 for i in range(3)]
        assert observe('left_forearm_receive_ready', stamps, [mask] * 3) is expected
    assert observe('right_forearm_receive_ready', [1, 100000001, 200000001], [(380, 392, 460)] * 3) is True
    assert observe('left_forearm_receive_ready', [1, 100000001, 900000001], [(380, 162, 249)] * 3) is None
    assert observe('left_forearm_receive_ready', [1, 100000001, 200000001],
                   [(372, 160, 248), (379, 160, 248), (386, 160, 248)]) is True


def test_handoff_requires_continuous_independent_support_and_invalidates_occlusion():
    track = HandoffEvidence()
    assert track.update(1, *scene(held=True))['giver_released'] is False
    assert track.update(100_000_001, *scene(helper=True))['bag_supported'] is None
    for stamp in (200_000_001, 300_000_001):
        assert track.update(stamp, *scene())['bag_supported'] is None
    assert track.update(400_000_001, *scene()) == {'bag_supported': True, 'giver_released': True}
    assert track.support_since_ns == 200_000_001
    assert track.update(500_000_001, *scene(hidden=True)) == {
        'bag_supported': None, 'giver_released': None}


def test_observer_ignores_old_frames_and_replays_the_same_transport_request():
    frames = FrameQueue()
    for stamp, mode in zip(range(100_000_000, 700_000_000, 100_000_000), (0, 1, 2, 2, 2, 3)):
        frames.publish(stamp, mode)
    frames.close()
    calls = []

    def vision(rgb, stamp):
        calls.append(stamp)
        return scene(held=rgb == 1, hidden=rgb == 3)

    service = HandoffObserver(frames, lambda: vision, clock_ns=lambda: 600_000_000, timeout_s=1)
    packet = {'model': 'efficienttam-s-handoff', 'request_id': 'current', 'run_id': 'run',
              'step': 2, 'after_ns': 200_000_000, 'facts': ['giver_released', 'bag_supported']}
    result = service.observe(packet)
    assert result['facts'] == {'giver_released': True, 'bag_supported': True}
    assert result['capture_ns'] == 500_000_000 and result['valid_from_ns'] == 300_000_000
    assert service.observe(packet) == result
    assert calls == [200_000_000, 300_000_000, 400_000_000, 500_000_000]

    packet = {**packet, 'request_id': 'new', 'after_ns': 600_000_000}
    assert service.observe(packet)['facts'] == {'giver_released': None, 'bag_supported': None}


def test_no_continuity_across_a_camera_gap_or_before_the_giver_is_seen():
    track = HandoffEvidence()
    for stamp in (100_000_000, 200_000_000, 300_000_000, 400_000_000):
        assert track.update(stamp, *scene())['bag_supported'] is None
    track.update(500_000_000, *scene(held=True))
    track.update(600_000_000, *scene())
    track.update(700_000_000, *scene())
    assert track.update(1_500_000_000, *scene())['bag_supported'] is None


def delivery_scene(offset=0, hand_offset=None, *, missing=None):
    hands, masks, checked = scene()
    masks['handle'].fill(False)
    masks['handle'][370:412, 260 + offset:302 + offset] = True
    masks['bag'][402:480, 242 + offset:324 + offset] = True
    if missing:
        masks[missing].fill(False)
    hands = [] if hand_offset is None else [np.full((21, 2), [272 + hand_offset, 390])]
    return hands, masks, checked


CARRY = [(24, 24), (48, 48), (72, 72), (96, 96)]


def delivery_observer(sequence):
    frames = FrameQueue()
    for index, mask_and_hand in enumerate(sequence, 1):
        stamp = index * 100_000_000
        if mask_and_hand is not None:
            frames.publish(stamp, mask_and_hand)
    frames.close()
    modes = []

    def start(*, track_bag=False):
        modes.append(track_bag)
        return lambda rgb, stamp: delivery_scene(*rgb[:2], missing=rgb[2] if len(rgb) > 2 else None)

    return HandoffObserver(frames, start, clock_ns=lambda: len(sequence) * 100_000_000, timeout_s=1), modes


def observe_delivery(sequence):
    service, modes = delivery_observer(sequence)
    packet = {'model': MODEL, 'request_id': 'delivery', 'run_id': 'run',
              'step': 5, 'after_ns': 100_000_000, 'facts': ['bag_transferred']}
    receipt = service.observe(packet)
    assert modes == [True]
    return receipt


def test_delivery_requires_stable_support_before_grasp_and_continuous_carry_after():
    supported_then_held = [(0, None)] * 3 + [(0, 0)]
    assert observe_delivery(supported_then_held + CARRY[:-1])['facts'] == {'bag_transferred': None}
    receipt = observe_delivery(supported_then_held + CARRY)
    assert receipt['facts'] == {'bag_transferred': True}
    assert receipt['valid_from_ns'] == 600_000_000
    assert receipt['valid_through_ns'] == receipt['capture_ns'] == 800_000_000


def test_delivery_readiness_and_transfer_share_the_tracker_after_the_prompt():
    assert BAG_TRANSFER_READY not in FACTS
    sequence = [(0, None)] * 3 + [(0, 0)] + CARRY
    service, modes = delivery_observer(sequence)
    packet = {'model': MODEL, 'request_id': 'prepare', 'run_id': 'run',
              'step': 5, 'after_ns': 100_000_000, 'facts': [BAG_TRANSFER_READY]}
    prep = service.observe(packet)
    assert prep['facts'] == {BAG_TRANSFER_READY: True}
    assert prep['valid_from_ns'] == 100_000_000
    assert prep['valid_through_ns'] == prep['capture_ns'] == 300_000_000
    transfer = service.observe({**packet, 'request_id': 'transfer', 'after_ns': prep['capture_ns'],
                                'facts': ['bag_transferred']})
    assert transfer['facts'] == {'bag_transferred': True}
    assert transfer['capture_ns'] == 800_000_000
    assert modes == [True]


@pytest.mark.parametrize('sequence', [
    [(0, None)] * 2,
    [(0, None)] * 3 + [(0, None, 'bag')] * 12,
])
def test_delivery_readiness_requires_fresh_stable_bag_support(sequence):
    service, _ = delivery_observer(sequence)
    packet = {'model': MODEL, 'request_id': 'prepare', 'run_id': 'run',
              'step': 5, 'after_ns': 100_000_000, 'facts': [BAG_TRANSFER_READY]}
    assert service.observe(packet)['facts'] == {BAG_TRANSFER_READY: None}


def test_delivery_readiness_retry_cannot_reuse_an_expired_ready_frame():
    service, modes = delivery_observer([(0, None)] * 3)
    packet = {'model': MODEL, 'request_id': 'prepare', 'run_id': 'run',
              'step': 5, 'after_ns': 100_000_000, 'facts': [BAG_TRANSFER_READY]}
    assert service.observe(packet)['facts'] == {BAG_TRANSFER_READY: True}
    service.clock_ns = lambda: 1_400_000_000
    assert service.observe(packet)['facts'] == {BAG_TRANSFER_READY: None}
    assert modes == [True]


@pytest.mark.parametrize('sequence', [
    [(0, 0)] * 4 + CARRY,
    [(0, None)] * 3 + [(0, 0)] + [(24, None), (48, None), (72, None), (96, None)],
    [(0, None)] * 3 + [(0, 0)] + [(24, 24), (48, 48, 'bag'), (72, 72), (96, 96),
                                  (108, 108), (120, 120)],
    [(0, None)] * 3 + [(0, 0)] + [(24, 24), (48, 48, 'handle'), (72, 72), (96, 96),
                                  (108, 108), (120, 120)],
    [(0, None)] * 3 + [(0, 0)] + [(24, 24), (48, 48, 'forearm'), (72, 72), (96, 96),
                                  (108, 108), (120, 120)],
    [(0, None)] * 3 + [(0, 0), (24, 24), None, None, (48, 48), (72, 72), (96, 96)],
    [(0, None)] * 3 + [(0, 0)] + [(0, 0)] * 6,
], ids=['already-held', 'falls-without-hand', 'bag-occluded', 'handle-occluded', 'arm-occluded', 'camera-gap',
        'never-leaves-arm'])
def test_delivery_preserves_unknown_when_the_transfer_is_not_continuously_observed(sequence):
    assert observe_delivery(sequence)['facts'] == {'bag_transferred': None}


def test_delivery_tracker_seeds_bag_attached_to_arm_when_no_human_hand_is_visible():
    body = Detection((245, 404, 331, 479), .55, 'bag')
    handle = Detection((262, 383, 301, 429), .47, 'bag handle')
    arm = Detection((200, 379, 290, 479), .6, 'robot forearm')
    distractor = Detection((366, 399, 475, 479), .96, 'bag')
    other_handle = Detection((398, 377, 432, 422), .95, 'bag handle')
    detections = {BAG_QUERY: [distractor, body], HANDLE_QUERY: [other_handle, handle],
                  FOREARM_QUERY: [arm], HAND_QUERY: []}
    vision = SimpleNamespace(detector=lambda image, query, score, region=None: detections.get(query, []))
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    assert HandoffTrack(vision, track_bag=True).seed_boxes(rgb, [], {}) == (
        {'bag': body.box, 'handle': handle.box, 'forearm': arm.box}, True)
    assert HandoffTrack(vision).seed_boxes(rgb, [], {}) == ({'forearm': arm.box}, True)


def test_program_perception_reads_the_delivery_window_from_the_handoff_http_service(tmp_path):
    service, _ = delivery_observer([(0, None)] * 3 + [(0, 0)] + CARRY)
    with HandoffServer(0, service) as server:
        thread = Thread(target=server.serve_forever, kwargs={'poll_interval': .01}, daemon=True)
        thread.start()
        try:
            registry = tmp_path / 'data' / 'perception-models.json'
            registry.parent.mkdir()
            registry.write_text(json.dumps({MODEL: {'port': server.server_port, 'timeout_s': 2}}))
            checks = [{'model': MODEL, 'facts': {'bag_transferred': True}}]
            result = ProgramPerception(tmp_path).check(
                checks, run_id='run', step=5, target='recipient', after_ns=100_000_000,
                now_ns=service.clock_ns, cancelled=lambda: False, coherent=True)
            assert result['verified'] and result['evidence_ns'] == 800_000_000
            assert result['receipts'][0]['valid_from_ns'] == 600_000_000
        finally:
            server.shutdown()
            thread.join()
