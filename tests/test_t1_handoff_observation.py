import numpy as np

from lumina.t1_handoff_observation import FrameQueue, HandoffEvidence, HandoffObserver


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
