"""Separate RGB-D and TF callbacks must be serviced before slow inference."""
import sys
from types import SimpleNamespace

import pytest
from lumina import t1_native_navigation as navigation


@pytest.fixture
def delayed_tf(monkeypatch):
    class TransformException(Exception):
        pass
    monkeypatch.setitem(sys.modules, 'rclpy.time', SimpleNamespace(Time=lambda **kw: kw['nanoseconds']))
    monkeypatch.setitem(sys.modules, 'tf2_ros', SimpleNamespace(TransformException=TransformException))
    clock = [0.]
    monkeypatch.setattr(navigation.time, 'monotonic', lambda: clock[0])
    def build(ready_after=0., cancelled=False):
        nav = navigation.FactoryNavigation.__new__(navigation.FactoryNavigation)
        calls, spins = [], []
        origin = object()
        def lookup(parent, child, stamp):
            calls.append((parent, child, stamp))
            if clock[0] < ready_after:
                raise TransformException('Requested image is newer than buffered TF')
            return SimpleNamespace(transform=origin)
        def spin(duration):
            spins.append(duration)
            clock[0] += duration
        nav.tf = SimpleNamespace(lookup_transform=lookup)
        nav.robot = SimpleNamespace(spin=spin, cancelled=lambda: cancelled)
        return nav, origin, calls, spins
    return build


def test_wait_drains_callbacks_and_preserves_exact_image_stamp(delayed_tf):
    nav, origin, calls, spins = delayed_tf(.06)
    assert nav.capture_origin(123456, wait_seconds=1.) is origin
    assert spins and all(call == ('map', 'base_link', 123456) for call in calls)
    assert nav.last_origin_error is None


def test_available_transform_has_no_added_wait(delayed_tf):
    nav, origin, calls, spins = delayed_tf()
    assert nav.capture_origin(123456, wait_seconds=1.) is origin
    assert len(calls) == 1 and not spins


def test_missing_transform_does_not_substitute_latest_or_identity(delayed_tf):
    nav, _, calls, spins = delayed_tf(2.)
    assert nav.capture_origin(123456, wait_seconds=.1) is None
    assert sum(spins) == pytest.approx(.1)
    assert all(call[2] == 123456 for call in calls)
    assert 'newer' in nav.last_origin_error


def test_cancel_interrupts_transform_wait(delayed_tf):
    nav, _, _, spins = delayed_tf(2., cancelled=True)
    with pytest.raises(InterruptedError):
        nav.capture_origin(123456, wait_seconds=1.)
    assert not spins
