import numpy as np
import pytest

from morai_merge.stopped_lead import StoppedLead


def actor(number=3, x=10., speed=0.):
    return dict(id=number, center=np.array([x, 0., 1.]), size=np.array([4., 2., 2.]),
                velocity=np.array([speed, 0.]))


def observe(watch, seconds, vehicles, complete=True):
    watch.update(round(seconds * 1e9), vehicles, complete, lambda items: next(iter(items), None))


def test_stationary_time_requires_source_progress_and_survives_id_change():
    w = StoppedLead(30.)
    observe(w, -.1, [actor(speed=.31)])
    assert w.lead is None
    for i in range(301):
        v = actor(3 if i < 100 else 19, x=10.2 if i >= 100 else 10., speed=.3 if i == 0 else .5)
        observe(w, i / 10, [v])
        observe(w, i / 10, [v])
        assert w.ready == (i == 300)
    assert w.lead['id'] == 19
    observe(w, 30.1, [actor(19, speed=1.)])
    assert w.released and not w.ready and w.elapsed == 0.


def test_dropped_unverified_ambiguous_and_disappeared_lead():
    w = StoppedLead(.3)
    observe(w, 1., [actor()])
    observe(w, 1.4, [actor()])
    assert w.ready
    observe(w, 1.5, [])
    observe(w, 1.5, [])
    assert w.misses == 1 and not w.ready
    observe(w, 1.6, [actor(4), actor(5)])
    assert w.misses == 0 and w.lead['id'] == 3 and not w.visible
    observe(w, 1.7, [], False)
    observe(w, 1.8, [actor(5)])
    assert w.ready and w.elapsed == pytest.approx(.4)
    observe(w, 3., [actor(5)])
    assert w.ready and w.elapsed == pytest.approx(.4)
    for i in range(3):
        observe(w, 3.1 + i / 10, [actor(5, x=25.)])
        assert w.released == (i == 2)
    assert w.lead is None


def test_source_rewind_discards_old_timer():
    w = StoppedLead(.25)
    for t in (2., 2.4, 1.):
        observe(w, t, [actor()])
    assert w.visible and not w.ready and w.elapsed == 0.


def test_unqualified_gap_restarts_but_qualified_lead_needs_fresh_visibility():
    w=StoppedLead(1.)
    observe(w,0.,[actor()]);observe(w,.4,[actor()])
    observe(w,1.5,[actor()])
    assert w.elapsed==0. and not w.ready
    for t in (1.9,2.3,2.5):observe(w,t,[actor()])
    assert w.ready
    observe(w,3.5,[],False)
    assert not w.ready
    observe(w,4.,[actor()])
    assert w.ready and w.elapsed==pytest.approx(1.)
    observe(w,4.1,[actor(speed=1.)])
    assert not w.ready and w.elapsed==0.
