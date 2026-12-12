import pytest

from raphael_perception_3d.persistence import SurfaceEvidence


def test_transient_tracks_and_ray_visibility_are_distinct():
    evidence = SurfaceEvidence()
    for stamp in (0.0, 0.5, 1.0):
        evidence.observe(stamp, ['wall', 'person'], ['wall'], ['person'])
    assert evidence.persistent_voxels() == {'wall'}
    evidence.observe(2.0, [], [])
    evidence.observe(3.0, [], ['wall'])
    evidence.observe(4.0, [], ['wall'])
    assert evidence.persistent_voxels() == {'wall'}
    evidence.observe(5.0, [], ['wall'])
    assert evidence.persistent_voxels() == set()


def test_candidate_contradicted_before_promotion():
    evidence = SurfaceEvidence()
    evidence.observe(0.0, ['cart'], [])
    evidence.observe(1.0, [], ['cart'])
    for stamp in (2.0, 2.1, 2.2):
        evidence.observe(stamp, ['cart'], [])
    assert evidence.persistent_voxels() == set()
    with pytest.raises(ValueError):
        evidence.observe(2.2, ['cart'], [])
