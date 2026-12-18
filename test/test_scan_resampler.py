import math

from startover.scan_resampler_node import resample


def test_any_beam_count_gives_fixed_size():
    for n in (397, 398, 400, 401, 402):
        r, i = resample(-math.pi, 2 * math.pi / n, [1.0] * n, [], 360)
        assert len(r) == 360 and len(i) == 360


def test_nearest_beam_is_copied_not_invented():
    n = 400
    ranges = [float(k) for k in range(n)]
    r, _ = resample(0.0, 2 * math.pi / n, ranges, [], 360)
    assert set(r) <= set(ranges)
    assert r[0] == 0.0
    assert r[180] == 200.0          # half a turn = beam n/2


def test_empty_or_degenerate_scan_is_skipped():
    assert resample(0.0, 0.01, [], [], 360) is None
    assert resample(0.0, 0.0, [1.0], [], 360) is None
