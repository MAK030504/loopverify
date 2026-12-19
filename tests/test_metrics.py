import numpy as np
import pytest

from eval.metrics import (at_threshold, average_precision, max_recall_at_full_precision,
                          precision_recall_curve)

INF = float("inf")


def test_perfect_ranking():
    conf = [0.9, 0.8, 0.3, 0.1]
    y = [1, 1, 0, 0]
    assert average_precision(conf, y) == pytest.approx(1.0)
    assert max_recall_at_full_precision(conf, y) == pytest.approx(1.0)


def test_hand_computed_ap_and_mr():
    # ranking: T F T T F -> precision at each true: 1, 2/3, 3/4 ; recall steps 1/3 each
    conf = [5, 4, 3, 2, 1]
    y = [1, 0, 1, 1, 0]
    assert average_precision(conf, y) == pytest.approx((1 + 2 / 3 + 3 / 4) / 3)
    assert max_recall_at_full_precision(conf, y) == pytest.approx(1 / 3)


def test_false_first_gives_zero_mr():
    conf = [3, 2, 1]
    y = [0, 1, 1]
    assert max_recall_at_full_precision(conf, y) == 0.0
    assert average_precision(conf, y) == pytest.approx((1 / 2 + 2 / 3) / 2)


def test_ties_are_accepted_together():
    # the true and false at 2 tie: accepting either accepts both
    conf = [3, 2, 2, 1]
    y = [1, 1, 0, 1]
    thr, prec, rec = precision_recall_curve(conf, y)
    assert thr.tolist() == [3, 2, 1]
    assert prec.tolist() == pytest.approx([1.0, 2 / 3, 3 / 4])
    assert max_recall_at_full_precision(conf, y) == pytest.approx(1 / 3)
    assert average_precision(conf, y) == pytest.approx(1 / 3 * 1 + 1 / 3 * 2 / 3 + 1 / 3 * 3 / 4)


def test_unscorable_candidates_never_accepted():
    # a true loop that cannot be scored caps recall below 1
    conf = [2, 1, -INF, -INF]
    y = [1, 1, 1, 0]
    assert max_recall_at_full_precision(conf, y) == pytest.approx(2 / 3)
    assert average_precision(conf, y) == pytest.approx(2 / 3)
    r = at_threshold(conf, y, 0.0)
    assert (r["tp"], r["fp"], r["accepted"]) == (2, 0, 2)


def test_no_positives_raises_and_nan_rejected():
    with pytest.raises(ValueError):
        average_precision([1, 2], [0, 0])
    with pytest.raises(ValueError):
        average_precision([1, np.nan], [1, 0])


def test_matches_sorted_reference_on_random_data():
    rng = np.random.default_rng(0)
    for _ in range(50):
        n = int(rng.integers(5, 40))
        y = rng.integers(0, 2, n)
        if y.sum() == 0:
            y[0] = 1
        conf = rng.normal(size=n) + y  # distinct values
        # reference: walk the sorted list, add precision at each true positive
        o = np.argsort(-conf)
        tp = 0
        ap = 0.0
        for k, i in enumerate(o, 1):
            if y[i]:
                tp += 1
                ap += tp / k
        assert average_precision(conf, y) == pytest.approx(ap / y.sum())
