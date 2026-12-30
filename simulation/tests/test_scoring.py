"""What counts as a returned serve."""

import pytest

from simulated_table.scoring import count_results, newest_run, score_serve


def touch(start, *things, x=0.0, y=0.0):
    return dict(things=sorted(things), start=start, end=start, place=[x, y, 0.0])


FIRST_BOUNCE = touch(0.2, 'ball', 'table', x=1.1)
SERVED = touch(0.5, 'ball', 'table', x=-0.4)
HIT = touch(0.8, 'ball', 'racket', x=-0.99)


def score(*touches):
    """Score a serve after its first bounce, on the server's half."""
    return score_serve(dict(serve=7, touches=[FIRST_BOUNCE, *touches]))


@pytest.mark.parametrize(
    'touches, result',
    [
        ([SERVED, HIT, touch(1.3, 'ball', 'table', x=0.7)], 'returned'),
        ([SERVED, HIT, touch(1.0, 'ball', 'net'), touch(1.3, 'ball', 'table', x=0.2)], 'returned'),
        ([SERVED, touch(1.0, 'ball', 'table', x=-1.2)], 'missed'),
        ([SERVED], 'missed'),
        ([], 'serve was a fault'),  # It never came to the robot's half.
        ([touch(0.4, 'ball', 'table', x=0.3), SERVED], 'serve was a fault'),
        ([SERVED, HIT, touch(1.2, 'ball', 'table', x=-0.3)], 'hit, landed on own half'),
        ([SERVED, HIT, touch(1.5, 'ball', 'floor', x=2.0)], 'hit, landed off the table'),
        # Too early or too late does not count.
        ([touch(0.3, 'ball', 'racket'), SERVED, touch(1.0, 'ball', 'table', x=-1.2)], 'missed'),
        (
            [
                SERVED,
                touch(1.0, 'ball', 'table', x=-1.2),
                touch(1.1, 'ball', 'racket'),
                touch(1.6, 'ball', 'table', x=0.7),
            ],
            'missed',
        ),
        # The arm itself hit it, or the racket's touch was not noted.
        ([SERVED, touch(1.3, 'ball', 'table', x=0.7)], 'came back without the racket'),
    ],
)
def test_the_result_of_a_serve(touches, result):
    assert score(*touches).result == result
    assert score(*touches[::-1]).result == result  # The order of the notes does not matter.
    assert score(*touches).returned == (result == 'returned')


def test_where_a_returned_ball_landed():
    returned = score(SERVED, HIT, touch(1.3, 'ball', 'table', x=0.685, y=-0.03))
    assert returned.landing == (0.685, -0.03)
    assert returned.off_middle_m == pytest.approx(0.03)
    assert score(SERVED, HIT).off_middle_m is None


@pytest.mark.parametrize('part', ['racket', 'ur'])
def test_the_table_is_touched_by_the_racket_or_the_arm_but_not_by_the_ball(part):
    assert not score(SERVED, HIT).table_touched
    assert score(SERVED, touch(0.7, part, 'table'), HIT).table_touched


def test_only_the_newest_run_counts():
    records = [dict(serve=serve) for serve in (0, 1, 2, 0, 1)]
    assert newest_run(records) == records[3:]
    assert newest_run(records[:3]) == records[:3]
    assert newest_run([]) == []


def test_the_results_are_counted():
    scores = [score(SERVED), score(SERVED), score(SERVED, HIT, touch(1.3, 'ball', 'table', x=0.7))]
    assert count_results(scores) == {'missed': 2, 'returned': 1}


def test_a_rally_counts_the_hits_until_it_is_over():
    back = touch(1.6, 'ball', 'racket', x=0.99)
    late = touch(2.4, 'ball', 'racket', x=-0.99)
    touches = [FIRST_BOUNCE, SERVED, HIT, touch(1.3, 'ball', 'table', x=0.7), back, late]
    assert score_serve(dict(serve=0, touches=touches, over_at=2.1)).rally == 2
    assert score(SERVED).rally == 0


def test_a_serve_must_bounce_on_the_servers_half_first():
    assert score_serve(dict(serve=0, touches=[SERVED, HIT])).result == 'serve was a fault'
