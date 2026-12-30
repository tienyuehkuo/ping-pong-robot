"""Judge what became of each serve, from what the simulator wrote down about it.

This sees the truth, so no controller may use it.
"""

from collections import Counter
from dataclasses import dataclass
import math

TABLE_LENGTH_M = 2.74
OTHER_HALF_MIDDLE = (TABLE_LENGTH_M / 4, 0.0)  # The robot plays from the side where x is negative.


@dataclass(frozen=True)
class ServeScore:
    serve: int
    fair: bool  # It bounced once on the server's half, and then on the robot's.
    hit: bool  # The racket touched the ball while it was in play.
    landing: tuple[float, float] | None  # Where the ball came down on the table next.
    table_touched: bool  # A racket or an arm touched the table.
    rally: int = 0  # How often a racket hit the ball until the rally was over.

    @property
    def returned(self):
        return self.fair and self.hit and self._over_the_net()

    @property
    def off_middle_m(self):
        """How far from the middle of the other half a returned ball landed."""
        return math.dist(self.landing, OTHER_HALF_MIDDLE) if self.returned else None

    @property
    def result(self):
        if not self.fair:
            return 'serve was a fault'
        if self.returned:
            return 'returned'
        if not self.hit:
            # Something else hit it, or the racket's sensor is silent.
            return 'came back without the racket' if self._over_the_net() else 'missed'
        return 'hit, landed on own half' if self.landing else 'hit, landed off the table'

    def _over_the_net(self):
        return self.landing is not None and self.landing[0] > 0


def score_serve(record):
    """Score one line of the simulator's record.

    A ball is in play from its bounce on the robot's half until it bounces there again.
    """
    touches = sorted(record['touches'], key=lambda touch: touch['start'])
    ball = [touch for touch in touches if 'ball' in touch['things']]
    all_bounces = [touch for touch in ball if 'table' in touch['things']]
    bounces = all_bounces[1:3]  # The first one is on the server's half.
    in_play_until = bounces[1]['start'] if len(bounces) == 2 else math.inf
    hit = bool(bounces) and any(
        'racket' in touch['things'] and bounces[0]['start'] < touch['start'] < in_play_until
        for touch in ball
    )
    return ServeScore(
        serve=record['serve'],
        fair=[touch['place'][0] < 0 for touch in all_bounces[:2]] == [False, True],
        hit=hit,
        landing=tuple(bounces[1]['place'][:2]) if len(bounces) == 2 else None,
        table_touched=any(
            'table' in touch['things'] and 'ball' not in touch['things'] for touch in touches
        ),
        rally=sum(
            'racket' in touch['things'] and touch['start'] <= record.get('over_at', math.inf)
            for touch in ball
        ),
    )


def newest_run(records):
    """The records since the simulation last started, when it counted from serve 0 again."""
    start = 0
    for index, (before, after) in enumerate(zip(records, records[1:]), 1):
        if after['serve'] <= before['serve']:
            start = index
    return records[start:]


def count_results(scores):
    return Counter(score.result for score in scores)
