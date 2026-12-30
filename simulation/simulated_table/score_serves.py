"""Print the score of the arm at the table, from the simulator's own record.

Needs only the standard library, so that it also runs in the container of the simulator:

    python -m simulated_table.score_serves results/ball_at_table.jsonl
"""

import argparse
import json
from pathlib import Path
from statistics import median

from simulated_table.scoring import count_results, newest_run, score_serve


def line(score):
    where = ''
    if score.landing and score.hit:
        x, y = score.landing
        where = f'at ({x:.2f}, {y:.2f})'
    if score.returned:
        where += f', {100 * score.off_middle_m:.0f} cm from the middle of the other half'
    touched = '  table touched' if score.table_touched else ''
    if score.rally > 1:
        touched += f'  rally of {score.rally} hits'
    return f'{score.serve:5}  {score.result:28}{where:58}{touched}'.rstrip()


def summary(scores):
    lines = [f'{count:5}  {result}' for result, count in count_results(scores).most_common()]
    lines.append(f'{sum(score.table_touched for score in scores):5}  touched the table')
    off = [100 * score.off_middle_m for score in scores if score.returned]
    if off:
        lines.append(f'Returned balls landed {median(off):.1f} cm (median) from the middle.')
    longest = max((score.rally for score in scores), default=0)
    if longest > 1:
        lines.append(f'The longest rally had {longest} hits.')
    return '\n'.join([f'Of {len(scores)} serves:', *lines])


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('record', type=Path)
    record = parser.parse_args().record
    records = newest_run([json.loads(text) for text in record.read_text().splitlines()])
    if any('touches' not in serve for serve in records):
        parser.error('this record is from before touches were written down')
    scores = [score_serve(serve) for serve in records]
    print('\n'.join(map(line, scores)))
    print(f'\n{summary(scores)}')


if __name__ == '__main__':
    main()
