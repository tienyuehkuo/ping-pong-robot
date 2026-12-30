"""Say in words what became of a ball. For people only: the controller must not hear it.

`contacts` are the table's own record: what the ball touched, in order, in Gazebo's axes.
"""


def outcome(contacts, side):
    """What the robot on `side` did with a single serve."""
    touched = [contact['object'] for contact in contacts]
    if 'racket' not in touched:
        return 'was not hit'
    after = [c for c in contacts[touched.index('racket') + 1 :] if c['object'] != 'racket']
    if not after:
        return 'was hit, and touched nothing after that'
    first = after[0]
    # The table frame's x points from this robot to its opponent.
    x, y = -side * first['position'][0], -side * first['position'][1]
    if first['object'] != 'table':
        return f'was hit, and then touched the {first["object"]}'
    if x < 0:
        return 'was hit, and landed on our own half'
    return f'was hit, and landed at ({x:.2f}, {y:.2f})'


def rally(contacts, receiver):
    """How often two robots returned the ball, and why it ended. `receiver` gets the serve.

    A ball that brushes the net and still lands on the other half stays in play.
    """
    returns, hit, landed = 0, False, False
    for contact in contacts:
        what, x = contact['object'], contact['position'][0]
        if what == 'net':
            continue
        if landed:
            if what != 'racket' or contact['side'] != receiver:
                end = f'until robot {receiver:+d} did not hit it'
                break
            receiver, hit, landed = -receiver, True, False
        elif what == 'table' and receiver * x > 0:
            returns, landed = returns + hit, True
        elif what != 'racket' or contact['side'] != -receiver:  # One hit can touch twice.
            end = 'until the serve was bad'
            if hit:
                end = f'until robot {-receiver:+d} sent it to the wrong place'
            break
    else:
        end = 'and was still in play'
    return f'was returned {returns} times, {end}'
