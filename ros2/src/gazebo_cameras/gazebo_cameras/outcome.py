"""Say in words what became of a ball. For people only: the controller must not hear it."""


def outcome(contacts):
    """`contacts` are the table's own record: what the ball touched, in order, in Gazebo's axes."""
    touched = [contact['object'] for contact in contacts]
    if 'racket' not in touched:
        return 'was not hit'
    after = [c for c in contacts[touched.index('racket') + 1 :] if c['object'] != 'racket']
    if not after:
        return 'was hit, and touched nothing after that'
    first = after[0]
    # The opponent's half has negative x in Gazebo, and positive x in the table frame.
    x, y = -first['position'][0], -first['position'][1]
    if first['object'] != 'table':
        return f'was hit, and then touched the {first["object"]}'
    if x < 0:
        return 'was hit, and landed on our own half'
    return f'was hit, and landed at ({x:.2f}, {y:.2f})'
