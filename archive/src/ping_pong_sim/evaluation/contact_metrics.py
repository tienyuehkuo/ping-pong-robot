"""Independent contact/landing metrics shared by viewers and offline commands."""

import numpy as np


def metrics(clip, goal):
    ct = clip['contact_time']
    events = clip['environment_contacts']
    pre = [e for e in events if ct is None or e['time'] < ct]
    post = [e for e in events if ct is not None and e['time'] >= ct]
    landing = next((e for e in post if e['object'] == 'table'), None)
    stop = landing['time'] if landing else float(clip['times'][-1])
    net = any(e['object'] == 'net' and e['time'] <= stop for e in post)
    hit = clip['outgoing'] is not None
    clean = bool(hit and landing and landing['position'][0] < 0 and not net and not pre)
    error = (
        None
        if landing is None
        else float(np.linalg.norm(np.array(landing['position'])[:2] - goal.position[:2]))
    )
    return dict(
        hit=hit,
        clean_return=clean,
        landing=landing,
        landing_error=error,
        net_before_landing=net,
        pre_hit_environment=pre,
        within10=bool(clean and error <= 0.1),
        within20=bool(clean and error <= 0.2),
        within30=bool(clean and error <= 0.3),
    )
