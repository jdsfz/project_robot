"""Pure evidence checks on the same in-flight return across a simulated network loss."""


def verify(rows, commands, goal_map):
    names = ('online_return', 'offline_return', 'restored_return', 'arrived', 'home')
    marks = [r for r in rows if r['event'] in names]
    if [r['event'] for r in marks] != list(names):
        return False
    online, offline, restored, arrived, home = marks
    claims = [r for r in commands if r['event'] == 'claim']
    if [c['point'] for c in claims] != ['handover', 'base']:
        return False
    mid = online['mid']
    nav = online['goal']
    if not mid or not nav or not online['session']:
        return False
    if goal_map.get((claims[-1]['goal'], online['session'])) != {nav}:
        return False
    if not all(c['mid'] == mid and c['session'] == online['session'] for c in claims):
        return False
    if any(a['mono'] >= b['mono'] for a, b in zip(marks, marks[1:])):
        return False
    if any(r['decision'].get('internet_ok') is not expected
           for r, expected in zip(marks[:3], (True, False, True))):
        return False
    if restored['mono'] - offline['mono'] < .79 or home['mono'] - arrived['mono'] < 6.99:
        return False
    for r in rows[rows.index(online):]:
        if r['mid'] != mid or r['session'] != online['session'] or r.get('valid') is not True:
            return False
        if r.get('goal') != nav:
            return False
        if offline['mono'] <= r['mono'] < restored['mono'] and r['decision'].get('internet_ok') is not False:
            return False
        if r['mono'] >= restored['mono'] and r['decision'].get('internet_ok') is not True:
            return False
        if restored['mono'] < r['mono'] < arrived['mono']:
            if r['phase'] not in ('moving', 'await_stop', 'completed') or r['nav'] not in (1, 2):
                return False
        if r['mono'] <= restored['mono']:
            if r['phase'] != 'moving' or r['nav'] != 1:
                return False
        if r['mono'] >= arrived['mono']:
            if (r['phase'] != 'completed' or r['nav'] != 2 or not abs(r['speed']) < .02
                    or not abs(r['v']) < .02 or not abs(r['turn']) < .05 or not abs(r['w']) < .05):
                return False
    return all(r['speed'] > .02 for r in marks[:3])
