"""Headless ARDF demo: start both upstream masters, then check what they did.

Usage: run_demo.py both         (default: robot and edge in one container)
       run_demo.py edge|local   (one host each, see run_two_hosts.sh)
"""
import itertools
import json
import os
import re
import signal
import subprocess  # nosec B404
import sys
import threading
import time

EDGE_SPEED = os.environ.get('ARDF_EDGE_SPEED', '4')
ADAPT_S = float(os.environ.get('ARDF_ADAPT_SECONDS', '90'))
LIMIT_S = float(os.environ.get('ARDF_LIMIT_SECONDS', '900'))
LINES = []
STOPPED = [0.0]


def pump(tag, proc):
    for line in proc.stdout:
        LINES.append((time.time(), tag, line.rstrip()))
        print(f'[{tag}] {line.rstrip()[:300]}', flush=True)


def launch(which):
    speed = EDGE_SPEED if which == 'edge' else '1'
    env = dict(os.environ, ARDF_HOST=which, ARDF_SPEED=speed,
               PYTHONUNBUFFERED='1')
    proc = subprocess.Popen(  # nosec B603 B607
        ['ros2', 'run', 'controller', which], env=env, text=True,
        errors='replace', stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        start_new_session=True)
    threading.Thread(target=pump, args=(which, proc), daemon=True).start()
    return proc


def seen(text):
    return any(text in line for _, _, line in LINES)


def stop(procs):
    for proc in procs:
        for sig in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            time.sleep(3)


def brute_force():
    """Optimum of the README model on the profile ARDF itself measured."""
    def load(name):
        with open(f'data/{name}.txt', encoding='utf-8') as file:
            return json.load(file)
    et = (load('et_local'), load('et_edge'))
    same, ltoe, etol = load('ct_same'), load('ct_ltoe'), load('ct_etol')
    n = len(et[0])
    print('[demo] profile et_local ms', [round(v * 1000, 1) for v in et[0]])
    print('[demo] profile et_edge  ms', [round(v * 1000, 1) for v in et[1]])
    for name, mat in (('same', same), ('ltoe', ltoe), ('etol', etol)):
        print(f'[demo] profile ct_{name} ms',
              [round(mat[i][i + 1] * 1000, 1) for i in range(n - 1)])

    def cost(free):
        place = [0, *free, 0]
        total = sum(et[place[i]][i] for i in range(n))
        for i in range(n - 1):
            mat = same
            if place[i] != place[i + 1]:
                mat = ltoe if place[i] < place[i + 1] else etol
            total += mat[i][i + 1]
        return total
    return cost, min(itertools.product((0, 1), repeat=n - 2), key=cost)


def report(crashed):
    results = [json.loads(line.split('result:')[1]) for _, _, line in LINES
               if line.startswith('result:')]
    values = [line.split('=')[1].strip() for _, _, line in LINES
              if line.startswith('Total Value =')]
    if not results:
        print('[demo] RESULT: FAIL (no placement was computed)')
        return 1
    cost, best = brute_force()
    first = tuple(results[0])
    print(f'[demo] initial placement (0=robot, 1=edge) {first}, '
          f'solver value {values[0]} s, model cost '
          f'{cost(first) * 1000:.1f} ms; brute force {best} '
          f'{cost(best) * 1000:.1f} ms; all on robot '
          f'{cost((0,) * len(best)) * 1000:.1f} ms')
    print(f'[demo] {len(results)} rounds, placements in order: '
          f'{[key for key, _ in itertools.groupby(results)]}, '
          f'rounds without objective: {values.count("None")}')
    begin = next((t for t, _, line in LINES
                  if 'Initialization Deployment Completed' in line), None)
    replies = {}
    late = []
    for when, _, line in LINES:
        match = re.search(r'RESPONSE hosts=(\w+) ms=([\d.]+)', line)
        if match and begin is not None and when > begin:
            replies.setdefault(match.group(1), []).append(
                float(match.group(2)))
            if when > STOPPED[0] - 60:
                late.append(float(match.group(2)))
    for hosts, times in replies.items():
        print(f'[demo] measured response hosts={hosts} n={len(times)} '
              f'median={sorted(times)[len(times) // 2]:.1f} ms')
    alive = [line for when, _, line in LINES
             if 'RESPONSE' in line and STOPPED[0] - 15 < when]
    print(f'[demo] responses in the last 15 s: {len(alive)}')
    wanted = 'l' + ''.join('le'[x] for x in first) + 'l'
    checks = {
        'initial placement is optimal': cost(first) <= cost(best) + 1e-6,
        'initial placement was really deployed': wanted in replies,
        'an adaptive round completed': len(results) > 1,
        'every round had an objective': 'None' not in values,
        'chain still delivers at the end': bool(alive),
        'no Python exception': not crashed,
    }
    if os.environ.get('ARDF_EXPECT_GAIN') and late and wanted in replies:
        before = sorted(replies[wanted])[len(replies[wanted]) // 2]
        after = sorted(late)[len(late) // 2]
        print(f'[demo] median response: first placement {before:.1f} ms, '
              f'last 60 s {after:.1f} ms')
        checks['response improved after the link change'] = after < 0.8 * before
    for name, passed in checks.items():
        print(f'[demo] {"ok  " if passed else "FAIL"} {name}')
    passed = all(checks.values())
    print(f'[demo] RESULT: {"PASS" if passed else "FAIL"}')
    return 0 if passed else 1


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'both'
    os.makedirs('data', exist_ok=True)
    if mode == 'edge':
        launch('edge').wait()
        return 0
    procs = [launch('edge')] if mode == 'both' else []
    local = launch('local')
    procs.append(local)
    end = time.time() + LIMIT_S
    try:
        while time.time() < end and local.poll() is None:
            time.sleep(1)
            if seen('Traceback'):
                time.sleep(5)
                break
            if seen('Initialization Deployment Completed'):
                time.sleep(ADAPT_S)
                break
        STOPPED[0] = time.time()
        crashed = seen('Traceback') or local.poll() is not None
    finally:
        stop(procs)
    return report(crashed)


if __name__ == '__main__':
    sys.exit(main())
