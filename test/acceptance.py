#!/usr/bin/env python3
"""The firmware on an emulated board against real ROS 2, using only the normal ROS action client. Exit code 0 = passed.
Usage: acceptance.py <m3|m4f|m33|f405|pc> [baud]     The simulated arm has one 30 mm bolt standing at (0.25, 0.05, 0.02)."""
import atexit, os, re, sys, time
from rig import Rig
rig = Rig(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 921600)   # before rclpy: it sets the ROS environment
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus as S
from arm_msgs.action import Pick
rclpy.init(); node = Node('acceptance'); arm = ActionClient(node, Pick, '/arm/pick'); bad = []
BOLT = (0.25, 0.05, 0.02)

def faults(): return [l for n in range(1, rig.runs + 1) for l in rig.log(n) if not l.startswith('[')]
atexit.register(lambda: [print('board log: ' + l, flush=True) for l in dict.fromkeys(faults())])     # however this ends
def check(name, ok, got=''):
    print(('PASS ' if ok else 'FAIL ') + name + (f'  [{got}]' if got not in ('', None) else ''), flush=True)
    if not ok: bad.append(name)
def wait(future, s=12.0):
    rclpy.spin_until_future_complete(node, future, timeout_sec=s)
    return future.result() if future.done() else None
def until(cond, s):                                   # seconds it took, or None
    t = time.monotonic()
    while time.monotonic() - t < s:
        rclpy.spin_once(node, timeout_sec=0.02)
        if cond(): return time.monotonic() - t
def goal(at, name='bolt'):
    g = Pick.Goal(); g.object = name; g.position.x, g.position.y, g.position.z = map(float, at)
    return g
def send(at, name='bolt', phases=None):
    return wait(arm.send_goal_async(goal(at, name), feedback_callback=(lambda m: phases.append((m.feedback.phase, round(m.feedback.progress, 1)))) if phases is not None else None))
def result(h): return wait(h.get_result_async()) if h and h.accepted else None
def is_ok(r): return bool(r) and r.status == S.STATUS_SUCCEEDED and r.result.success
def text(r): return r.result.message if r else 'no answer'
def rejected(h): return bool(h) and not h.accepted

# ---- picking ----
check('ROS sees the arm', arm.wait_for_server(timeout_sec=10.0))
ph = []; r = result(send(BOLT, phases=ph)); check('pick succeeds', is_ok(r), text(r))
check('feedback in order', ph == [('approach', 0.1), ('descend', 0.4), ('grip', 0.7), ('lift', 0.9)], ph)
check('out of reach is rejected at once', rejected(send((0.9, 0.0, 0.02))))
check('nonsense position is rejected', rejected(send((float('nan'), 0.0, 0.02))))
check('object name over 31 characters is rejected', rejected(send(BOLT, 'x' * 32)))
r = result(send((0.20, -0.10, 0.03), 'cup')); check('empty spot fails', bool(r) and r.status == S.STATUS_ABORTED and not r.result.success, text(r))
h = send(BOLT); check('second pick while busy is rejected', bool(h) and h.accepted and rejected(send((0.20, 0.0, 0.05))))
f = h.get_result_async(); c = wait(h.cancel_goal_async()); r = wait(f)
check('cancel stops it', bool(c) and len(c.goals_canceling) == 1 and bool(r) and r.status == S.STATUS_CANCELED, text(r))
r = result(send(BOLT)); check('works again after a cancel', is_ok(r), text(r))
t = []
for _ in range(20): a = time.perf_counter(); send((0.9, 0.0, 0.02)); t.append((time.perf_counter() - a) * 1e3)
print(f'goal answer time: median {sorted(t)[10]:.1f} ms, worst of 20 {max(t):.1f} ms', flush=True)

# ---- cable pulled in the middle of a pick ----
h = send(BOLT); until(lambda: 'phase 2' in rig.log()[-1], 5); rig.cable_out(); seen = len(rig.log())
gone = until(lambda: not arm.server_is_ready(), 8); check('cable out: ROS notices', gone is not None, f'{gone or 0:.1f} s')
done = until(lambda: any('holding object' in l for l in rig.log()[seen:]), 5); check('cable out: the arm finishes the pick alone', done is not None)
until(lambda: 'link lost' in rig.log()[-1], 5); rig.cable_in()
back = until(arm.server_is_ready, 8); check('cable in: ROS sees the arm again', back is not None, f'{back or 0:.1f} s')
r = result(h); check('cable in: the result of that pick is still there', is_ok(r), text(r))
r = result(send(BOLT)); check('cable in: next pick works', is_ok(r), text(r))

# ---- board reset in the middle of a pick ----
h = send(BOLT); until(lambda: 'phase 2' in rig.log()[-1], 5); memory = rig.log()[-1]; rig.power_off(); time.sleep(0.3); rig.power_on()
back = until(lambda: any('link up' in l for l in rig.log()), 8); check('reset: the arm reconnects', back is not None, f'{back or 0:.1f} s')
until(arm.server_is_ready, 5); r = result(h); check('reset: the lost pick is reported as unknown, not left hanging', bool(r) and not r.result.success, text(r))
r = result(send(BOLT)); check('reset: next pick works', is_ok(r), text(r))
f = faults(); check('no fault and no memory error', not f, f[0] if f else '')

# ---- a ROS client that sends far too much, in the middle of a pick. The memory pool of the m3 build is too small for this ----
h = send(BOLT); f = h.get_result_async(); until(lambda: 'phase 2' in rig.log()[-1], 5)
for _ in range(3): arm.send_goal_async(goal(BOLT, 'x' * 1380))
check('flood: the arm finishes the pick', until(lambda: 'phase 5' in rig.log()[-1], 5) is not None, rig.log()[-1])
back = until(lambda: rejected(wait(arm.send_goal_async(goal((0.9, 0.0, 0.02))), 0.5)), 10); check('flood: the arm answers again', back is not None, f'{back or 0:.1f} s')
r = result(h); check('flood: the result of that pick is still there', is_ok(r), text(r))
full = any('memory pool is full' in l for l in faults())
check('flood: no crash', full == (rig.variant == 'm3') and all('memory pool is full' in l for l in faults()), 'the pool was full, the link started again' if full else 'the pool was big enough')
print('memory: ' + re.sub(r'.*\| ', '', memory) + ' bytes', flush=True)
print('ALL PASSED' if not bad else f'{len(bad)} FAILED: {bad}   logs: {rig.dir}', flush=True)
for p in rig.procs: p.kill()
os._exit(1 if bad else 0)
