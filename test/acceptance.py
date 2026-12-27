#!/usr/bin/env python3
"""The firmware on an emulated board against real ROS 2, using only the normal ROS action client. Exit code 0 = passed.
Usage: acceptance.py <m3|m4f|m33|f405|pc> [baud]     The simulated arm has one 30 mm bolt standing at (0.25, 0.05, 0.02)."""
import atexit, os, re, sys, time
from rig import Rig
rig = Rig(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 921600)   # before rclpy: it sets the ROS environment
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from action_msgs.msg import GoalStatus as S, GoalStatusArray
from arm_msgs.action import Pick
from unique_identifier_msgs.msg import UUID
rclpy.init(); node = Node('acceptance'); arm = ActionClient(node, Pick, '/arm/pick'); bad = []
BOLT = (0.25, 0.05, 0.02)

def faults(): return [l for n in range(1, rig.runs + 1) for l in rig.log(n) if not l.startswith('[')]
def show_faults(): [print('board log: ' + l, flush=True) for l in dict.fromkeys(faults())]
atexit.register(show_faults)                          # a crash or Ctrl-C ends here, a normal run at the bottom of this file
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

def fresh_fixture():
    # No place action yet. Start an independent simulated scene after a successful lift.
    # This resets the test process only. Never power-cycle a loaded physical arm.
    rig.power_off()
    if until(lambda: not arm.server_is_ready(), 8) is None:
        raise RuntimeError('old simulated server is still visible')
    rig.power_on()
    if not arm.wait_for_server(timeout_sec=10.0):
        raise RuntimeError('fresh simulated server did not start')

# ---- picking ----
check('ROS sees the arm', arm.wait_for_server(timeout_sec=10.0))
t = []
for _ in range(20): a = time.perf_counter(); send((0.9, 0.0, 0.02)); t.append((time.perf_counter() - a) * 1e3)
print(f'goal answer time: median {sorted(t)[10]:.1f} ms, worst of 20 {max(t):.1f} ms', flush=True)
check('out of reach is rejected at once', rejected(send((0.9, 0.0, 0.02))))
check('nonsense position is rejected', rejected(send((float('nan'), 0.0, 0.02))))
check('below table is rejected', rejected(send((0.25, 0.05, -0.01))))
check('numeric track ID is not a preset', rejected(send(BOLT, '32')))
check('unknown preset is rejected', rejected(send(BOLT, 'boltt')))
check('object name over 31 characters is rejected', rejected(send(BOLT, 'x' * 32)))
mine = UUID(uuid=list(os.urandom(16))); once = lambda: wait(arm.send_goal_async(goal((0.20, -0.10, 0.03), 'cup'), goal_uuid=mine))
r = result(once()); check('empty spot fails', bool(r) and r.status == S.STATUS_ABORTED and not r.result.success, text(r))
check('the same goal again is rejected, not carried out twice', rejected(once()))
h = send(BOLT); check('second pick while busy is rejected', bool(h) and h.accepted and rejected(send((0.20, 0.0, 0.05))))
f = h.get_result_async(); c = wait(h.cancel_goal_async()); r = wait(f)
check('cancel stops it', bool(c) and len(c.goals_canceling) == 1 and bool(r) and r.status == S.STATUS_CANCELED, text(r))
ph = []
success_handle = send(BOLT, phases=ph)
r = result(success_handle)
check('pick succeeds after cancellation', is_ok(r), text(r))
check('feedback in order', ph == [('approach', 0.1), ('descend', 0.4), ('grip', 0.7), ('lift', 0.9)], ph)
check('loaded hand refuses another pick', rejected(send(BOLT)))
check('rejection preserves previous result', is_ok(result(success_handle)))

# ---- cable pulled in the middle of a pick ----
told = []; node.create_subscription(GoalStatusArray, '/arm/pick/_action/status', lambda m: told.append(m.status_list[-1].status), qos_profile_action_status_default)
fresh_fixture()
h = send(BOLT); until(lambda: 'phase 2' in rig.log()[-1], 5); rig.cable_out(); seen = len(rig.log())
gone = until(lambda: not arm.server_is_ready(), 8); check('cable out: ROS notices', gone is not None, f'{gone or 0:.1f} s')
until(lambda: any('holding object' in l for l in rig.log()[seen:]), 5)
until(lambda: 'link lost' in rig.log()[-1], 5); rig.cable_in()
back = until(arm.server_is_ready, 8); check('cable in: ROS sees the arm again', back is not None, f'{back or 0:.1f} s')
first = lambda: next((l for up, l in zip(rig.log()[seen:], rig.log()[seen + 1:]) if 'link up' in up), ''); until(first, 2)      # what the arm did meanwhile
check('cable out: the arm finished the pick alone', 'holding object' in first(), first())
until(lambda: told[-1:] == [S.STATUS_SUCCEEDED], 2); check('cable in: the status topic says how that pick ended', told[-1:] == [S.STATUS_SUCCEEDED], told)
r = result(h); check('cable in: the result of that pick is still there', is_ok(r), text(r))
check('cable in: retained load blocks a new pick', rejected(send(BOLT)))
for fault in ('damage 1', 'lose 2'):                  # the plug bounces: one of the router's two answers in the handshake arrives damaged, or not at all
    rig.cable_out(); until(lambda: 'link lost' in rig.log()[-1], 5); rig.cable_in(fault)
    back = until(lambda: rejected(wait(arm.send_goal_async(goal(BOLT)), 0.5)), 10); check(f'cable in, {fault}: the arm answers again', back is not None, f'{back or 0:.1f} s')

# ---- board reset in the middle of a pick ----
fresh_fixture()
h = send(BOLT); until(lambda: 'phase 2' in rig.log()[-1], 5); memory = rig.log()[-1]; rig.power_off(); time.sleep(0.3); rig.power_on()
back = until(lambda: any('link up' in l for l in rig.log()), 8); check('reset: the arm reconnects', back is not None, f'{back or 0:.1f} s')
until(arm.server_is_ready, 5); r = result(h); check('reset: the lost pick is reported as unknown, not left hanging', bool(r) and not r.result.success, text(r))
r = result(send((0.20, -0.10, 0.03), 'generic'))
check('reset: generic preset reaches empty spot', bool(r) and r.status == S.STATUS_ABORTED and text(r) == 'gripper closed on nothing', text(r))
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
if bad: show_faults()
for p in rig.procs: p.kill()
os._exit(1 if bad else 0)                             # skips what atexit would do
