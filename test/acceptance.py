#!/usr/bin/env python3
"""The firmware on an emulated board against real ROS 2, using only normal ROS clients. Exit code 0 = passed.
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
r = result(send((0.20, 0.12, 0.02), 'generic'))       # on its way down the hand touches the emergency stop, see test/sim.c
check('servo power is gone for 5 ms: the pick is aborted', bool(r) and r.status == S.STATUS_ABORTED and text(r) == 'joint feedback lost', text(r))
time.sleep(0.5)                                       # the arm refuses goals until its joints have answered for 20 ms
ph = []
success_handle = send(BOLT, phases=ph)
r = result(success_handle)
check('pick succeeds after cancellation and power cut', is_ok(r), text(r))
check('feedback in order', ph == [('approach', 0.1), ('descend', 0.4), ('grip', 0.7), ('lift', 0.9)], ph)
check('loaded hand refuses another pick', rejected(send(BOLT)))
check('rejection preserves previous result', is_ok(result(success_handle)))

# ---- cable pulled in the middle of a pick ----
told = []; node.create_subscription(GoalStatusArray, '/arm/pick/_action/status', lambda m: told.append(m.status_list[-1]), qos_profile_action_status_default)
fresh_fixture()
h = send(BOLT); until(lambda: 'phase 2' in rig.log()[-1], 5); rig.cable_out(); seen = len(rig.log())
gone = until(lambda: not arm.server_is_ready(), 8); check('cable out: ROS notices', gone is not None, f'{gone or 0:.1f} s')
until(lambda: any('holding object' in l for l in rig.log()[seen:]), 5)
until(lambda: 'link lost' in rig.log()[-1], 5); rig.cable_in()
back = until(arm.server_is_ready, 8); check('cable in: ROS sees the arm again', back is not None, f'{back or 0:.1f} s')
first = lambda: next((l for up, l in zip(rig.log()[seen:], rig.log()[seen + 1:]) if 'link up' in up), ''); until(first, 2)      # what the arm did meanwhile
check('cable out: the arm finished the pick alone', 'holding object' in first(), first())
ended = lambda: bool(told) and told[-1].status == S.STATUS_SUCCEEDED; until(ended, 2)
check('cable in: the status topic says how that pick ended', ended(), [s.status for s in told])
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

# ---- messages lost while the link stays up: silence says nothing about a goal. Only its own ID does (see PLAN.md, section 5) ----
def pause(s): until(lambda: False, s)
def jobs(): return len({l.split()[3] for l in rig.log() if ' job ' in l})                      # how often the arm has moved
results = node.create_client(Pick.Impl.GetResultService, '/arm/pick/_action/get_result'); results.wait_for_service(timeout_sec=5.0)
def ask(uuid):                                         # until it is answered, as the plan says
    for _ in range(6):
        r = wait(results.call_async(Pick.Impl.GetResultService.Request(goal_id=uuid)), 2)
        if r: return r
mine, lost = (UUID(uuid=list(os.urandom(16))) for _ in range(2)); before = jobs()
rig.cable_out('board'); pause(0.1); f = arm.send_goal_async(goal((0.20, -0.10, 0.03)), goal_uuid=mine)      # the arm gets the goal, but its answer and its status are lost
until(lambda: 'phase 1' in rig.log()[-1], 5); pause(0.3); rig.cable_in()
until(lambda: 'phase 3' in rig.log()[-1], 5); pause(0.05); rig.cable_out('board')                           # and so is the status when the pick ends. In between, the router has to hear the arm: it waits only 2 s
until(lambda: 'phase 6' in rig.log()[-1], 5); pause(0.2); rig.cable_in(); pause(1)
check('answer and status lost: the client hears nothing', not f.done() and mine not in [s.goal_info.goal_id for s in told] and 'phase 6' in rig.log()[-1], rig.log()[-1])
r = ask(mine); check('answer and status lost: asked for this very goal, the arm says how it ended', bool(r) and r.status == S.STATUS_ABORTED and text(r) == 'gripper closed on nothing', text(r))
check('answer and status lost: the same goal sent again is rejected, and the arm has moved once', rejected(wait(arm.send_goal_async(goal((0.20, -0.10, 0.03)), goal_uuid=mine))) and jobs() == before + 1, jobs() - before)
rig.cable_out('pc'); pause(0.1); f = arm.send_goal_async(goal((0.20, -0.10, 0.03)), goal_uuid=lost); pause(0.3); rig.cable_in()
r = ask(lost); check('goal lost: asked for it, the arm does not know it', not f.done() and bool(r) and r.status == S.STATUS_UNKNOWN and text(r) == 'unknown goal' and jobs() == before + 1, text(r))
r = result(wait(arm.send_goal_async(goal((0.20, -0.10, 0.03)), goal_uuid=lost)))
check('goal lost: sent again, it is carried out once', text(r) == 'gripper closed on nothing' and jobs() == before + 2, text(r))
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
