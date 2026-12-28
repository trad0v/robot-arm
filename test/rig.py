"""The test rig: an emulated board (or the PC build), a serial cable you can pull, and a real ROS 2 router. Logs stay in rig.dir."""
import atexit, os, random, signal, subprocess, sys, tempfile, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
QEMU = {'m3': ['-M', 'mps2-an385', '-serial', 'null'], 'm4f': ['-M', 'mps2-an386', '-serial', 'null'],
        'm33': ['-M', 'mps2-an505', '-serial', 'null'], 'f405': ['-M', 'olimex-stm32-h405']}

for s in (signal.SIGTERM, signal.SIGHUP):          # after a kill, too, atexit has to stop the router and the arm. nohup ignores SIGHUP
    if signal.getsignal(s) != signal.SIG_IGN: signal.signal(s, lambda n, _: sys.exit(128 + n))

class Rig:
    def __init__(self, variant, baud=921600):
        self.variant, self.dir, self.runs, self.procs = variant, tempfile.mkdtemp(prefix='arm_'), 0, []
        port = random.randint(20000, 40000)
        prefix = next(p for p in os.environ['AMENT_PREFIX_PATH'].split(':') if os.path.exists(p + '/lib/rmw_zenoh_cpp/rmw_zenohd'))
        self.cable = self.start('cable', [sys.executable, ROOT + '/test/cable.py', self.dir + '/board', self.dir + '/tty', str(baud)], stdin=subprocess.PIPE)
        while not os.path.lexists(self.dir + '/tty'): time.sleep(0.02)
        # the lease makes both ends notice a dead link within 2 s; the ROS default is 60 s
        listen = f'listen/endpoints=["tcp/127.0.0.1:{port}","serial/{self.dir}/tty#baudrate={baud}"];transport/link/tx/lease=2000'
        self.start('router', [prefix + '/lib/rmw_zenoh_cpp/rmw_zenohd'], env={**os.environ, 'ZENOH_CONFIG_OVERRIDE': listen})
        # settings for the ROS nodes of this test, read when rclpy starts
        os.environ['RMW_IMPLEMENTATION'] = 'rmw_zenoh_cpp'
        os.environ['ROS_DOMAIN_ID'] = '0'                     # the arm knows no other. gazebo/env.bash, for example, sets 46
        os.environ['ZENOH_CONFIG_OVERRIDE'] = f'listen/endpoints=["tcp/127.0.0.1:0"];connect/endpoints=["tcp/127.0.0.1:{port}"]'
        self.power_on()
    def start(self, name, cmd, **kw):
        p = subprocess.Popen(cmd, stdout=open(f'{self.dir}/{name}.log', 'w'), stderr=subprocess.STDOUT, **kw)
        self.procs.append(p); atexit.register(p.kill)
        return p
    def power_on(self):
        self.runs += 1
        elf = os.environ.get('ARM_ELF', f'{ROOT}/build/{self.variant}/arm.elf')      # ARM_ELF: test a binary built elsewhere, e.g. by Bazel
        wire = self.dir + '/board'
        self.board = self.start(f'board{self.runs}', [elf, wire] if self.variant == 'pc' else
            ['qemu-system-arm', '-nographic', '-monitor', 'none', *QEMU[self.variant], '-serial', f'unix:{wire},server=on,wait=on',
             '-semihosting-config', 'enable=on,target=native', '-kernel', elf])
    def power_off(self): self.board.kill(); self.board.wait()
    def cable_out(self, wire=''): self.cable.stdin.write(f'pull {wire}\n'.encode()); self.cable.stdin.flush()     # wire: see cable.py
    def cable_in(self, fault=''): self.cable.stdin.write(f'plug {fault}\n'.encode()); self.cable.stdin.flush()    # fault: see cable.py
    def log(self, run=None): return [l for l in open(f'{self.dir}/board{run or self.runs}.log').read().splitlines() if l.startswith(('[', 'FAULT')) or 'ERROR: ' in l or 'runtime error' in l]

if __name__ == '__main__':       # an emulated arm to play with: python3 test/rig.py m3
    rig = Rig(sys.argv[1] if len(sys.argv) > 1 else 'm3')
    print(f'''The arm is on. In another terminal, with ROS 2 and ros_ws/install sourced:
  export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_zenoh_cpp ZENOH_CONFIG_OVERRIDE='{os.environ['ZENOH_CONFIG_OVERRIDE']}'
  ros2 action send_goal --feedback /arm/pick arm_msgs/action/Pick '{{object: bolt, position: {{x: 0.25, y: 0.05, z: 0.02}}}}'
A bolt at x 0.20, y 0.12, z 0.02 stands under an emergency stop: the hand taps it on its way down, and the pick is aborted.
Type pull or plug (the cable), off or on (the power), log, or Ctrl-D to stop.''', flush=True)
    do = {'pull': rig.cable_out, 'plug': rig.cable_in, 'off': rig.power_off, 'on': rig.power_on, 'log': lambda: print('\n'.join(rig.log()), flush=True)}
    for line in sys.stdin: do.get(line.strip(), lambda: print('?', flush=True))()
