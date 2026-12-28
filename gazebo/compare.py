"""Compare clean host builds, including compiler startup and linking."""
from pathlib import Path
import shutil
import statistics
import subprocess
import sys
import time

import pick_trace

root, ftlc, out = map(Path, sys.argv[1:])
gcc = shutil.which('gcc')
if not gcc:
    sys.exit('Install GCC with bash install.sh before comparing.')
print(subprocess.check_output([gcc, '--version'], text=True).splitlines()[0], flush=True)
for name, source in [('pick', 'simulation/sample.c'), ('tests', 'test/arm_test.c')]:
    timings = {'gcc': [], 'ftlc': []}
    binaries = {key: out / (name + '-' + key) for key in timings}
    for i in range(12):
        for key in (['gcc', 'ftlc'] if i % 2 == 0 else ['ftlc', 'gcc']):
            exe = binaries[key]
            exe.unlink(missing_ok=True)
            cmd = [gcc if key == 'gcc' else ftlc, '-std=c11', '-O0', '-g', '-Iarm', '-Icore',
                   source, 'test/sim.c', 'arm/arm.c']
            if key == 'gcc':
                cmd.append('-lm')
            start = time.perf_counter()
            subprocess.run(cmd + ['-o', exe], cwd=root, check=True)
            if i >= 2:
                timings[key].append(1000 * (time.perf_counter() - start))
    g, f = map(statistics.median, timings.values())
    print(f'{name}, median of 10 builds including link | GCC {g:.1f} ms | FTLC {f:.1f} ms | GCC time / FTLC time {g/f:.2f}x', flush=True)
    results = [subprocess.check_output([exe], cwd=root) for exe in binaries.values()]
    if name == 'pick':
        try:
            a, b = (pick_trace.read(res.decode()) for res in results)
        except ValueError as error:
            sys.exit(f'A pick trace is damaged, {error}. Do not replay it.')
        if different := pick_trace.difference(a, b):
            sys.exit(f'Pick traces differ, {different}. Inspect compiler differences before replaying.')
        print(f'The same pick with both ({len(a)} samples).')
    else:
        checks = [[s for s in res.splitlines() if s.startswith(b'PASS ')] for res in results]
        if not checks[0] or checks[0] != checks[1] or any(b'ALL PASSED' not in res for res in results):
            sys.exit('Host checks differ or did not finish.')
        print(f'{len(checks[0])} checks passed with both. Random samples depend on the C runtime.')
