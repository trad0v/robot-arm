"""Read and compare the traces of simulation/sample.c, which have one line for every 10 ms.

python3 pick_trace.py NEW OLD says what differs first between two of them.
"""
import math
from pathlib import Path
import sys

# How much two compilers may differ. They round the last digit in another way, which is 0.001 mm or 0.01 N.
SAME, MM, NEWTON, RAD = 0.0, 0.005, 0.015, 0.00001             # 0.00001 rad is 0.005 mm at the end of the outstretched arm
COLUMNS = (('time', SAME), ('phase', SAME), ('x', MM), ('y', MM), ('z', MM), ('opening', MM), ('force', NEWTON),
           ('yaw', RAD), ('shoulder', RAD), ('elbow', RAD), ('wrist', RAD), ('held', SAME))


def read(text):
    """All samples as rows of 12 numbers. Raises ValueError for anything that sample.c does not write."""
    rows = []
    for number, line in enumerate(text.splitlines(), 1):
        try:                                                   # float() also reads 1_000 and digits of other scripts
            row = [float(word) for word in line.split()] if set(line) <= set(' 0123456789+-.e') else []
        except ValueError:
            row = []
        if len(row) != len(COLUMNS) or not all(map(math.isfinite, row)):
            raise ValueError(f'line {number}: expected {len(COLUMNS)} finite numbers')
        time, phase, held = row[0], row[1], row[11]
        if time != 10 * number:
            raise ValueError(f'line {number}: expected the sample at {10 * number} ms')
        if phase not in (1, 2, 3, 4, 5):
            raise ValueError(f'line {number}: expected a phase from 1 to 5')
        if held not in (0, 1):
            raise ValueError(f'line {number}: expected 0 or 1 for held')
        rows.append(row)
    if not rows or rows[-1][1] != 5:
        raise ValueError('the pick has no end, which is phase 5')
    return rows


def difference(new, old):
    """What differs first between two traces, or None if they show the same pick."""
    if len(new) != len(old):
        return f'{len(new)} and {len(old)} samples'
    for p, q in zip(new, old):
        for (name, most), x, y in zip(COLUMNS, p, q):
            if not abs(x - y) <= most:
                return f'{name} at {p[0]:g} ms: {x:g} and {y:g}'
    return None


if __name__ == '__main__':
    traces = []
    for path in sys.argv[1:3]:
        try:
            traces.append(read(Path(path).read_text()))
        except (OSError, ValueError) as error:
            sys.exit(f'{path}: {error}')
    sys.exit(difference(*traces))
