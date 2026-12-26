#!/usr/bin/env python3
"""A serial cable between the emulated board (a Unix socket) and a pseudo-terminal that the ROS router opens.
It delivers bytes at the real speed of the given baud rate. "pull" and "plug" on stdin work like the real thing.
Usage: cable.py <board socket> <tty link to create> <baud>"""
import os, pty, select, socket, sys, time, tty
sock_path, link, baud = sys.argv[1], sys.argv[2], int(sys.argv[3])
m, s = pty.openpty(); tty.setraw(m); tty.setraw(s)
os.symlink(os.ttyname(s), link)
per_byte = 10.0 / baud                                  # start bit + 8 data bits + stop bit
board, plugged, free_at, queue = None, True, [0.0, 0.0], [[], []]
while True:
    if board is None:
        try: board = socket.socket(socket.AF_UNIX); board.connect(sock_path)
        except OSError: board = None; time.sleep(0.02)   # board is switched off
    now = time.monotonic()
    wait = min([q[0][0] - now for q in queue if q] + [0.02])
    ready, _, _ = select.select([sys.stdin, m] + ([board] if board else []), [], [], max(wait, 0))
    if sys.stdin in ready:
        word = os.read(0, 100).decode().split()
        if not word: sys.exit(0)
        plugged = word[-1] == 'plug'
    for i, src in ((0, board), (1, m)):                  # 0 = board to PC, 1 = PC to board
        if src is None or src not in ready: continue
        try: d = board.recv(4096) if i == 0 else os.read(m, 4096)
        except OSError: d = b''
        if i == 0 and not d: board.close(); board = None; queue = [[], []]; break
        if d and plugged:
            free_at[i] = max(free_at[i], time.monotonic()) + len(d) * per_byte
            queue[i].append((free_at[i], d))
    for i in (0, 1):
        while queue[i] and queue[i][0][0] <= time.monotonic():
            d = queue[i].pop(0)[1]
            if not plugged: continue
            try: os.write(m, d) if i == 0 else (board and board.sendall(d))
            except OSError: pass
