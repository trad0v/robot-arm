#!/usr/bin/env python3
"""A serial cable between the emulated board (a Unix socket) and a pseudo-terminal that the ROS router opens.
It delivers bytes at the real speed of the given baud rate. "pull" and "plug" on stdin work like the real thing.
"pull board" breaks only the wire that the board talks on, and "pull pc" only the other one. "plug" repairs both.
"plug damage 2" also changes one byte of the second message that then comes from the router, and "plug lose 2" swallows it.
Usage: cable.py <board socket> <tty link to create> <baud>"""
import os, pty, select, socket, sys, time, tty
sock_path, link, baud = sys.argv[1], sys.argv[2], int(sys.argv[3])
m, s = pty.openpty(); tty.setraw(m); tty.setraw(s)
os.symlink(os.ttyname(s), link)
per_byte = 10.0 / baud                                  # start bit + 8 data bits + stop bit
WIRES = 'board', 'pc'                                   # who talks on it. 0 = board to PC, 1 = PC to board
board, broken, free_at, queue = None, (), [0.0, 0.0], [[], []]
fault, left, part = '', 0, b''                           # what happens to which message, and the message so far

def with_fault(d):
    global left, part
    part += d; out = b''
    while left and 0 in part:                            # a message ends in 0. One with Zenoh data starts with 1, a serial handshake does not
        end = part.index(0) + 1
        message, part = bytearray(part[:end]), part[end:]
        left -= message[0] == 1
        if left == 0 and fault == 'lose': break
        if left == 0: message[end // 2] = message[end // 2] % 255 + 1       # another value, but never 0
        out += message
    if not left: out += part; part = b''
    return out

while True:
    if board is None:
        try: board = socket.socket(socket.AF_UNIX); board.connect(sock_path)
        except OSError: board = None; time.sleep(0.02)   # board is switched off
    now = time.monotonic()
    wait = min([q[0][0] - now for q in queue if q] + [0.02])
    ready, _, _ = select.select([sys.stdin, m] + ([board] if board else []), [], [], max(wait, 0))
    if sys.stdin in ready:
        text = os.read(0, 100).decode()
        if not text: sys.exit(0)
        word = text.splitlines()[-1].split()
        broken = () if word[0] == 'plug' else word[1:] or WIRES
        if len(word) == 3: fault, left, part = word[1], int(word[2]), b''
    for i, src in ((0, board), (1, m)):
        if src is None or src not in ready: continue
        try: d = board.recv(4096) if i == 0 else os.read(m, 4096)
        except OSError: d = b''
        if i == 0 and not d: board.close(); board = None; queue = [[], []]; break
        if left and i == 1: d = with_fault(d)
        if d and WIRES[i] not in broken:
            free_at[i] = max(free_at[i], time.monotonic()) + len(d) * per_byte
            queue[i].append((free_at[i], d))
    for i in (0, 1):
        while queue[i] and queue[i][0][0] <= time.monotonic():
            d = queue[i].pop(0)[1]
            if WIRES[i] in broken: continue
            try: os.write(m, d) if i == 0 else (board and board.sendall(d))
            except OSError: pass
