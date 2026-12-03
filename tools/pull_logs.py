"""Copy recordings from the board over USB serial into CSV files.

Usage: python3 pull_logs.py /dev/ttyACM0 OUT_DIR [index ...]   (default: all)
"""
import os, sys, termios, time, select, json, re

port, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.HUPCL; a[3] = 0  # HUPCL: drop DTR on close, or the board blocks on Serial writes
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
buf = b""

def lines(timeout):
    global buf
    end = time.time() + timeout
    while time.time() < end:
        while b"\n" in buf:
            l, buf = buf.split(b"\n", 1)
            end = time.time() + timeout
            yield l.decode(errors="replace").rstrip("\r")
        r, _, _ = select.select([fd], [], [], 0.2)
        if r:
            try: buf += os.read(fd, 65536)
            except BlockingIOError: pass

def cmd(c):
    os.write(fd, (c + "\n").encode())

time.sleep(0.5)
cmd("s")
state = None
for l in lines(3):
    if l.startswith("{"):
        state = json.loads(l); break
logs = {l[0]: l[1] for l in state["logs"]}
want = [int(x) for x in sys.argv[3:]] or sorted(logs)
for i in want:
    cmd(f"D{i}")
    rows, name = [], None
    for l in lines(5):
        if l.startswith("BEGIN"):
            _, idx, label, n = l.split(); name = f"{i:02d}_{label}.csv"
        elif l == "END":
            break
        elif name:
            rows.append(l)
    path = os.path.join(out, name)
    open(path, "w").write("\n".join(rows) + "\n")
    print(f"{path}: {len(rows) - 1} samples")
