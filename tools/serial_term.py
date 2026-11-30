"""Minimal serial terminal: ser.py PORT SECONDS [line to send ...]"""
import os, sys, termios, time, select
port, secs = sys.argv[1], float(sys.argv[2])
fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.HUPCL; a[3] = 0  # HUPCL: drop DTR on close, or the board blocks on Serial writes
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
sends = sys.argv[3:]
end = time.time() + secs
next_send = time.time() + 1.5
while time.time() < end:
    if sends and time.time() > next_send:
        os.write(fd, (sends.pop(0) + "\n").encode()); next_send = time.time() + 1.0
    r, _, _ = select.select([fd], [], [], 0.1)
    if r:
        try:
            sys.stdout.write(os.read(fd, 4096).decode(errors="replace")); sys.stdout.flush()
        except BlockingIOError:
            pass
