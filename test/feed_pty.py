# SPDX-License-Identifier: GPL-3.0-or-later
"""End-to-end test: feed a raw HT3 byte stream to the natively built firmware through a pty."""
import os, pty, subprocess, time, sys, tty
BIN = sys.argv[1] if len(sys.argv) > 1 else "./hosttest_bin"
LOG = sys.argv[2] if len(sys.argv) > 2 else "e2e.log"

def crc(msg):
    c = 0
    for b in msg:
        c = ((c << 1) ^ 0x19) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        c ^= b
    return c

def tele(hdr_and_data):            # appends CRC + break, like the bus does
    return list(hdr_and_data) + [crc(hdr_and_data), 0x00]

def msg24():
    d = [0]*27
    d[0] = 60                      # flow setpoint
    d[1:3] = [0x01, 0x5E]          # flow 35.0
    d[4] = 45                      # burner power
    d[5] = 0x09                    # flame (0x08) + heating mode (0x01)
    d[7] = 0x21                    # burner motor + heating pump
    d[9:11] = [0x01, 0x40]         # mixer 32.0
    d[13:15] = [0x01, 0x18]        # return 28.0
    d[17] = 0x14                   # 2.0 bar
    d[25:27] = [0x00, 0xFA]        # exhaust 25.0
    return tele([0x88, 0x00, 0x18, 0x00] + d)

def msg25():
    d = [0]*28
    d[0:2] = [0xFF, 0xCE]          # outdoor -5.0 (signed)
    d[9] = 70
    d[10:13] = [0, 0x03, 0xE8]     # 1000 burner starts
    d[13:16] = [0, 0x0E, 0xA6]     # 3750 min = 62.5 h
    return tele([0x88, 0x00, 0x19, 0x00] + d)

def msg52():
    d = [0]*17
    d[0] = 55
    d[1:3] = [0x02, 0x30]          # 56.0
    d[3:5] = [0x7D, 0x00]          # invalid (32000) -> NaN
    d[5] = 0x28                    # heating(0x08) + temp ok(0x20)
    d[7] = 0x08                    # charge pump
    return tele([0x88, 0x00, 0x34, 0x00] + d)

def msg677():                      # Cxyz HK1: room temp 21.5, setpoint 20.5 (41/2)
    d = [0]*22
    d[0:2] = [0x00, 0xD7]
    d[6] = 41
    d[11] = 3
    d[21] = 3
    return tele([0x90, 0x00, 0xFF, 0x00, 0x01, 0xA5] + d)   # 0x100+1*256+0xA5 = 677

ref1 = [0x88,0,0x18,0,0x27,0x01,0x31,0x54,0,1,3,0x20,0xC0,1,0xC5,0x80,0,1,0x2C,0xFF,0xFF,0xFF,0,0,0,0,0,0,0,0xE9,0]
ref3 = [0x90,0,0xFF,0,0,0x6F,3,2,0,0xD7,0,0xE1,0,0xD8,0,0x23,0]
polls = [0x09,0,0x89,0,0x30,0,0xB0,0,0x09,0,0x89,0]

stream = polls + msg24() + polls + msg25() + [0x20,0,0xA0,0,0x21,0,0xA1,0] + msg52() + ref1 + polls + ref3 + msg677() + polls
stream = stream * 2

master, slave = pty.openpty()
tty.setraw(slave)
link = "/tmp/ttyHT3"
if os.path.islink(link): os.remove(link)
os.symlink(os.ttyname(slave), link)
p = subprocess.Popen([BIN], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
time.sleep(1.0)
for i in range(0, len(stream), 8):          # trickle bytes like a real UART
    os.write(master, bytes(stream[i:i+8])); time.sleep(0.004)
time.sleep(2.0)
p.terminate()
out = p.stdout.read()
open(LOG, "w").write(out)
print(out)
