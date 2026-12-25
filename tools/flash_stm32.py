#!/usr/bin/env python3
import sys, time, serial

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
BIN = sys.argv[2] if len(sys.argv) > 2 else 'bin/mag662-shell.bin'
BASE = 0x08000000

s = serial.Serial(PORT, 115200, bytesize=8, parity='E', stopbits=1, timeout=0.05)
time.sleep(0.2)
s.reset_input_buffer()

def drain(sec):
    t = time.time(); b = b''
    while time.time() - t < sec:
        b += s.read(64)
    return b

def send(b):
    s.write(b)

def read1(timeout=1.0):
    t = time.time()
    while time.time() - t < timeout:
        d = s.read(1)
        if d:
            return d
    return b''

def ack(what, timeout=1.0):
    r = read1(timeout)
    if r != b'\x79':
        raise RuntimeError(f'{what}: expected ACK, got {r.hex() or "timeout"}')

# sync: 0x79 = ACK to sync, 0x1F = NACK (already in command mode)
print('sync...', flush=True)
drain(0.3)
ok = False
for _ in range(3):
    send(b'\x7f')
    r = read1(0.6)
    if r in (b'\x79', b'\x1f'):
        ok = True
        print('sync resp', r.hex(), flush=True)
        break
if not ok:
    raise SystemExit('sync failed')

data = open(BIN, 'rb').read()

# erase pages in small batches (avoid >256-byte bridge packets)
npages = (len(data) + 127) // 128
print(f'erase {npages} pages in batches...', flush=True)
BATCH = 8
p = 0
while p < npages:
    batch = list(range(p, min(p + BATCH, npages)))
    send(b'\x44\xbb')
    ack(f'erase cmd {p}')
    body = (len(batch) - 1).to_bytes(2, 'big') + b''.join(x.to_bytes(2, 'big') for x in batch)
    cs = 0
    for x in body: cs ^= x
    send(body + bytes([cs]))
    ack(f'erase batch {p}..{batch[-1]}', timeout=5.0)
    p += len(batch)
    print(f'  erased {p}/{npages}', flush=True)
print('erased', flush=True)

print(f'writing {len(data)} bytes...', flush=True)

CHUNK = 128
off = 0
while off < len(data):
    chunk = data[off:off + CHUNK]
    send(b'\x31\xce')
    ack(f'write cmd @{off:#x}')
    addr = BASE + off
    ab = addr.to_bytes(4, 'big')
    cs = 0
    for x in ab: cs ^= x
    send(ab + bytes([cs]))
    ack(f'addr @{off:#x}')
    n = len(chunk)
    aligned = (n + 3) & ~3
    padded = chunk + b'\xff' * (aligned - n)
    pkt = bytes([aligned - 1]) + padded
    cs = 0
    for x in pkt: cs ^= x
    send(pkt + bytes([cs]))
    ack(f'data @{off:#x}')
    off += n
    if off % 2048 == 0 or off == len(data):
        print(f'  {off}/{len(data)}', flush=True)

# go 0x08000000
print('go...', flush=True)
send(b'\x21\xde')
ack('go cmd')
ab = BASE.to_bytes(4, 'big')
cs = 0
for x in ab: cs ^= x
send(ab + bytes([cs]))
ack('go addr')
print('DONE', flush=True)
s.close()
