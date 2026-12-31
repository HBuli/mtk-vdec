import sys
W, H = int(sys.argv[3]) if len(sys.argv) > 3 else 640, int(sys.argv[4]) if len(sys.argv) > 4 else 384
raw = open(sys.argv[1], "rb").read()
ysz = W * H
out = bytearray(W * H * 3 // 2)
ntx = W // 16
nty = H // 32
off = 0
for ty in range(nty):
    for tx in range(ntx):
        t = raw[off:off+512]; off += 512
        for r in range(32):
            o = (ty * 32 + r) * W + tx * 16
            out[o:o+16] = t[r*16:r*16+16]
cw = W // 2
ch = H // 2
cty = ch // 16
ctx = cw // 16
for ty in range(cty):
    for tx in range(ctx):
        t = raw[off:off+512]; off += 512
        for r in range(16):
            o = ysz + (ty * 16 + r) * cw * 2 + tx * 32
            out[o:o+32] = t[r*32:r*32+32]
open(sys.argv[2], "wb").write(out)
print("out", len(out), "consumed", off)
