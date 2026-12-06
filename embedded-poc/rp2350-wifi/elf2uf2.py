#!/usr/bin/env python3
"""ELF -> UF2 for the RP2350 (ARM secure image, family 0xe48bff59): the flash bytes from 0x10000000, 256 bytes a block."""
import struct, subprocess, sys, tempfile, os
elf, out = sys.argv[1], sys.argv[2]
with tempfile.TemporaryDirectory() as d:
    b = os.path.join(d, "img.bin")
    # only the sections in flash: objcopy -O binary pads from the lowest address, so drop the RAM ones. `.data` goes in at its load address (flash, after
    # `.rodata`): the statics' initial values, copied to RAM at boot. Left out until 2026-12-06, so a static's initial value was whatever an older image had left
    # there, and a `RefCell`'s borrow flag came up "already borrowed" (two panics, the first borrow of `config::CFG` and of `ft8::CORE0_OSD`)
    subprocess.check_call(["llvm-objcopy", "-O", "binary", "--only-section=.vector_table", "--only-section=.start_block", "--only-section=.ramfunc",
                           "--only-section=.text", "--only-section=.bi_entries", "--only-section=.rodata", "--only-section=.end_block", "--only-section=.data", elf, b])
    data = open(b, "rb").read()
BASE, FAMILY = 0x10000000, 0xE48BFF59
n = (len(data) + 255) // 256
with open(out, "wb") as f:
    for i in range(n):
        chunk = data[i * 256:(i + 1) * 256].ljust(256, b"\0")
        hdr = struct.pack("<IIIIIIII", 0x0A324655, 0x9E5D5157, 0x00002000, BASE + i * 256, 256, i, n, FAMILY)
        f.write(hdr + chunk + b"\0" * (476 - 256) + struct.pack("<I", 0x0AB16F30))
print(f"{out}: {len(data)} bytes, {n} blocks")
