#!/usr/bin/env python3
"""vegas26 / iOS 16.7.16 (20H392): run kits/XnuPrelink/emit_prelink.py with the 20H392 Libm literal pool known.

emit_prelink.py decodes every word of each selected kext's __TEXT_EXEC as a possible PC-relative encoding and refuses
an encoding that targets something outside the selected modules. It tells constants from code only through its
catalogue of known literal pools (MATH_LITERAL_POOLS: 16-byte prefix, length and sha256 of the whole range), and that
catalogue holds the 21H461 pools. com.apple.kec.Libm of 20H392 keeps one coefficient table in __TEXT_EXEC that is not in
it (prefix 0000807f00000041..., 1224 bytes), and com.apple.kec.Libm is a prelink root (IOMobileGraphicsFamily ->
IOAVFamily -> Libm), so the scan stops on it.

This adds that one pool and runs the kit unchanged (the NX769J emit-prelink-nx769j.py pattern, re-measured for 20H392):
the range is re-derived from the kernelcache it is given and the wrapper refuses to run if any of these fail:
  - the 1224 bytes at file offset 0x1740054 hash to the recorded sha256,
  - the word before them is a ret (end of the previous function),
  - after them come only zero padding words and then stp x29,x30,[sp,#-16]! ; mov x29,sp (the next function),
  - no ret and no frame prologue inside the range.
The prefix, length and digest then enter MATH_LITERAL_POOLS, whose matching still requires the complete identity.
"""
import argparse
import hashlib
import importlib.util
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
KIT = ROOT / 'kits/XnuPrelink'

KERNELCACHE_SHA256 = '2ec297bac95bcba01046fd0148e97e7e5885c05a6c18827f39f534ba375c1221'
LIBM_POOL_FILEOFF = 0x1740054          # VA 0xfffffff005b8c054 (__PLK_TEXT_EXEC of the original kernelcache)
LIBM_POOL_SIZE = 1224
LIBM_POOL_SHA256 = '12d22dca8e3a79e476ab128f73e28f630bf902d5189ed1d5317589930c0c8622'
RET = 0xD65F03C0
PROLOGUE_PAIR = (0xA9BF7BFD, 0x910003FD)  # stp x29,x30,[sp,#-16]! ; mov x29,sp


def fail(message):
    raise SystemExit('emit-prelink-20H392: ' + message)


def load_kit():
    if not (KIT / 'emit_prelink.py').is_file():
        fail(f'{KIT}/emit_prelink.py missing; run "unixnu tree" first')
    sys.path.insert(0, str(KIT))
    spec = importlib.util.spec_from_file_location('emit_prelink', KIT / 'emit_prelink.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules['emit_prelink'] = module
    spec.loader.exec_module(module)
    return module


def verify_pool(original):
    if hashlib.sha256(original).hexdigest() != KERNELCACHE_SHA256:
        fail('this is not the 20H392 kernelcache the pool was measured from')
    at, size = LIBM_POOL_FILEOFF, LIBM_POOL_SIZE
    pool = original[at:at + size]
    digest = hashlib.sha256(pool).hexdigest()
    if digest != LIBM_POOL_SHA256:
        fail(f'the Libm pool at file offset {at:#x} hashes to {digest}, expected {LIBM_POOL_SHA256}')
    if struct.unpack_from('<I', original, at - 4)[0] != RET:
        fail('the word before the pool is not the ret that ends the preceding function')
    after = at + size
    while struct.unpack_from('<I', original, after)[0] == 0 and after < at + size + 16:
        after += 4
    if struct.unpack_from('<2I', original, after) != PROLOGUE_PAIR:
        fail(f'file offset {after:#x} is not the prologue that should begin the next function')
    for offset in range(0, size, 4):
        word, = struct.unpack_from('<I', pool, offset)
        if word == RET or word & 0xFFE07FFF == 0xA9A07BFD:
            fail(f'a ret or frame prologue at pool offset {offset:#x}: the range may contain code')
    return pool[:16].hex()


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--prelinked', type=Path, required=True)
    args, _ = parser.parse_known_args()
    emit = load_kit()
    if not args.prelinked.is_file():
        fail(f'{args.prelinked} missing')
    prefix = verify_pool(args.prelinked.read_bytes())
    emit.MATH_LITERAL_POOLS = (*emit.MATH_LITERAL_POOLS, (prefix, LIBM_POOL_SIZE, LIBM_POOL_SHA256))
    print(f'emit-prelink-20H392: Libm literal pool at file offset {LIBM_POOL_FILEOFF:#x}+{LIBM_POOL_SIZE:#x} verified and known')
    return emit.main()


if __name__ == '__main__':
    raise SystemExit(main())
