#!/usr/bin/env python3
"""Emit a Module.symvers fragment from the exports of a prebuilt arm64 .ko.

Usage: python3 -I gen_symvers_from_ko.py MODULE.ko [modname] > out.symvers

Reads __ksymtab[_gpl], __kcrctab[_gpl] and the PREL32 relocations that point
at __ksymtab_strings (kernel 6.12 layout: 3 x s32 per kernel_symbol).
"""
import struct, sys

def main():
    path = sys.argv[1]
    mod = sys.argv[2] if len(sys.argv) > 2 else path.rsplit('/', 1)[-1][:-3]
    d = open(path, 'rb').read()
    shoff, = struct.unpack_from('<Q', d, 0x28)
    shentsize, shnum, shstrndx = struct.unpack_from('<HHH', d, 0x3A)
    secs = []
    for i in range(shnum):
        n, t, f, a, off, sz, link, info, al, es = struct.unpack_from(
            '<IIQQQQIIQQ', d, shoff + i * shentsize)
        secs.append((n, t, off, sz, info))
    shstr = secs[shstrndx]
    def name(n):
        s = shstr[2] + n
        return d[s:d.index(b'\0', s)].decode()
    by = {name(s[0]): (i, s) for i, s in enumerate(secs)}
    strs = by['__ksymtab_strings'][1]
    def cstr(o):
        s = strs[2] + o
        return d[s:d.index(b'\0', s)].decode()
    out = []
    for suffix, kind in (('', 'EXPORT_SYMBOL'), ('_gpl', 'EXPORT_SYMBOL_GPL')):
        kt = by.get('__ksymtab' + suffix)
        kc = by.get('__kcrctab' + suffix)
        if not kt or not kc:
            continue
        ktidx, kts = kt
        n = kts[3] // 12
        crcs = struct.unpack_from('<%dI' % n, d, kc[1][2])
        rela = by.get('.rela__ksymtab' + suffix)
        names = {}
        if rela:
            ro, rs = rela[1][2], rela[1][3]
            for k in range(rs // 24):
                r_off, r_info, r_add = struct.unpack_from('<QQq', d, ro + k * 24)
                if r_off % 12 == 4:      # name_offset field
                    names[r_off // 12] = cstr(r_add)
        for i in range(n):
            out.append((crcs[i], names[i], kind))
    for crc, sym, kind in sorted(out, key=lambda x: x[1]):
        print('0x%08x\t%s\t%s\t%s\t' % (crc, sym, mod, kind))

main()
