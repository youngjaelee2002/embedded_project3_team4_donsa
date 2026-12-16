"""Compare the PL address maps of two .xsa files (v4.4, build_pl_rck.cmd).
    python compare_xsa.py hw_out\\donsa.xsa hw_out_rck_...\\donsa.xsa
The firmware (fw\\donsa_v4.elf) was built for the first one: every block it uses must have the
same base address in the second one, otherwise the new bitstream must not be used with it."""
import re
import sys
import zipfile

USED = ["audio", "video", "monitor", "registers", "sccb", "timebase", "nucleo", "uno", "xadc"]


def amap(path):
    with zipfile.ZipFile(path) as z:
        name = next(n for n in z.namelist() if n.endswith(".hwh") and "/" not in n and not n.endswith("_0.hwh"))
        h = z.read(name).decode("utf-8", "ignore")
    return {m.group(2): int(m.group(1), 16) for m in
            re.finditer(r'<MEMRANGE [^>]*?BASEVALUE="(0x[0-9A-Fa-f]+)"[^>]*?INSTANCE="([^"]+)"', h)}


old, new = amap(sys.argv[1]), amap(sys.argv[2])
bad = 0
for cell in USED:
    a, b = old.get(cell), new.get(cell)
    ok = a is not None and a == b
    bad += not ok
    print("  %-10s %-12s %-12s %s" % (cell, hex(a) if a is not None else "-", hex(b) if b is not None else "-",
                                      "OK" if ok else "DIFFERENT"))
print("address map: SAME - fw\\donsa_rck.bit can be used with fw\\donsa_v4.elf" if not bad else
      "address map: DIFFERENT - do NOT use fw\\donsa_rck.bit, send build_pl_log.txt to Claude")
sys.exit(1 if bad else 0)
