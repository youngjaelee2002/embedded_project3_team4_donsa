# Create the FreeRTOS platform (v3 XSA + TTC0 dtsi) and the OCM application, then build.
#   & 'C:\AMDDesignTools\2025.2\Vitis\bin\vitis.bat' -s C:\work\v3_integrated_ocm\zybo\tools\build_vitis.py
# API calls follow what the Vitis IDE itself recorded in C:\work\vitis_ws\_ide\workspace_journal*.py.
# Every step is printed; on an error the script prints the API help it needs and stops.
import glob
import inspect
import os
import re
import shutil
import struct
import sys

import vitis

# v4: the package folder can be used as ROOT (build_v4.cmd sets DONSA_ROOT)
ROOT = os.environ.get("DONSA_ROOT", r"C:\work\v3_integrated_ocm").rstrip("\\/")
XSA = os.path.join(ROOT, "hw_out", "donsa.xsa")
DTSI = os.path.join(ROOT, "hw_out", "zynq_ttc0.dtsi")
SRC = os.environ.get("DONSA_SRC") or os.path.join(ROOT, "zybo", "app")      # camtest: zybo/camtest
WS = os.path.join(ROOT, "vitis_ws")
PLAT = "donsa_v3_platform"
APP = os.environ.get("DONSA_APP") or "donsa_v3"                           # camtest: "camtest"
CPU = "ps7_cortexa9_0"
DOMAIN = "freertos_ps7_cortexa9_0"


def step(text):
    print("\n==== " + text, flush=True)


def api_help(func, title):
    print("---- API help: " + title)
    try:
        print("signature:", inspect.signature(func))
    except (TypeError, ValueError):
        print("signature: (not available)")
    print((inspect.getdoc(func) or "(no docstring)")[:3000])


for path in (XSA, DTSI, SRC):
    if not os.path.exists(path):
        sys.exit("missing: " + path)
os.makedirs(WS, exist_ok=True)

# A fixed port: otherwise vitis reads the server's console output as UTF-8 to find the port,
# and a Korean (cp949) console line makes create_client fail ('utf-8' codec can't decode 0xc1).
# no JAVA_TOOL_OPTIONS here: the JVM then prints "Picked up ..." on every tool start, which can
# confuse the SDT/lopper output parsing
os.environ.pop("JAVA_TOOL_OPTIONS", None)
client = vitis.create_client(port=int(os.environ.get("VITIS_PORT", "50762")))
client.set_workspace(path=WS)

# ---------------------------------------------------------------- 1. platform
xpfm = os.path.join(WS, PLAT, "export", PLAT, PLAT + ".xpfm")
platform = None
if os.path.exists(xpfm):
    step("platform exists, reusing " + xpfm)
elif os.path.isdir(os.path.join(WS, PLAT)):
    step("platform folder exists without xpfm (earlier run stopped): building it")
    platform = client.get_component(name=PLAT)
else:
    step("create platform " + PLAT)
    create = client.create_platform_component
    # user DTSI goes through advanced_options (cli_client.create_advanced_options_dict ->
    # VITIS_SDT_INCLUDE_DTS), the same "User DTSI" field the teammate used in the GUI
    # double backslashes (AI_CONTEXT 4, the verified way): the path goes through Tcl
    advanced = client.create_advanced_options_dict(user_dtsi=DTSI.replace("\\", "\\\\"))
    print("advanced_options:", advanced)
    args = dict(name=PLAT, hw_design=XSA, os="freertos", cpu=CPU, domain_name=DOMAIN, compiler="gcc")
    args["advanced_options"] = advanced
    print("create_platform_component(", args, ")")
    if os.path.exists(os.path.join(WS, PLAT)):
        sys.exit("STOP: " + os.path.join(WS, PLAT) + " exists; delete it and run again")
    try:
        create(**args)
    except Exception as e:
        print("create_platform_component failed:", e)
        # 'Valid OSes are []' = the XSA -> SDT step produced no processor. Tell apart a bad
        # user DTSI from a bad XSA by trying the same XSA without the DTSI (probe only).
        probe = PLAT + "_probe_nodtsi"
        step("diagnosis: same XSA without user DTSI -> " + probe)
        try:
            client.create_platform_component(name=probe, hw_design=XSA, os="freertos", cpu=CPU,
                                             domain_name=DOMAIN, compiler="gcc")
            print("DIAG: XSA alone is OK -> the user DTSI breaks SDT generation")
        except Exception as e2:
            print("DIAG: XSA alone also fails:", e2)
        for log in glob.glob(os.path.join(WS, "**", "*.log"), recursive=True):
            print("---- log", log)
            print("".join(open(log, errors="ignore").readlines()[-40:]))
        sys.exit("STOP: platform creation failed. Send this log to Claude.")
    platform = client.get_component(name=PLAT)

if platform is not None:
    # BSP settings the app relies on: FreeRTOS tick 1000 Hz (main.c asserts it) from TTC0
    domain = platform.get_domain(name=DOMAIN)
    for option, param, want, lib in (("os", "freertos_tick_rate", "1000", None),
                                      ("lib", "XILTIMER_tick_timer", "ps7_ttc_0", "xiltimer")):
        try:
            have = domain.get_config(option=option, param=param, lib_name=lib) if lib else \
                   domain.get_config(option=option, param=param)
            print("BSP %s = %s" % (param, have))
            if want not in str(have):
                print("  -> set to", want)
                if lib:
                    domain.set_config(option=option, param=param, value=want, lib_name=lib)
                else:
                    domain.set_config(option=option, param=param, value=want)
        except Exception as e:                       # report, do not stop: checked again below
            print("  could not read/set %s: %s" % (param, e))
    step("build platform (BSP)")
    status = platform.build()
    print("platform build status:", status)
    if not os.path.exists(xpfm):
        vitis.dispose()
        sys.exit("STOP: platform build did not produce " + xpfm)

# check the BSP: tick timer must be TTC0 at 0xf8001000, tick 1000 Hz (main.c asserts 1000)
bsp_inc = glob.glob(os.path.join(WS, PLAT, "**", DOMAIN, "**", "include", "FreeRTOSConfig.h"), recursive=True)
for header in bsp_inc[:1]:
    lines = [l.strip() for l in open(header, errors="ignore") if re.search(r"TICK_RATE_HZ|TIMER_BASEADDR|configTIMER_ID", l)]
    print("BSP", header, "\n  " + "\n  ".join(lines))
    if not any(re.search(r"TICK_RATE_HZ.*\b1000\b", l) for l in lines):
        print("WARNING: tick rate is not 1000 in FreeRTOSConfig.h -> the app build will stop at the _Static_assert")
if not bsp_inc:
    print("WARNING: FreeRTOSConfig.h of the BSP not found (cannot check the tick)")

# ---------------------------------------------------------------- 2. application
app_dir = os.path.join(WS, APP)
if os.path.isdir(app_dir):
    step("application exists, reusing " + app_dir)
else:
    step("create application " + APP)
    client.create_app_component(name=APP, platform=xpfm, domain=DOMAIN)
comp = client.get_component(name=APP)

step("copy sources (overwrite) into " + os.path.join(app_dir, "src"))
dst = os.path.join(app_dir, "src")
os.makedirs(dst, exist_ok=True)
for name in sorted(os.listdir(SRC)):
    if os.path.splitext(name)[1] in (".c", ".h", ".ld", ".cmake"):
        shutil.copy2(os.path.join(SRC, name), os.path.join(dst, name))
        print("  " + name)

step("build application")
try:
    status = comp.build()
except Exception as e:
    status = "exception: %s" % e
print("app build status:", status)

# ---------------------------------------------------------------- 3. OCM check + run files
elfs = glob.glob(os.path.join(app_dir, "build", "*.elf"))
if not elfs:
    vitis.dispose()
    sys.exit("STOP: no ELF in " + os.path.join(app_dir, "build") + " (see the build errors above)")
elf = elfs[0]
data = open(elf, "rb").read()
phoff = struct.unpack_from("<I", data, 28)[0]
phsize, phnum = struct.unpack_from("<HH", data, 42)
ocm = ((0x0, 0x30000), (0xFFFF0000, 0xFFFFFE00))
ddr = (0x00100000, 0x20000000)      # v4: .ddr_bss (NOLOAD, 16-bit DDR), nothing is downloaded there
bad = False
step("ELF LOAD segments " + elf)
for i in range(phnum):
    kind, _, vaddr, paddr, filesz, memsz, _, _ = struct.unpack_from("<8I", data, phoff + i * phsize)
    if kind != 1:
        continue
    ok = any(lo <= paddr and paddr + memsz <= hi for lo, hi in ocm)
    in_ddr = filesz == 0 and ddr[0] <= paddr and paddr + memsz <= ddr[1]
    bad |= not (ok or in_ddr)
    print("  0x%08x .. 0x%08x  %6d B  %s" % (paddr, paddr + memsz, memsz,
          "OCM" if ok else "DDR (NOLOAD, needs run_ddr)" if in_ddr else "OUTSIDE OCM"))
if bad:
    print("STOP: a LOAD segment is outside OCM (and not the NOLOAD DDR area)")

ide = os.path.join(app_dir, "_ide")
bits = glob.glob(os.path.join(WS, PLAT, "**", "*.bit"), recursive=True)
inits = glob.glob(os.path.join(WS, PLAT, "**", "ps7_init.tcl"), recursive=True)
if bits and inits:
    os.makedirs(os.path.join(ide, "bitstream"), exist_ok=True)
    os.makedirs(os.path.join(ide, "psinit"), exist_ok=True)
    shutil.copy2(bits[0], os.path.join(ide, "bitstream", os.path.basename(bits[0])))
    shutil.copy2(inits[0], os.path.join(ide, "psinit", "ps7_init.tcl"))
    shutil.copy2(os.path.join(ROOT, "zybo", "tools", "run_zybo_ocm.tcl"), os.path.join(app_dir, "run_zybo_ocm.tcl"))
    print("run files ready:", os.path.join(app_dir, "run_zybo_ocm.tcl"))
else:
    print("WARNING: bit or ps7_init.tcl not found under the platform; copy them by hand")

vitis.dispose()
print("\nDONE" if not bad else "\nDONE WITH OCM ERROR")
