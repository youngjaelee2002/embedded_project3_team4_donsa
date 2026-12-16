# Rebuild the Zybo app (vitis -s build_app.py). Used by run_all.cmd.
import os, sys, glob, time
import vitis

WS = r"C:\work\v3_integrated_ocm\vitis_ws"
client = vitis.create_client(port=int(os.environ.get("VITIS_PORT", "50762")))   # fixed port: see build_vitis.py
client.set_workspace(path=WS)
start = time.time()
app = client.get_component(name="donsa_v3")
status = app.build()
print("build status:", status)
elf = glob.glob(os.path.join(WS, "donsa_v3", "build", "*.elf"))
vitis.dispose()
# status 0 with an unchanged ELF is fine: nothing to rebuild (sources not changed)
if status != 0 or not elf:
    print("BUILD FAILED (see errors above)")
    sys.exit(1)
if os.path.getmtime(elf[0]) < start - 5:
    print("nothing changed, using the existing ELF")
print("ELF ok:", elf[0])
