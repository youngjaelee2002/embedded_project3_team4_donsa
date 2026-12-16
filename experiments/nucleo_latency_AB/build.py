"""Build both Nucleo images using STM32CubeF1 and Arm GNU tools."""
import os
from pathlib import Path
import shutil
import subprocess

os.chdir(Path(__file__).resolve().parent)
cube = Path(os.getenv("CUBE", Path.home() / "STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7"))
gcc = shutil.which("arm-none-eabi-gcc") or next(
    Path("C:/ST").glob("STM32CubeIDE*/STM32CubeIDE/plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc.exe"), None)
if not gcc:
    raise SystemExit("Add Arm GNU tools to PATH")
tools = Path(gcc).parent
hal = cube / "Drivers/STM32F1xx_HAL_Driver"
dev = cube / "Drivers/CMSIS/Device/ST/STM32F1xx"
rt = cube / "Middlewares/Third_Party/FreeRTOS/Source"
port = rt / "portable/GCC/ARM_CM3"
for mode in ("freertos", "superloop"):
    flags = ["-mcpu=cortex-m3", "-mthumb", "-Os", "-ffunction-sections", "-fdata-sections",
             "-DSTM32F103xB", "-DUSE_HAL_DRIVER", "-Wall", "-Wextra"]
    inc = [mode, "common", "board", hal/"Inc", cube/"Drivers/CMSIS/Include", dev/"Include"]
    src = [mode+"/main.c", "board/board.c", "board/latency.c", "common/donsa.c",
           dev/"Source/Templates/system_stm32f1xx.c", dev/"Source/Templates/gcc/startup_stm32f103xb.s"]
    src.extend(hal/"Src"/("stm32f1xx_hal"+suffix+".c") for suffix in ("", "_gpio", "_rcc", "_cortex"))
    if mode == "freertos":
        flags.append("-DDONSA_FREERTOS")
        inc.extend([rt/"include", port])
        src.extend([port/"port.c", rt/"portable/MemMang/heap_4.c", rt/"tasks.c", rt/"list.c",
                    rt/"queue.c", rt/"timers.c"])
    elf = Path(mode)/"nucleo.elf"
    subprocess.run([gcc, *flags, *["-I"+str(i) for i in inc], *src, "-Tboard/f103rb.ld",
                    "-Wl,--gc-sections", "--specs=nano.specs", "--specs=nosys.specs", "-o", elf], check=True)
    subprocess.run([tools/"arm-none-eabi-size", elf], check=True)
    subprocess.run([tools/"arm-none-eabi-objcopy", "-O", "binary", elf, Path(mode)/("nucleo_"+mode+".bin")], check=True)
