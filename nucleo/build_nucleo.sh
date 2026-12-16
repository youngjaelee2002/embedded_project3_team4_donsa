set -e
CUBE=${CUBE:-$HOME/STM32CubeF1}
HERE=$(cd $(dirname $0) && pwd); N=$HERE; C=$HERE/../common; OUT=$HERE/build
mkdir -p $OUT
RT=$CUBE/Middlewares/Third_Party/FreeRTOS/Source; PORT=$RT/portable/GCC/ARM_CM3
DEV=$CUBE/Drivers/CMSIS/Device/ST/STM32F1xx; HAL=$CUBE/Drivers/STM32F1xx_HAL_Driver
F="-mcpu=cortex-m3 -mthumb -DSTM32F103xB -DUSE_HAL_DRIVER -ffunction-sections -fdata-sections -Os -g3 -fstack-usage -I$N -I$C -I$RT/include -I$PORT -I$HAL/Inc -I$CUBE/Drivers/CMSIS/Include -I$DEV/Include"
SRC="$N/main.c $N/board.c $C/donsa.c $DEV/Source/Templates/system_stm32f1xx.c $DEV/Source/Templates/gcc/startup_stm32f103xb.s $PORT/port.c $RT/portable/MemMang/heap_4.c $RT/tasks.c $RT/list.c $RT/queue.c $RT/timers.c $HAL/Src/stm32f1xx_hal.c $HAL/Src/stm32f1xx_hal_gpio.c $HAL/Src/stm32f1xx_hal_rcc.c $HAL/Src/stm32f1xx_hal_cortex.c"
OBJ=""
for s in $SRC; do o=$OUT/$(basename ${s%.*}).o; W=""; case $s in $N/*|$C/*) W="-Wall -Wextra";; esac; arm-none-eabi-gcc $F $W -c $s -o $o; OBJ="$OBJ $o"; done
arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb $OBJ -T $N/f103rb.ld -Wl,--gc-sections -Wl,-Map=$OUT/donsa_nucleo.map --specs=nano.specs --specs=nosys.specs -o $OUT/donsa_nucleo.elf
arm-none-eabi-objcopy -O binary $OUT/donsa_nucleo.elf $OUT/donsa_nucleo.bin
arm-none-eabi-size $OUT/donsa_nucleo.elf
