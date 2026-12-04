#!/bin/sh
# Builds min_spec.hex. Self-contained: framework/ holds the ECE118 library sources, headers and linker script. Run: sh build.sh [name]
set -e
HERE="$(cd "$(dirname "$0")" && pwd -W)"
SRC="$HERE"
LIB="$HERE/framework/src"
INC="$HERE/framework/include"
CC="/c/Program Files/Microchip/xc32/v6.00/bin/xc32-gcc.exe"
B2H="/c/Program Files/Microchip/xc32/v6.00/bin/xc32-bin2hex.exe"
DFP="C:/Program Files/Microchip/MPLABX/v6.35/packs/Microchip/PIC32MX_DFP/1.7.380"
OBJ="$HERE/obj"
NAME="${1:-min_spec}"
mkdir -p "$OBJ"
rm -f "$OBJ"/*.o
OBJS=""
for f in main Robot TapeService EventCheckers TopHSM TestHarness CornerTest Shooter; do
    "$CC" -g -x c -c -mprocessor=32MX320F128H -O0 -fno-common -I"$SRC" -I"$INC" -legacy-libc \
        -mdfp="$DFP" -o "$OBJ/$f.o" "$SRC/$f.c"
    OBJS="$OBJS $OBJ/$f.o"
done
for f in ES_CheckEvents ES_Framework ES_KeyboardInput ES_PostList ES_Queue ES_TattleTale ES_Timers; do
    "$CC" -g -x c -c -mprocessor=32MX320F128H -O0 -fno-common -I"$SRC" -I"$INC" -legacy-libc \
        -mdfp="$DFP" -o "$OBJ/$f.o" "$LIB/$f.c"
    OBJS="$OBJS $OBJ/$f.o"
done
"$CC" -g -x c -c -mprocessor=32MX320F128H -O0 -fno-common -I"$SRC" -I"$INC" -legacy-libc \
    -mdfp="$DFP" -o "$OBJ/AD.o" "$SRC/AD.c"
OBJS="$OBJS $OBJ/AD.o"
for f in BOARD serial pwm IO_Ports LED RC_Servo; do
    "$CC" -g -x c -c -mprocessor=32MX320F128H -O0 -fno-common -I"$SRC" -I"$INC" -legacy-libc \
        -mdfp="$DFP" -o "$OBJ/$f.o" "$LIB/$f.c"
    OBJS="$OBJS $OBJ/$f.o"
done
"$CC" -mprocessor=32MX320F128H -o "$HERE/$NAME.elf" $OBJS \
    -Wl,--defsym=__MPLAB_BUILD=1,--script="$HERE/framework/bootloader320.ld",--defsym=_min_heap_size=10,--no-code-in-dinit,--no-dinit-in-serial-mem,-Map="$HERE/$NAME.map" \
    -mdfp="$DFP"
"$B2H" "$HERE/$NAME.elf"
echo "Built $HERE/$NAME.hex"
