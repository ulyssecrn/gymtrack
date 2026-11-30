#!/bin/sh
# Build the Edge Impulse library natively (for tools/sim.cpp and tools/replay.cpp with -DUSE_EI).
# Usage: tools/ei_native/build.sh path/to/exercise_recognition_inferencing   -> data/ei_native/libei.a
set -e
LIB=$(realpath "$1")/src
OUT=$(dirname "$0")/../../data/ei_native
mkdir -p "$OUT/obj"
CXX=${CXX:-g++}; CC=${CC:-gcc}
FLAGS="-O2 -w -I$LIB -DEI_PORTING_ARDUINO=0 -DEIDSP_QUANTIZE_FILTERBANK=0 -DTF_LITE_DISABLE_X86_NEON -DEI_CLASSIFIER_TFLITE_ENABLE_CMSIS_NN=0 -DEIDSP_USE_CMSIS_DSP=0"
find "$LIB" \( -name '*.cpp' -o -name '*.cc' -o -name '*.c' \) \
  ! -path '*/porting/*' ! -path '*/CMSIS/*' ! -path '*cmsis-nn*' ! -path '*/third_party/arc*' > "$OUT/sources.txt"
i=0
while read -r f; do
  i=$((i+1)); o="$OUT/obj/$i.o"
  case "$f" in
    *.c) $CC $FLAGS -c "$f" -o "$o" ;;
    *) $CXX -std=c++17 $FLAGS -c "$f" -o "$o" ;;
  esac
done < "$OUT/sources.txt"
$CXX -std=c++17 $FLAGS -c "$(dirname "$0")/porting.cpp" -o "$OUT/obj/porting.o"
ar rcs "$OUT/libei.a" "$OUT"/obj/*.o
echo "built $OUT/libei.a from $i files"
