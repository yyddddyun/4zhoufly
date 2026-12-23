# Readable record of the sources used for this build, not the connected board.
file(SHA256 "toyfc.hex" digest)
file(STRINGS "${SOURCE_DIR}/src/pid_tuning.h" gains REGEX "^[ \t]*static const (float|Gains) ")
string(JOIN "\n" gains_text ${gains})
file(WRITE "toyfc.info" "toyfc.hex | MANUAL_1S | 无电压保护，解锁怠转\nSHA256: ${digest}\nhold_base_permille=${HOLD_BASE}\n\nsrc/pid_tuning.h\n${gains_text}\n")
message(STATUS "ToyFC | ${digest}\n${gains_text}")
