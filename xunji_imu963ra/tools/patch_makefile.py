# 一次性构建脚本维护工具：向 Debug/makefile 追加新目标文件（ORDERED_OBJS 与 clean 列表）
import io

path = 'makefile'
raw = io.open(path, 'rb').read().decode('utf-8')

old = '"./SYSTEM/timer.o" \\'
assert old in raw, 'ORDERED_OBJS anchor not found'
raw = raw.replace(old, old + '\r\n"./APP/track_h.o" \\\r\n"./BSP/buzzer.o" \\', 1)

old2 = '"SYSTEM\\timer.o" '
assert old2 in raw, 'clean .o anchor not found'
raw = raw.replace(old2, '"SYSTEM\\timer.o" "APP\\track_h.o" "BSP\\buzzer.o" ', 1)

old3 = '"SYSTEM\\timer.d" '
assert old3 in raw, 'clean .d anchor not found'
raw = raw.replace(old3, '"SYSTEM\\timer.d" "APP\\track_h.d" "BSP\\buzzer.d" ', 1)

io.open(path, 'wb').write(raw.encode('utf-8'))
print('makefile updated')
