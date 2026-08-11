# 一次性构建脚本维护工具：把 Debug 下 makefile/subdir_rules.mk 中的
# 工程绝对路径（含全角括号，会破坏命令行构建）替换为相对路径
import io

P = 'D:/TI/programme/24electric（bno08x)'
repl = [
    ('-I"%s/APP"' % P, '-I"../APP"'),
    ('-I"%s/SYSTEM"' % P, '-I"../SYSTEM"'),
    ('-I"%s/Debug/syscfg"' % P, '-I"syscfg"'),
    ('-I"%s/Debug"' % P, '-I"."'),
    ('-I"%s/BSP"' % P, '-I"../BSP"'),
    ('-I"%s"' % P, '-I".."'),
    ('-Wl,-i"%s/Debug/syscfg"' % P, '-Wl,-i"syscfg"'),
    ('"%s/empty.syscfg"' % P, '"../empty.syscfg"'),
    ('"%s/' % P, '"../'),
]
for f in ['makefile', 'subdir_rules.mk', 'APP/subdir_rules.mk',
          'BSP/subdir_rules.mk', 'SYSTEM/subdir_rules.mk']:
    raw = io.open(f, 'rb').read().decode('utf-8')
    for a, b in repl:
        raw = raw.replace(a, b)
    io.open(f, 'wb').write(raw.encode('utf-8'))
    assert '（' not in raw, f
    print('relativized:', f)
