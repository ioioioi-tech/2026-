# 一次性构建脚本维护工具：向 CCS 生成的 Debug/*/subdir_vars.mk 中插入新源文件条目
# 用法：python add_src_mk.py <subdir_vars.mk路径> <子目录名APP/BSP> <新文件名.c> <锚点文件名.c(列表中已有)>
import io
import sys

def norm(ln):
    # 列表最后一项无续行反斜杠，统一去掉行尾反斜杠后比较
    return ln.strip().rstrip('\\').strip()

def insert_after(lines, anchor_text, new_line):
    for i, ln in enumerate(lines):
        if norm(ln) == anchor_text:
            # 行尾可能带 \r：剥掉后统一以 ' \r' 结尾；锚点（原末项）补续行反斜杠
            anchor_clean = ln.rstrip('\r').rstrip()
            lines[i] = anchor_clean + ' \\\r'
            return lines[:i + 1] + [new_line + '\r'] + lines[i + 1:]
    raise SystemExit('anchor not found: ' + anchor_text)

def main():
    path, subdir, fname, anchor = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
    base = fname.rsplit('.', 1)[0]
    abase = anchor.rsplit('.', 1)[0]

    raw = io.open(path, 'rb').read().decode('utf-8')
    # 文件为混合行尾（\n 与 \r\n 混杂）：按 \n 切分，行尾 \r 保留在原行中
    lines = raw.split('\n')

    lines = insert_after(lines, '../%s/%s' % (subdir, anchor),
                         '../%s/%s' % (subdir, fname))
    lines = insert_after(lines, './%s/%s.d' % (subdir, abase),
                         './%s/%s.d' % (subdir, base))
    lines = insert_after(lines, './%s/%s.o' % (subdir, abase),
                         './%s/%s.o' % (subdir, base))
    lines = insert_after(lines, '"%s\\%s.o"' % (subdir, abase),
                         '"%s\\%s.o"' % (subdir, base))
    lines = insert_after(lines, '"%s\\%s.d"' % (subdir, abase),
                         '"%s\\%s.d"' % (subdir, base))
    lines = insert_after(lines, '"../%s/%s"' % (subdir, anchor),
                         '"../%s/%s"' % (subdir, fname))

    io.open(path, 'wb').write('\n'.join(lines).encode('utf-8'))
    print('updated:', path)

if __name__ == '__main__':
    main()
