# -*- coding: utf-8 -*-
"""静态审计：主循环体里还有没有「不受 DEBUG_* 保护」的 print。

不执行代码，只解析 AST：
  - 定位 main() 里的 while 循环
  - 收集循环体内所有 print 调用
  - 对每个 print，沿祖先链找最近的、条件里含 DEBUG_ 的 If；没有就报「裸奔」
同时统计热路径上的字符串分配点（.format / % 拼接），供帧率排查参考。
"""
import ast
import io
import sys

SRC = open("main_hybrid.py", encoding="utf-8").read()
TREE = ast.parse(SRC)
LINES = SRC.splitlines()


def in_while(func_node):
    """返回 main() 里所有 while 节点的 body 语句集合。"""
    out = []
    for n in ast.walk(func_node):
        if isinstance(n, ast.While):
            out.append(n)
    return out


def guard_of(node, loops):
    """从 node 往上找，返回 (是否被 DEBUG_ 保护, 保护表达式源码或 None)。"""
    # 建立 parent 映射
    parent = {}
    for p in ast.walk(TREE):
        for c in ast.iter_child_nodes(p):
            parent[c] = p

    cur = node
    while cur in parent:
        p = parent[cur]
        if isinstance(p, ast.If):
            cond_src = ast.get_source_segment(SRC, p.test) or ""
            if "DEBUG_" in cond_src:
                return True, cond_src.replace("\n", " ")
        if isinstance(p, (ast.While, ast.FunctionDef)):
            break
        cur = p
    return False, None


main_fn = None
for n in TREE.body:
    if isinstance(n, ast.FunctionDef) and n.name == "main":
        main_fn = n
if main_fn is None:
    print("未找到 main()")
    sys.exit(1)

loops = in_while(main_fn)
print("main() 里找到 %d 个 while 循环，行 %s" %
      (len(loops), [n.lineno for n in loops]))

loop_nodes = set()
for lp in loops:
    for stmt in lp.body:
        for sub in ast.walk(stmt):
            loop_nodes.add(sub)

prints = []
fmts = []
for n in ast.walk(main_fn):
    if n not in loop_nodes:
        continue
    if isinstance(n, ast.Call):
        f = n.func
        name = getattr(f, "id", None) or getattr(f, "attr", None)
        if name == "print":
            prints.append(n)
        if name == "format":
            fmts.append(n)

print()
print("=" * 74)
print("主循环体内的 print 调用：%d 处" % len(prints))
print("=" * 74)
bare = 0
for p in sorted(prints, key=lambda x: x.lineno):
    ok, cond = guard_of(p, loops)
    tag = "受保护" if ok else "*** 裸奔 ***"
    if not ok:
        bare += 1
    print("%5d  %-12s %s" % (p.lineno, tag, LINES[p.lineno - 1].strip()[:66]))

print()
if bare:
    print(">>> 结论：还有 %d 处 print 不受 DEBUG_ 保护，跑车时会执行。" % bare)
else:
    print(">>> 结论：主循环体内所有 print 都在 DEBUG_* 开关之下，")
    print("    三个开关全 False 时，热路径上不会产生任何一次打印。")

print()
print("=" * 74)
print("热路径字符串分配（.format 调用）：%d 处" % len(fmts))
print("=" * 74)
for c in sorted(fmts, key=lambda x: x.lineno):
    ok, cond = guard_of(c, loops)
    print("%5d  %-12s %s" % (c.lineno, "受保护" if ok else "每帧执行",
                             LINES[c.lineno - 1].strip()[:66]))

print()
print("说明：每帧的 FRAME_FMT.format() 是协议帧，必须留着；它产生的字符串")
print("很小（约 20 字节），但 MicroPython 会因此定期触发 GC。GC 是长尾源，")
print("单次可能几十 ms —— 要确认是否踩到 STM32 的 200ms 超时，得实测最坏单帧。")
