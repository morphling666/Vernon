import clang.cindex

# 初始化Clang索引器
index = clang.cindex.Index.create()
# 解析C++文件
tu = index.parse('example.cpp', args=['-std=c++17'])

# 遍历AST抽象语法树
def visit(node):
    if node.kind == clang.cindex.CursorKind.ANNOTATE_ATTR:
        print(f'Found annotation: {node.displayname}')
    for child in node.get_children():
        visit(child)

# 遍历TranslationUnit
visit(tu.cursor)