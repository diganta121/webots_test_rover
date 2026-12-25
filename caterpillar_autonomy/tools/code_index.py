#!/usr/bin/env python3
"""Where is it, without reading the file. Run from caterpillar_autonomy/ (standard library only, nothing is cached: about 1 s).

    python3 tools/code_index.py NAME [NAME...]     every function / class / method whose name contains NAME
    python3 tools/code_index.py --file F           outline of one file
    python3 tools/code_index.py --callers NAME     every call or attribute use of exactly NAME, with the enclosing function
    python3 tools/code_index.py --key a.b.c        key (or part of one) in config/robot.yaml, all profiles
At most --max lines (60)."""
import argparse
import ast
import os
import re
import sys
import warnings

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SKIP = {"build", "install", "log", "logs", "worktrees", "__pycache__", "recordings", "data", "data_ros", "data_ai", "data_v7", "venv"}
DEFS = (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)


def py_files(root):
    for d, dirs, files in os.walk(root):
        dirs[:] = sorted(x for x in dirs if x not in SKIP and not x.startswith("."))
        for f in sorted(files):
            if f.endswith(".py"):
                yield os.path.join(d, f)


def parse(path, needles=()):
    """-> syntax tree, or None (unreadable, broken, or none of `needles` is in the text: most files are never parsed)."""
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            text = fh.read()
        if needles and not any(n.lower() in text.lower() for n in needles):
            return None
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            return ast.parse(text)
    except (OSError, SyntaxError, ValueError):
        return None


def defs(node, prefix=""):
    """-> (qualified name, node, depth) of every function and class below `node`, in file order."""
    for c in ast.iter_child_nodes(node):
        if isinstance(c, DEFS):
            name = prefix + c.name
            yield name, c, name.count(".")
            yield from defs(c, name + ".")
        else:
            yield from defs(c, prefix)


def signature(name, node):
    if isinstance(node, ast.ClassDef):
        bases = ", ".join(ast.unparse(b) for b in node.bases)
        return f"class {name}({bases})" if bases else f"class {name}"
    return f"def {name}({ast.unparse(node.args)})"


def describe(name, node):
    doc = (ast.get_docstring(node) or "").strip().split("\n")[0]
    return signature(name, node) + (f"  # {doc}" if doc else "")


def find(root, names):
    low = [n.lower() for n in names]
    for path in py_files(root):
        tree = parse(path, low)
        if tree is None:
            continue
        for name, node, _ in defs(tree):
            if any(n in node.name.lower() for n in low):
                yield f"{os.path.relpath(path, root)}:{node.lineno}-{node.end_lineno}  {describe(name, node)}"


def outline(root, name):
    path = next((p for p in (name, os.path.join(root, name)) if os.path.isfile(p)), None)
    if path is None:
        hits = [p for p in py_files(root) if p.endswith(os.sep + name)]
        if len(hits) != 1:
            return [f"{name}: {'not found' if not hits else 'which one? ' + ', '.join(os.path.relpath(p, root) for p in hits)}"]
        path = hits[0]
    tree = parse(path)
    if tree is None:
        return [f"{name}: not readable Python"]
    return [f"{node.lineno}-{node.end_lineno}  {'  ' * depth}{describe(node.name, node)}" for _, node, depth in defs(tree)]


def callers(root, name):
    for path in py_files(root):
        tree = parse(path, [name])
        if tree is None:
            continue
        hits = {}                                                  # line -> (scope, call | use)

        def walk(node, scope):
            if isinstance(node, DEFS):
                scope = f"{scope}.{node.name}" if scope else node.name
            f = node.func if isinstance(node, ast.Call) else None
            if f is not None and name in (getattr(f, "attr", None), getattr(f, "id", None)):
                hits[f.end_lineno] = (scope, "call")
            elif (isinstance(node, ast.Attribute) and node.attr == name) or (isinstance(node, ast.Name) and node.id == name and isinstance(node.ctx, ast.Load)):
                hits.setdefault(node.end_lineno, (scope, "use"))
            for c in ast.iter_child_nodes(node):
                walk(c, scope)

        walk(tree, "")
        for line in sorted(hits):
            scope, kind = hits[line]
            yield f"{os.path.relpath(path, root)}:{line}  in {scope or '<module>'}  ({kind})"


# ------------------------------------------------------------------------------------------------ robot.yaml


def split_comment(line):
    """-> (code, comment): the first '#' at the line start or after a blank that is not inside quotes."""
    quote = ""
    for i, ch in enumerate(line):
        if quote:
            quote = "" if ch == quote else quote
        elif ch in "\"'" and (i == 0 or line[i - 1] in " [{,:"):
            quote = ch
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"):
            return line[:i].rstrip(), line[i + 1:].strip()
    return line.rstrip(), ""


def flow_items(text):
    """Top level `key: value` pairs of a flow mapping `{...}`."""
    depth, start, parts = 0, 1, []
    for i, ch in enumerate(text):
        depth += ch in "{["
        depth -= ch in "}]"
        if (ch == "," and depth == 1) or depth == 0:
            parts.append(text[start:i])
            start = i + 1
            if depth == 0:
                break
    for p in parts:
        k, sep, v = p.partition(":")
        if sep:
            yield k.strip(), v.strip()


def yaml_keys(text):
    """-> [(dotted path, line, value, comment)] of the block and flow mappings (list items are not keys)."""
    out, stack, lines, i = [], [], text.split("\n"), 0

    def flow(path, line, value, comment):
        v = re.sub(r"^&\S+\s+", "", value)
        if v.startswith("{"):
            for k, sub in flow_items(v):
                out.append((f"{path}.{k}", line, sub, comment))
                flow(f"{path}.{k}", line, sub, comment)

    while i < len(lines):
        code, comment = split_comment(lines[i])
        m = re.match(r"( *)([^\s#\-{}\[\]][^:]*?|<<):(?:\s+(.*))?$", code)
        line, i = i + 1, i + 1
        if not m:
            continue
        indent, key, value = len(m.group(1)), m.group(2).strip("\"'"), (m.group(3) or "").strip()
        while value.count("{") > value.count("}") and i < len(lines):
            more, c2 = split_comment(lines[i])
            value, comment, i = value + " " + more.strip(), f"{comment} {c2}".strip(), i + 1
        while i < len(lines) and lines[i].strip().startswith("#") and len(lines[i]) - len(lines[i].lstrip()) > indent + 8:
            comment, i = f"{comment} {lines[i].strip()[1:].strip()}".strip(), i + 1      # a comment continued far to the right
        while stack and stack[-1][0] >= indent:
            stack.pop()
        stack.append((indent, key))
        path = ".".join(k for _, k in stack)
        out.append((path, line, value, comment))
        flow(path, line, value, comment)
    return out


def keys(root, query):
    with open(os.path.join(root, "config", "robot.yaml"), encoding="utf-8") as fh:
        all_keys = yaml_keys(fh.read())
    q = query.lower()
    bare = lambda p: re.sub(r"^profiles\.[^.]+\.", "", p.lower())                      # noqa: E731
    hits = [k for k in all_keys if bare(k[0]) == q or k[0].lower() == q]
    if hits:
        top = tuple(k[0] + "." for k in hits)
        hits = [k for k in all_keys if k in hits or k[0].startswith(top)]
    else:                                                                              # part of a key: the outermost matches only
        hits = [k for k in all_keys if q in k[0].lower() and q not in k[0].lower().rpartition(".")[0]]
    for path, line, value, comment in hits:
        if any(k[1] == line and path.startswith(k[0] + ".") for k in hits):           # already shown inside its parent's line
            continue
        yield (f"{line}: {path} = {value or '(section)'}" + (f"  # {comment}" if comment else ""))[:160]


def main(argv=None, root=ROOT):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*")
    ap.add_argument("--file")
    ap.add_argument("--callers")
    ap.add_argument("--key")
    ap.add_argument("--max", type=int, default=60)
    a = ap.parse_args(argv)
    if a.file:
        lines = outline(root, a.file)
    elif a.callers:
        lines = list(callers(root, a.callers))
    elif a.key:
        lines = list(keys(root, a.key))
    elif a.names:
        lines = list(find(root, a.names))
    else:
        ap.error("give a NAME, --file, --callers or --key")
    for text in lines[:a.max]:
        print(text if len(text) <= 200 else text[:197] + "...")
    if len(lines) > a.max:
        print(f"... {len(lines) - a.max} more")
    if not lines:
        print("nothing found")
    return 0 if lines else 1


if __name__ == "__main__":
    sys.exit(main())
