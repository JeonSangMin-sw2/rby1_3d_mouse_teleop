"""Fail if a copy of the teleop core differs from examples/rby1_3d_mouse_teleop.py (the original).

    python lerobot_teleoperator_spacemouse4rby1/check_sync.py           # check
    python lerobot_teleoperator_spacemouse4rby1/check_sync.py --update  # copy the original over the package copy

Checks the package copy (identical) and examples/rby1_3d_mouse_teleop_pc.py (identical outside its remote gripper parts, PC_ONLY).
The PC version is never updated automatically: carry the change over by hand.
"""

import ast
import filecmp
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ORIGINAL = HERE.parent / "examples" / "rby1_3d_mouse_teleop.py"
COPY = HERE / "lerobot_teleoperator_spacemouse4rby1" / "rby1_3d_mouse_teleop.py"
PC_VERSION = HERE.parent / "examples" / "rby1_3d_mouse_teleop_pc.py"
# Parts the PC version may change: the remote gripper and its wiring. A name also covers everything inside it (Gripper -> Gripper.connect).
PC_ONLY = (
    "<docstring>", "<imports>", "<__main__>",
    "Gripper", "BackgroundGripper", "Robot.__init__", "Robot.connect", "Robot._make_gripper", "main",
)


def _source(node, lines):
    """The statement's source text with its decorators and the comments inside it (comments between statements are not included)."""
    start = min([node.lineno] + [decorator.lineno for decorator in getattr(node, "decorator_list", [])])
    return "\n".join(lines[start - 1:node.end_lineno])


def _collect(body, prefix, lines, parts):
    for index, node in enumerate(body):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            name = "<imports>"
        elif index == 0 and isinstance(node, ast.Expr) and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
            name = "<docstring>"
        elif isinstance(node, ast.If) and ast.unparse(node.test) == "__name__ == '__main__'":
            name = "<__main__>"
        elif isinstance(node, ast.ClassDef):
            name = node.name
            header_end = node.body[0].lineno - 1
            start = min([node.lineno] + [decorator.lineno for decorator in node.decorator_list])
            parts.setdefault(prefix + name + ".<header>", []).append("\n".join(lines[start - 1:header_end]))
            _collect(node.body, prefix + name + ".", lines, parts)
            continue
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            name = node.name
        elif isinstance(node, ast.Assign):
            name = ", ".join(ast.unparse(target) for target in node.targets)
        elif isinstance(node, (ast.AnnAssign, ast.AugAssign)):
            name = ast.unparse(node.target)
        else:
            name = f"<{ast.unparse(node).splitlines()[0]}>"

        parts.setdefault(prefix + name, []).append(_source(node, lines))


def _parts(path):
    """Top-level statements and class members of a module, by name, in order of appearance."""
    source = path.read_text(encoding="utf-8")
    parts = {}
    _collect(ast.parse(source).body, "", source.splitlines(), parts)
    return parts


def pc_differences(original=ORIGINAL, pc_version=PC_VERSION):
    """Names of the parts outside PC_ONLY that differ, or exist in only one of the two files."""
    ours, theirs = _parts(original), _parts(pc_version)
    pc_only = lambda name: any(name == allowed or name.startswith(allowed + ".") for allowed in PC_ONLY)  # noqa: E731
    return sorted(name for name in ours.keys() | theirs.keys() if not pc_only(name) and ours.get(name) != theirs.get(name))


if __name__ == "__main__":
    failures = []

    if "--update" in sys.argv[1:]:
        shutil.copy2(ORIGINAL, COPY)
        print(f"Copied {ORIGINAL} -> {COPY}")
    elif not filecmp.cmp(ORIGINAL, COPY, shallow=False):
        failures.append(f"Out of sync: {COPY} differs from {ORIGINAL}. Run with --update after checking the change.")
    else:
        print("In sync.")

    differences = pc_differences()

    if differences:
        failures.append(
            f"Out of sync: {PC_VERSION} differs from {ORIGINAL} outside its remote gripper parts: {', '.join(differences)}. "
            "Carry the change over by hand."
        )
    else:
        print("PC version in sync (outside its remote gripper parts).")

    if failures:
        sys.exit("\n".join(failures))
