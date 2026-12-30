"""Public algorithms require only Core and optional image libraries."""

import ast
import sys
from pathlib import Path

from hamcrest import assert_that, equal_to


def test_the_algorithms_cannot_import_a_backend_or_middleware() -> None:
    root = Path(__file__).parents[1] / "src"
    dependencies = set()
    for path in root.rglob("*.py"):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if isinstance(node, ast.ImportFrom) and node.module:
                dependencies.add(node.module.partition(".")[0])
            elif isinstance(node, ast.Import):
                dependencies.update(
                    name.name.partition(".")[0] for name in node.names
                )
    assert_that(
        dependencies
        - sys.stdlib_module_names
        - {"robocell_algorithms", "robocell_core", "numpy", "cv2"},
        equal_to(set()),
        "The algorithms did not stay independent of the backends",
    )
