"""The package layout, enforced.

The package is flat: three nodes (``*_node.py``) and the libraries they share.
One rule holds it together: no module imports a node. Nodes talk over ROS
topics and services; a node that imports another node has quietly become one
process with two names, and a library that imports a node has grown one.
"""

import ast
import os

import pytest

PACKAGE = "amiga_shedding_agents"
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(os.path.dirname(HERE), PACKAGE)

MODULES = sorted(n[:-3] for n in os.listdir(ROOT) if n.endswith(".py"))


def _imports(path: str):
    """Package-internal modules this file imports, as bare module names."""
    tree = ast.parse(open(path).read())
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                parts = alias.name.split(".")
                if parts[0] == PACKAGE and len(parts) > 1:
                    yield parts[1]
        elif isinstance(node, ast.ImportFrom):
            if node.level == 1 or node.module == PACKAGE:
                if node.module and node.module != PACKAGE:
                    yield node.module.split(".")[0]
                else:
                    for alias in node.names:
                        yield alias.name
            elif node.module and node.module.startswith(PACKAGE + "."):
                yield node.module.split(".")[1]


def test_package_is_flat():
    """No subpackages: the layout is the list of files."""
    subdirs = [
        n
        for n in os.listdir(ROOT)
        if os.path.isdir(os.path.join(ROOT, n)) and n != "__pycache__"
    ]
    assert not subdirs, f"flatten or extend this test: {subdirs}"


@pytest.mark.parametrize("module", MODULES)
def test_no_module_imports_a_node(module):
    for imported in _imports(os.path.join(ROOT, module + ".py")):
        assert not imported.endswith(
            "_node"
        ), f"{module} imports the node {imported}; use a topic or a service"
