"""Prevent silent loss of pytest coverage when a function name is reused."""
import ast
from pathlib import Path


def test_no_duplicate_module_test_names():
    for path in Path(__file__).parent.rglob('test_*.py'):
        names = {}
        for node in ast.parse(path.read_text()).body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith('test_'):
                assert node.name not in names, (
                    f'{path}:{node.lineno} shadows {node.name} on line {names[node.name]}')
                names[node.name] = node.lineno
