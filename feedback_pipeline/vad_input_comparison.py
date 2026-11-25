"""Read literal VAD calibration matrices without importing or executing agent code."""
import ast
import copy
from pathlib import Path

import numpy as np


class _ArrayLiterals(ast.NodeTransformer):
    def visit_Call(self, node):
        if (not isinstance(node.func, ast.Attribute) or not isinstance(node.func.value, ast.Name) or
                node.func.value.id != 'np' or node.func.attr != 'array' or len(node.args) != 1 or node.keywords):
            raise ValueError('unexpected expression in agent matrices')
        return self.visit(node.args[0])


def agent_matrix_literals(path, name):
    module = ast.parse(Path(path).read_text())
    for node in ast.walk(module):
        if isinstance(node, ast.Assign) and any(isinstance(target, ast.Attribute) and
                isinstance(target.value, ast.Name) and target.value.id == 'self' and target.attr == name
                for target in node.targets):
            literal = _ArrayLiterals().visit(copy.deepcopy(node.value))
            return {key: np.asarray(value, dtype=np.float64) for key, value in ast.literal_eval(literal).items()}
    raise ValueError('agent does not define ' + name)
