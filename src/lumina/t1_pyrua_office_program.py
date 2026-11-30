"""Run task-scoped Python syntax against explicitly supplied simulation tools."""

import ast


class ProgramError(ValueError):
    pass


class YieldObservation(Exception):
    pass


class FinishTask(Exception):
    pass


class Program:
    def __init__(self, tools):
        self.tools = dict(tools)
        self.values = {}

    def run(self, source):
        try:
            tree = ast.parse(source)
        except SyntaxError as error:
            raise ProgramError(str(error)) from error
        self._check_block(tree.body)
        try:
            self._execute(tree.body)
        except YieldObservation:
            return "observation"
        except FinishTask:
            return "finished"
        return "cell_complete"

    def _check_block(self, statements):
        for line in statements:
            if isinstance(line, ast.If):
                self._check_value(line.test)
                self._check_block(line.body)
                self._check_block(line.orelse)
            elif isinstance(line, ast.Expr) and isinstance(line.value, ast.Call):
                self._check_call(line.value)
            elif (isinstance(line, ast.Assign) and len(line.targets) == 1
                  and isinstance(line.targets[0], ast.Name) and line.targets[0].id != "robo"):
                if isinstance(line.value, ast.Call):
                    self._check_call(line.value)
                else:
                    self._check_value(line.value)
            else:
                raise ProgramError(f"Unsupported statement at line {line.lineno}")

    def _check_call(self, call):
        fn = call.func
        if (not isinstance(fn, ast.Attribute) or not isinstance(fn.value, ast.Name)
                or fn.value.id != "robo" or fn.attr not in self.tools or call.keywords):
            raise ProgramError("Use an advertised robo method with positional arguments")
        for arg in call.args:
            self._check_value(arg)

    def _check_value(self, node):
        if isinstance(node, (ast.Constant, ast.Name)):
            return
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and not node.attr.startswith("_"):
            return
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.Not):
            self._check_value(node.operand)
            return
        if isinstance(node, ast.BoolOp) and isinstance(node.op, (ast.And, ast.Or)):
            for operand in node.values:
                self._check_value(operand)
            return
        if isinstance(node, ast.Compare) and len(node.ops) == 1 and isinstance(node.ops[0], (ast.Eq, ast.NotEq)):
            self._check_value(node.left)
            self._check_value(node.comparators[0])
            return
        raise ProgramError("Expected a literal, receipt field, or a simple condition")

    def _value(self, node):
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, (ast.Name, ast.Attribute)):
            key = node.id if isinstance(node, ast.Name) else node.value.id
            if key not in self.values:
                raise ProgramError(f"Unknown variable {key}")
            value = self.values[key]
            if isinstance(node, ast.Attribute):
                if not isinstance(value, dict) or node.attr not in value:
                    raise ProgramError(f"Receipt {key} has no field {node.attr}")
                return value[node.attr]
            return value
        if isinstance(node, ast.UnaryOp):
            return not self._value(node.operand)
        if isinstance(node, ast.BoolOp):
            is_and = isinstance(node.op, ast.And)
            for operand in node.values[:-1]:
                value = self._value(operand)
                if bool(value) != is_and:
                    return value
            return self._value(node.values[-1])
        equal = self._value(node.left) == self._value(node.comparators[0])
        return equal if isinstance(node.ops[0], ast.Eq) else not equal

    def _call(self, node):
        try:
            return self.tools[node.func.attr](*(self._value(arg) for arg in node.args))
        except TypeError as error:
            raise ProgramError(f"Invalid {node.func.attr} arguments: {error}") from error

    def _execute(self, statements):
        for line in statements:
            if isinstance(line, ast.If):
                self._execute(line.body if self._value(line.test) else line.orelse)
            elif isinstance(line, ast.Expr):
                self._call(line.value)
            else:
                self.values[line.targets[0].id] = (
                    self._call(line.value) if isinstance(line.value, ast.Call) else self._value(line.value)
                )
