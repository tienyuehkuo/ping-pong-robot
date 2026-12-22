"""Canonical ownership and static dependency contracts for domain packages."""

import ast
from pathlib import Path

import ping_pong_sim

PACKAGE = Path(ping_pong_sim.__file__).resolve().parent
CORE_DOMAINS = {
    'physics',
    'perception',
    'estimation',
    'planning',
    'control',
    'simulation',
    'scenarios',
    'evaluation',
}


def module_graph():
    modules = {
        'ping_pong_sim.' + '.'.join(path.relative_to(PACKAGE).with_suffix('').parts): path
        for path in PACKAGE.rglob('*.py')
        if path.name != '__init__.py'
    }
    graph = {name: set() for name in modules}
    for name, path in modules.items():
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.Import):
                graph[name].update(alias.name for alias in node.names if alias.name in modules)
            elif isinstance(node, ast.ImportFrom):
                base = node.module or ''
                if node.level:
                    base = '.'.join(name.split('.')[: -node.level] + ([base] if base else []))
                if base in modules:
                    graph[name].add(base)
                graph[name].update(
                    base + '.' + alias.name
                    for alias in node.names
                    if base + '.' + alias.name in modules
                )
    return graph


def test_package_root_has_no_flat_implementations():
    assert sorted(path.name for path in PACKAGE.glob('*.py')) == ['__init__.py']


def test_core_domains_do_not_import_applications_or_offline_commands():
    violations = [
        (module, dependency)
        for module, dependencies in module_graph().items()
        if module.split('.')[1] in CORE_DOMAINS
        for dependency in dependencies
        if dependency.split('.')[1] in {'demos', 'experiments'}
    ]
    assert not violations, violations


def test_static_module_dependency_graph_has_no_cycles():
    graph = module_graph()
    visited = set()
    active = []

    def visit(module):
        assert module not in active, active + [module]
        if module in visited:
            return
        active.append(module)
        for dependency in sorted(graph[module]):
            visit(dependency)
        active.pop()
        visited.add(module)

    for module in sorted(graph):
        visit(module)
