"""Discover repository sources and retain locations while parsing them."""

import argparse
import ast
import contextlib
import io
import os
import re
import tokenize
from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path
from xml.parsers import expat

import yaml

import yamlio

YAML = {'.yaml', '.yml', '.rviz'}
CPP = {'.h', '.hh', '.hpp', '.hxx', '.c', '.cc', '.cpp', '.cxx', '.ipp'}
XML = {'.xml', '.sdf', '.urdf', '.xacro'}
SUFFIXES = YAML | CPP | XML | {'.py', '.md', '.sh', '.cmake', '.launch', '.msg', '.srv', '.action'}
SKIP = {
    '.git',
    '.edra',
    '.runtime',
    '.venv',
    'venv',
    '.pytest_cache',
    '.ruff_cache',
    '__pycache__',
    'artifacts',
    'node_modules',
}
# Keep strings separate from code and comments, including multiline raw strings.
C_TOKENS = re.compile(
    r'(?P<raw>R"(?P<delim>[^\s()\\]{0,16})\((?P<body>.*?)\)(?P=delim)")'
    r"""|(?P<quoted>"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')"""
    r'|(?P<comment>//[^\n]*|/\*.*?\*/)',
    re.S,
)
# Shell here-documents and CMake bracket arguments can contain whole lines
# that look like directives. Consume them before looking for hash comments.
HASH_TOKENS = re.compile(
    r"""<<-?\s*["']?(?P<end>\w+)["']?[^\n]*\n.*?^\t*(?P=end)$"""
    r'|\[(?P<eq>=*)\[.*?\](?P=eq)\]'
    r"""|'[^']*'|"(?:\\.|[^"\\])*"|(?<!\S)#(?P<comment>[^\n]*)""",
    re.M | re.S,
)


def repository_files(root):
    def fail(error):
        raise error

    for directory, dirs, names in os.walk(root, onerror=fail):
        folder = Path(directory).relative_to(root)
        dirs[:] = [
            d
            for d in dirs
            if d not in SKIP
            and not re.fullmatch(r'(build|install|log)(-.*)?', d)
            and (folder / d).as_posix() not in {'src/px4_msgs', 'docs/benchmarks'}
            and not (folder.parts[:1] == ('tests',) and d == 'fixtures')
        ]
        for name in names:
            path = folder / name
            if not (root / path).is_symlink():
                yield path


def sources(root):
    return {
        path.as_posix(): Source(path, (root / path).read_text(encoding='utf-8'))
        for path in sorted(repository_files(root), key=Path.as_posix)
        if path.suffix in SUFFIXES or path.name in {'CMakeLists.txt', 'demo', 'Dockerfile'}
    }


def is_shell(path):
    if path.suffix == '.sh':
        return True
    if path.suffix or path.parts[0] not in {'tools', 'docker'}:
        return False
    with path.open('rb') as handle:
        return bool(re.match(rb'^#!\s*(?:/\S*/)?(?:env\s+(?:-S\s+)?)?(?:bash|sh)(?:\s|$)', handle.readline(256)))


def main():
    parser = argparse.ArgumentParser(description='List repository sources, one path per line.')
    parser.add_argument('kind', choices=('cpp', 'shell'))
    args = parser.parse_args()
    matches = is_shell if args.kind == 'shell' else lambda path: path.suffix in CPP
    for path in sorted(repository_files(Path('.')), key=Path.as_posix):
        if matches(path):
            name = path.as_posix()
            if '\n' in name:
                parser.error(f'Newline in source path: {name!r}')
            print('./' + name if name.startswith('-') else name)


def argument(call, index, keyword):
    if index < len(call.args):
        return call.args[index]
    return next((kw.value for kw in call.keywords if kw.arg == keyword), None)


def literal(node):
    return node.value if isinstance(node, ast.Constant) else None


def blank(match):
    return re.sub(r'[^\n]', ' ', match[0])


@dataclass
class Xml:
    elements: list = field(default_factory=list)
    comments: list = field(default_factory=list)
    content: list = field(default_factory=list)
    records: list = field(default_factory=list)
    invalid_comments: set = field(default_factory=set)
    error: expat.ExpatError | None = None


@dataclass
class Source:
    path: Path
    text: str

    @property
    def name(self):
        return self.path.as_posix()

    @property
    def suffix(self):
        return self.path.suffix

    def location(self, offset):
        return self.text.count('\n', 0, offset) + 1, offset - self.text.rfind('\n', 0, offset)

    @cached_property
    def tree(self):
        return ast.parse(self.text, filename=self.name)

    @cached_property
    def nodes(self):
        return list(ast.walk(self.tree))

    @cached_property
    def parents(self):
        return {child: parent for parent in self.nodes for child in ast.iter_child_nodes(parent)}

    @cached_property
    def imports(self):
        bindings = {}
        for node in self.nodes:
            if isinstance(node, ast.Import):
                for item in node.names:
                    if item.asname:
                        bindings[item.asname] = item.name
                    else:
                        name = item.name.split('.')[0]
                        bindings[name] = name
            elif isinstance(node, ast.ImportFrom):
                for item in node.names:
                    bindings[item.asname or item.name] = f'{node.module}.{item.name}'
        return bindings

    @cached_property
    def aliases(self):
        # A simple assignment can bind a shorter name to an imported symbol.
        bindings = self.imports.copy()
        for node in self.nodes:
            if isinstance(node, ast.Assign) and isinstance(node.value, ast.Name | ast.Attribute):
                base, dot, suffix = ast.unparse(node.value).partition('.')
                if base in bindings:
                    for target in node.targets:
                        if isinstance(target, ast.Name):
                            bindings[target.id] = bindings[base] + dot + suffix
        return bindings

    def symbol(self, node):
        if isinstance(node, ast.Name):
            return self.aliases.get(node.id, node.id)
        if isinstance(node, ast.Attribute):
            return f'{self.symbol(node.value)}.{node.attr}'
        return ''

    @cached_property
    def yaml_result(self):
        try:
            return list(yamlio.load_unique_all(self.text)), None
        except yaml.YAMLError as error:
            return [], error

    @property
    def documents(self):
        return self.yaml_result[0]

    @cached_property
    def yaml_scalars(self):
        tokens = []
        with contextlib.suppress(yaml.YAMLError):
            tokens.extend(t for t in yaml.scan(self.text) if isinstance(t, yaml.ScalarToken))
        return tokens

    @cached_property
    def xml(self):
        parser = expat.ParserCreate()
        xml = Xml()
        stack = []

        def position():
            return parser.CurrentLineNumber, parser.CurrentColumnNumber + 1

        def start(tag, attrs):
            pos = position()
            stack.append([tag, None, [], pos])
            xml.elements.append((tag, attrs, pos))

        def content(text):
            if not stack:
                return
            frame = stack[-1]
            if frame[1] is None and text.strip():
                lead = len(text) - len(text.lstrip())
                line, col = position()
                prefix = text[:lead]
                if '\n' in prefix:
                    line += prefix.count('\n')
                    col = len(prefix.rsplit('\n', 1)[1]) + 1
                else:
                    col += lead
                frame[1] = (line, col)
            frame[2].append(text)

        def end(_tag):
            tag_path = tuple(item[0] for item in stack)
            tag, pos, chunks, start_pos = stack.pop()
            joined = ''.join(chunks).strip()
            xml.records.append((tag_path, joined, start_pos))
            if joined and pos is not None:
                xml.content.append((tag, joined, pos))

        parser.StartElementHandler = start
        parser.EndElementHandler = end
        parser.CharacterDataHandler = content
        parser.CommentHandler = lambda text: xml.comments.append((*position(), text.replace(' - - ', ' -- ', 1)))
        # XML forbids a double hyphen inside a comment. Rewrite temporarily so
        # element/attribute checks still run, while recording raw `--` positions
        # for EDRA000 and preserving the original Expat validation error.
        line_shifts = {}

        def rewrite(match):
            line, col = self.location(match.start())
            end_line = line + match[1].count('\n')
            xml.invalid_comments.add((line, col + line_shifts.get(line, 0)))
            line_shifts[end_line] = line_shifts.get(end_line, 0) + 1
            return f'{match[1]} - - '

        text = re.sub(r'(<!--\s*edra: allow \S+) -- ', rewrite, self.text)
        try:
            parser.Parse(text, True)
            if text != self.text:
                expat.ParserCreate().Parse(self.text, True)
        except expat.ExpatError as error:
            xml.error = error
        return xml

    @cached_property
    def cpp_code(self):
        return C_TOKENS.sub(blank, self.text)

    @cached_property
    def cpp_no_comments(self):
        return C_TOKENS.sub(lambda m: blank(m) if m['comment'] else m[0], self.text)

    def strings(self):
        if self.suffix == '.py':
            for node in self.nodes:
                if isinstance(literal(node), str):
                    yield node.value, node
        elif self.suffix in CPP:
            for match in C_TOKENS.finditer(self.text):
                if match['raw'] or match['quoted']:
                    yield match['body'] if match['raw'] else match[0][1:-1], self.location(match.start())
        elif self.suffix in YAML:
            for token in self.yaml_scalars:
                yield token.value, (token.start_mark.line + 1, token.start_mark.column + 1)
        elif self.suffix in XML:
            for _, attrs, pos in self.xml.elements:
                for value in attrs.values():
                    yield value, pos
            for _, value, pos in self.xml.content:
                yield value, pos
        elif self.suffix != '.md':
            for number, line in enumerate(self.text.splitlines(), 1):
                for match in re.finditer(r"""[^\s"'()]+""", line.partition('#')[0]):
                    yield match[0], (number, match.start() + 1)

    def comments(self):
        if 'edra:' not in self.text:
            return
        if self.suffix == '.py':
            for token in tokenize.generate_tokens(io.StringIO(self.text).readline):
                if token.type == tokenize.COMMENT:
                    yield token.start[0], token.start[1] + 1, token.string[1:]
        elif self.suffix in CPP:
            for match in C_TOKENS.finditer(self.text):
                if match['comment'] and match[0].startswith('//'):
                    yield *self.location(match.start()), match[0][2:]
        elif self.suffix in XML:
            yield from self.xml.comments
        elif self.suffix in YAML:
            for match in re.finditer(r'(?<!\S)#([^\n]*)', self.text):
                if not any(t.start_mark.index <= match.start() < t.end_mark.index for t in self.yaml_scalars):
                    yield *self.location(match.start()), match[1]
        elif self.suffix != '.md':
            for match in HASH_TOKENS.finditer(self.text):
                if match['comment']:
                    yield *self.location(match.start()), match['comment']


if __name__ == '__main__':
    main()
