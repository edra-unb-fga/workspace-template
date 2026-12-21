"""Safe YAML loading with duplicate detection before PyYAML expands merges."""

import yaml
from yaml.constructor import ConstructorError
from yaml.nodes import MappingNode, ScalarNode, SequenceNode


class UniqueKeyLoader(yaml.SafeLoader):
    def construct_document(self, node):
        # Aliases share nodes. Validate the whole graph before any flatten_mapping
        # call can discard a merge key or mix inherited and explicit entries.
        seen = set()
        pending = [node]
        while pending:
            current = pending.pop()
            if current in seen:
                continue
            seen.add(current)
            if isinstance(current, SequenceNode):
                pending.extend(current.value)
            elif isinstance(current, MappingNode):
                self._check_keys(current)
                pending.extend(value for _, value in current.value)
        return super().construct_document(node)

    def _check_keys(self, node):
        keys = set()
        merge = object()
        for key, _ in node.value:
            if not isinstance(key, ScalarNode):
                raise ConstructorError(
                    'while constructing a mapping', node.start_mark, 'unhashable key', key.start_mark
                )
            if key.tag == 'tag:yaml.org,2002:merge':
                value = merge
            elif key.tag == 'tag:yaml.org,2002:value':
                value = key.value
            else:
                value = self.construct_object(key)
            if value in keys:
                raise ConstructorError(
                    'while constructing a mapping', node.start_mark, f'duplicate key {key.value!r}', key.start_mark
                )
            keys.add(value)


def load_unique(text):
    return yaml.load(text, Loader=UniqueKeyLoader)


def load_unique_all(text):
    return yaml.load_all(text, Loader=UniqueKeyLoader)
