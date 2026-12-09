"""Name -> skill factory, plus machine-readable descriptions for planners/UI."""


class Registry:
    def __init__(self):
        self._factories = {}

    def register(self, name, factory):
        if name in self._factories:
            raise ValueError(f'Skill {name!r} already registered')
        self._factories[name] = factory

    def create(self, name):
        if name not in self._factories:
            raise ValueError(f'Unknown skill {name!r}')
        return self._factories[name]()

    def names(self):
        return sorted(self._factories)

    def describe(self):
        """List usable as an LLM tool catalogue: name, description, parameter JSON schema."""
        result = []
        for name in self.names():
            skill = self._factories[name]()
            result.append({'name': name, 'description': skill.description, 'params_schema': skill.params_schema})
        return result
