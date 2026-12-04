"""Named dock catalogue and acquisition state."""


def named_dock_ids(parameters):
    """Return dock names in catalogue order."""
    docks = parameters.get('docks')
    if not isinstance(docks, dict) or not docks:
        raise ValueError('docks must be a nonempty mapping for a named catalogue')
    if any(not isinstance(name, str) or not name or '.' in name or '/' in name for name in docks):
        raise ValueError('Dock IDs must be nonempty parameter-safe names')
    return list(docks)


class Selection:
    def __init__(self, docks):
        self.docks = docks
        self.dock_id = ''
        self.acquisition_id = ''

    def select(self, activate, dock_id, acquisition_id):
        if not acquisition_id:
            return False, 'acquisition_id must not be empty'
        if activate:
            if dock_id not in self.docks:
                return False, 'unknown dock_id'
            self.dock_id, self.acquisition_id = dock_id, acquisition_id
            return True, 'selected'
        if (dock_id, acquisition_id) != (self.dock_id, self.acquisition_id):
            return False, 'release does not match active acquisition'
        self.dock_id = self.acquisition_id = ''
        return True, 'released'
