"""Shared rules for the local two-team scene and its task editor."""

DAMAGE_TARGETS = {
    'UGV': ('UGV', 'TANK'),
    'TANK': ('UGV', 'TANK'),
    'PLANE': ('UGV', 'TANK', 'PLANE'),
    'QUAV': (),
}
TRACKABLE = frozenset(kind for targets in DAMAGE_TARGETS.values() for kind in targets)
GROUND_CONTACT_M = 8.0


def compatible(source_kind, target_kind):
    return target_kind in DAMAGE_TARGETS.get(source_kind, ())
