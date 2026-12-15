"""Read-only urban map catalogue used by the importer and packaged software."""

from interop.urban_maps import load_map, map_catalog as _catalog


def map_catalog():
    """New runs use the full map. The importer can still browse all resources."""
    return _catalog(('overture_full',))


def map_document(identifier):
    return load_map(identifier)
