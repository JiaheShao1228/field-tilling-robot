"""Per-map scan boundary; the saved occupancy map is never modified."""
from __future__ import division
import glob
import hashlib
import json
import math
import os
import re
import tempfile


def _polygon(points):
    if not isinstance(points, list) or len(points) < 3:
        raise ValueError('Scan region needs at least three vertices')
    result = []
    for point in points:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ValueError('Invalid scan region vertex')
        x, y = float(point[0]), float(point[1])
        if math.isnan(x) or math.isnan(y) or math.isinf(x) or math.isinf(y):
            raise ValueError('Non-finite scan region vertex')
        result.append((x, y))
    return result


def load_region(path, map_name=None):
    if not path:
        return None
    with open(path, 'r') as source:
        data = json.load(source)
    if map_name and data.get('map_name') != map_name:
        raise ValueError('Scan region belongs to another map')
    return _polygon(data.get('polygon'))


def save_region(path, map_name, polygon, fingerprint=None):
    """Write a validated scan boundary for one map, replacing any older file."""
    points = _polygon(polygon)
    folder = os.path.dirname(path)
    if folder and not os.path.isdir(folder):
        os.makedirs(folder)
    data = {'map_name': map_name, 'polygon': [list(point) for point in points]}
    if fingerprint:
        data['map_md5'] = fingerprint
    descriptor, temporary = tempfile.mkstemp(
        dir=folder or '.', prefix='region_', suffix='.json')
    try:
        with os.fdopen(descriptor, 'w') as target:
            json.dump(data, target, indent=2)
            target.flush()
            os.fsync(target.fileno())
        replace = getattr(os, 'replace', os.rename)
        replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _image_path(yaml_path):
    try:
        with open(yaml_path, 'r') as source:
            text = source.read()
    except IOError:
        return ''
    match = re.search(r'^image:\s*(.+?)\s*$', text, re.M)
    if not match:
        return ''
    image = match.group(1).strip('\'"')
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(yaml_path), image)
    return image


def _digest(path):
    checksum = hashlib.md5()
    with open(path, 'rb') as source:
        while True:
            chunk = source.read(1024 * 1024)
            if not chunk:
                break
            checksum.update(chunk)
    return checksum.hexdigest()


def map_digest(map_name, map_dir):
    """MD5 of a map's image, empty when the map cannot be read."""
    image = _image_path(os.path.join(map_dir, map_name + '.yaml'))
    if not image or not os.path.isfile(image):
        return ''
    try:
        return _digest(image)
    except (IOError, OSError):
        return ''


def region_for_map(map_name, map_dir, region_dir):
    """Return the scan region path for a map, deriving one for autosaves.

    ``room_autosave_A/B`` are snapshots written while mapping, so they have no
    boundary of their own.  When such a snapshot is byte-identical to a saved
    room map that does have a boundary, inherit that boundary under the
    autosave name.  Identical image bytes guarantee the coordinates match.
    A boundary derived for an older snapshot is discarded once the snapshot
    changes, so a later mapping run cannot inherit stale coordinates.
    """
    direct = os.path.join(region_dir, map_name + '_scan_region.json')
    if not map_name.startswith('room_autosave_'):
        return direct if os.path.isfile(direct) else ''
    source = _image_path(os.path.join(map_dir, map_name + '.yaml'))
    if not source or not os.path.isfile(source):
        return ''
    try:
        wanted = _digest(source)
    except (IOError, OSError):
        return ''
    if os.path.isfile(direct):
        try:
            with open(direct, 'r') as source_file:
                current = json.load(source_file)
            if not current.get('map_md5') or current.get('map_md5') == wanted:
                return direct
        except (IOError, OSError, ValueError):
            pass
    matches = []
    for yaml_path in glob.glob(os.path.join(map_dir, 'room_*.yaml')):
        name = os.path.basename(yaml_path)[:-5]
        if name.startswith('room_autosave_'):
            continue
        region = os.path.join(region_dir, name + '_scan_region.json')
        if not os.path.isfile(region):
            continue
        image = _image_path(yaml_path)
        if not image or not os.path.isfile(image):
            continue
        try:
            if _digest(image) != wanted:
                continue
        except (IOError, OSError):
            continue
        matches.append((os.path.getmtime(yaml_path), region))
    if not matches:
        return ''
    source_region = max(matches)[1]
    try:
        with open(source_region, 'r') as source_file:
            polygon = json.load(source_file).get('polygon')
        save_region(direct, map_name, polygon, fingerprint=wanted)
    except (IOError, OSError, ValueError, TypeError):
        return ''
    return direct