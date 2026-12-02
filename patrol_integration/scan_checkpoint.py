"""Persistent progress for the last unfinished coverage mission."""
import errno
import hashlib
import json
import os
import tempfile

import numpy as np


PATH = os.path.expanduser('~/.ros/car_dashboard/scan_checkpoint.json')
VERSION = 1


def fingerprint(grid_map, polygon, settings):
    occupancy, resolution, origin = grid_map
    metadata = [occupancy.shape, resolution, origin, polygon, settings]
    digest = hashlib.sha256(json.dumps(metadata, separators=(',', ':')).encode('ascii'))
    digest.update(np.asarray(occupancy, dtype=np.int8).tobytes())
    return digest.hexdigest()


def read_checkpoint(path):
    try:
        with open(path, 'r') as source:
            data = json.load(source)
    except IOError as exc:
        if exc.errno == errno.ENOENT:
            return None
        raise
    if not isinstance(data, dict) or data.get('version') != VERSION:
        raise ValueError('Invalid scan checkpoint version')
    return data


def summary(data):
    if not data:
        return None
    return {key: data[key] for key in (
        'id', 'map_name', 'saved_at', 'index', 'total', 'coverage', 'home')}


def write_checkpoint(path, data):
    folder = os.path.dirname(path)
    if not os.path.isdir(folder):
        try:
            os.makedirs(folder)
        except OSError as exc:
            if exc.errno != errno.EEXIST:
                raise
    fd, temp = tempfile.mkstemp(prefix='.scan_checkpoint_', dir=folder)
    try:
        with os.fdopen(fd, 'w') as target:
            json.dump(data, target, separators=(',', ':'), allow_nan=False)
            target.flush()
            os.fsync(target.fileno())
        getattr(os, 'replace', os.rename)(temp, path)
        if os.name == 'posix':
            directory = os.open(folder, os.O_RDONLY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
    finally:
        if os.path.exists(temp):
            os.unlink(temp)
