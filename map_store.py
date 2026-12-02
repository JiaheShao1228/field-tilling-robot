"""Shared map paths and one-time migration of the robot's existing maps."""

import glob
import os
import shutil
import tempfile


MAP_DIR = os.path.expanduser('~/Desktop/Tarkbot_Maps')
LEGACY_MAP_DIR = os.path.expanduser('~/tarkbot/ros_ws/src/tarkbot_slam/maps')
REGION_DIR = os.path.expanduser('~/car_patrol/config')


def write_file(path, write):
    """Publish a complete file even if migration was interrupted earlier."""
    descriptor, temporary = tempfile.mkstemp(dir=os.path.dirname(path))
    try:
        with os.fdopen(descriptor, 'wb') as target:
            write(target)
            target.flush()
            os.fsync(target.fileno())
        os.rename(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def migrate_legacy_maps(source=LEGACY_MAP_DIR, destination=MAP_DIR):
    import yaml

    if not os.path.isdir(destination):
        os.makedirs(destination)
    complete = os.path.join(destination, '.legacy_maps_migrated')
    if os.path.isfile(complete):
        return []
    errors = []
    for original in sorted(glob.glob(os.path.join(source, '*.yaml'))):
        target = os.path.join(destination, os.path.basename(original))
        if os.path.isfile(target):
            continue
        try:
            with open(original, 'rb') as stream:
                config = yaml.safe_load(stream)
            image_path = os.path.join(source, config['image'])
            if not os.path.isfile(image_path):
                image_path = os.path.join(source, os.path.basename(image_path))
            image_name = os.path.splitext(os.path.basename(original))[0] + '.pgm'
            config['image'] = image_name
            with open(image_path, 'rb') as image:
                write_file(os.path.join(destination, image_name),
                           lambda stream: shutil.copyfileobj(image, stream))
            contents = yaml.safe_dump(config, default_flow_style=False).encode('utf-8')
            write_file(target, lambda stream: stream.write(contents))
        except (IOError, OSError, TypeError, ValueError, KeyError, yaml.YAMLError):
            errors.append(os.path.basename(original))
    if not errors:
        write_file(complete, lambda stream: stream.write(b'1\n'))
    return errors
