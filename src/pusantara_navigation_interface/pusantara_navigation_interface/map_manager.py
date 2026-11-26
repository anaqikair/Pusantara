"""Map discovery and validation for ROS 2 map_server YAML maps."""
from __future__ import annotations

import os
from pathlib import Path
from typing import Any
import yaml


class MapValidationError(ValueError):
    pass


class MapManager:
    SUPPORTED_IMAGES = {'.pgm', '.png', '.bmp', '.jpg', '.jpeg'}

    def __init__(self, maps_directory: str):
        self.maps_directory = Path(os.path.expandvars(os.path.expanduser(maps_directory))).resolve()
        self.maps_directory.mkdir(parents=True, exist_ok=True)

    def discover(self) -> list[str]:
        return sorted(
            str(path.resolve())
            for pattern in ('*.yaml', '*.yml')
            for path in self.maps_directory.glob(pattern)
            if path.is_file()
        )

    def inspect(self, yaml_path: str) -> dict[str, Any]:
        path = Path(os.path.expandvars(os.path.expanduser(yaml_path))).resolve()
        if not path.is_file():
            raise MapValidationError(f'Map YAML does not exist: {path}')
        try:
            with path.open('r', encoding='utf-8') as stream:
                data = yaml.safe_load(stream)
        except (OSError, yaml.YAMLError) as exc:
            raise MapValidationError(f'Cannot read map YAML: {exc}') from exc
        if not isinstance(data, dict):
            raise MapValidationError('Map YAML must contain a key/value mapping.')

        image_value = data.get('image')
        if not isinstance(image_value, str) or not image_value.strip():
            raise MapValidationError("Map YAML is missing a valid 'image' entry.")
        image_path = Path(os.path.expandvars(os.path.expanduser(image_value)))
        if not image_path.is_absolute():
            image_path = (path.parent / image_path).resolve()
        else:
            image_path = image_path.resolve()
        if not image_path.is_file():
            raise MapValidationError(
                f"Map image not found: {image_path}\n"
                'The image path in the YAML is resolved relative to the YAML file.'
            )
        if image_path.suffix.lower() not in self.SUPPORTED_IMAGES:
            raise MapValidationError(f'Unsupported map image format: {image_path.suffix}')

        try:
            resolution = float(data['resolution'])
            origin = data['origin']
            if resolution <= 0:
                raise ValueError('resolution must be positive')
            if not isinstance(origin, list) or len(origin) != 3:
                raise ValueError('origin must contain [x, y, yaw]')
            [float(value) for value in origin]
            for key in ('negate', 'occupied_thresh', 'free_thresh'):
                if key not in data:
                    raise ValueError(f'missing required key: {key}')
        except (KeyError, TypeError, ValueError) as exc:
            raise MapValidationError(f'Invalid map metadata: {exc}') from exc

        return {
            'yaml': str(path),
            'image': str(image_path),
            'resolution': resolution,
            'origin': [float(value) for value in origin],
            'mode': data.get('mode', 'trinary'),
            'size_bytes': image_path.stat().st_size,
        }
