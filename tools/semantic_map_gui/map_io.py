from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml


class MapLoadError(Exception):
    """Raised when a ROS map yaml or image cannot be loaded."""


@dataclass
class MapMetadata:
    frame_id: str
    resolution: float
    width: int
    height: int
    origin: list[float]
    image: str
    image_path: Path
    yaml_path: Path


def load_yaml_file(path: str | Path) -> Any:
    yaml_path = Path(path).expanduser().resolve()
    if not yaml_path.exists():
        raise MapLoadError(f"YAML file not found: {yaml_path}")
    try:
        with yaml_path.open("r", encoding="utf-8") as handle:
            return yaml.safe_load(handle)
    except yaml.YAMLError as exc:
        raise MapLoadError(f"Failed to parse YAML file {yaml_path}: {exc}") from exc


def _parse_pgm_size(image_path: Path) -> tuple[int, int]:
    if not image_path.exists():
        raise MapLoadError(f"Map image not found: {image_path}")

    try:
        with image_path.open("rb") as handle:
            magic = handle.readline().strip()
            if magic not in {b"P2", b"P5"}:
                raise MapLoadError(
                    f"Unsupported PGM format in {image_path}: expected P2 or P5, got {magic!r}"
                )

            tokens: list[bytes] = []
            while len(tokens) < 3:
                line = handle.readline()
                if not line:
                    break
                line = line.split(b"#", 1)[0].strip()
                if not line:
                    continue
                tokens.extend(line.split())

            if len(tokens) < 3:
                raise MapLoadError(f"Incomplete PGM header in {image_path}")

            width = int(tokens[0])
            height = int(tokens[1])
            _maxval = int(tokens[2])
            return width, height
    except ValueError as exc:
        raise MapLoadError(f"Invalid numeric value in PGM header {image_path}: {exc}") from exc
    except OSError as exc:
        raise MapLoadError(f"Failed to read map image {image_path}: {exc}") from exc


def load_ros_map_metadata(path: str | Path) -> MapMetadata:
    yaml_path = Path(path).expanduser().resolve()
    data = load_yaml_file(yaml_path)
    if not isinstance(data, dict):
        raise MapLoadError(f"ROS map YAML must contain a mapping: {yaml_path}")

    image_value = data.get("image")
    resolution = data.get("resolution")
    origin = data.get("origin")

    if image_value is None:
        raise MapLoadError(f"Missing 'image' field in ROS map YAML: {yaml_path}")
    if resolution is None:
        raise MapLoadError(f"Missing 'resolution' field in ROS map YAML: {yaml_path}")
    if not isinstance(origin, list) or len(origin) != 3:
        raise MapLoadError(f"'origin' must be a 3-element list in ROS map YAML: {yaml_path}")

    image_path = Path(image_value)
    if not image_path.is_absolute():
        image_path = (yaml_path.parent / image_path).resolve()

    width, height = _parse_pgm_size(image_path)
    return MapMetadata(
        frame_id="map",
        resolution=float(resolution),
        width=width,
        height=height,
        origin=[float(value) for value in origin],
        image=str(image_path),
        image_path=image_path,
        yaml_path=yaml_path,
    )


def save_yaml_file(path: str | Path, data: dict[str, Any]) -> None:
    yaml_path = Path(path).expanduser().resolve()
    yaml_path.parent.mkdir(parents=True, exist_ok=True)
    with yaml_path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(data, handle, allow_unicode=True, sort_keys=False)
