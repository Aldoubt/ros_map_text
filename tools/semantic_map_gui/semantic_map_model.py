from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


def round3(value: float) -> float:
    return round(float(value), 3)


@dataclass
class MapInfo:
    frame_id: str
    resolution: float
    width: int
    height: int
    origin: list[float]
    image: str

    @property
    def origin_x(self) -> float:
        return float(self.origin[0])

    @property
    def origin_y(self) -> float:
        return float(self.origin[1])

    def pixel_to_map(self, u: float, v: float) -> tuple[float, float]:
        x = self.origin_x + (u + 0.5) * self.resolution
        y = self.origin_y + (self.height - v - 0.5) * self.resolution
        return x, y

    def map_to_pixel(self, x: float, y: float) -> tuple[float, float]:
        u = (x - self.origin_x) / self.resolution - 0.5
        v = self.height - ((y - self.origin_y) / self.resolution) - 0.5
        return u, v

    def to_dict(self) -> dict[str, Any]:
        return {
            "frame_id": self.frame_id,
            "resolution": round3(self.resolution),
            "width": int(self.width),
            "height": int(self.height),
            "origin": [round3(value) for value in self.origin],
            "image": self.image,
        }


@dataclass
class TaskPoint:
    name: str
    type: str
    x: float
    y: float
    yaw: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "type": self.type,
            "pose": {"x": round3(self.x), "y": round3(self.y), "yaw": round3(self.yaw)},
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "TaskPoint":
        pose = data.get("pose", {})
        return cls(
            name=str(data.get("name", "unnamed_pose")),
            type=str(data.get("type", "start")),
            x=float(pose.get("x", 0.0)),
            y=float(pose.get("y", 0.0)),
            yaw=float(pose.get("yaw", 0.0)),
        )


@dataclass
class Zone:
    name: str
    type: str
    polygon: list[list[float]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "type": self.type,
            "polygon": [[round3(x), round3(y)] for x, y in self.polygon],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Zone":
        polygon = [[float(x), float(y)] for x, y in data.get("polygon", [])]
        return cls(
            name=str(data.get("name", "unnamed_zone")),
            type=str(data.get("type", "task_area")),
            polygon=polygon,
        )


@dataclass
class Route:
    name: str
    type: str
    points: list[list[float]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "type": self.type,
            "points": [[round3(x), round3(y)] for x, y in self.points],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Route":
        points = [[float(x), float(y)] for x, y in data.get("points", [])]
        return cls(
            name=str(data.get("name", "unnamed_route")),
            type=str(data.get("type", "reference_path")),
            points=points,
        )


@dataclass
class SemanticMap:
    map_info: MapInfo
    task_points: list[TaskPoint] = field(default_factory=list)
    zones: list[Zone] = field(default_factory=list)
    routes: list[Route] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "map": self.map_info.to_dict(),
            "task_points": [item.to_dict() for item in self.task_points],
            "zones": [item.to_dict() for item in self.zones],
            "routes": [item.to_dict() for item in self.routes],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "SemanticMap":
        map_data = data.get("map", {})
        map_info = MapInfo(
            frame_id=str(map_data.get("frame_id", "map")),
            resolution=float(map_data.get("resolution", 0.0)),
            width=int(map_data.get("width", 0)),
            height=int(map_data.get("height", 0)),
            origin=[float(value) for value in map_data.get("origin", [0.0, 0.0, 0.0])],
            image=str(map_data.get("image", "")),
        )
        return cls(
            map_info=map_info,
            task_points=[TaskPoint.from_dict(item) for item in data.get("task_points", [])],
            zones=[Zone.from_dict(item) for item in data.get("zones", [])],
            routes=[Route.from_dict(item) for item in data.get("routes", [])],
        )
