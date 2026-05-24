from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

from map_io import MapLoadError, load_ros_map_metadata, load_yaml_file, save_yaml_file
from semantic_map_model import MapInfo, Route, SemanticMap, TaskPoint, Zone

try:
    from PySide6.QtCore import QPointF, QRectF, Qt, Signal
    from PySide6.QtGui import QAction, QColor, QPainter, QPen, QPixmap, QPolygonF
    from PySide6.QtWidgets import (
        QApplication,
        QAbstractItemView,
        QCheckBox,
        QComboBox,
        QDialog,
        QDialogButtonBox,
        QDoubleSpinBox,
        QFileDialog,
        QFormLayout,
        QGraphicsPixmapItem,
        QGraphicsScene,
        QGraphicsView,
        QHBoxLayout,
        QLabel,
        QLineEdit,
        QListWidget,
        QListWidgetItem,
        QMainWindow,
        QMessageBox,
        QPushButton,
        QPlainTextEdit,
        QSplitter,
        QToolBar,
        QVBoxLayout,
        QWidget,
    )
except ImportError as exc:
    print(
        "PySide6 is not installed. Please install dependencies first, "
        "for example: python3 -m pip install -r tools/semantic_map_gui/requirements.txt",
        file=sys.stderr,
    )
    raise


POSE_TYPES = ["start", "goal", "pickup", "place", "wait"]
ZONE_TYPES = ["start_area", "task_area", "no_go_zone", "slow_zone", "operation_zone"]
ROUTE_TYPES = ["reference_path"]
LINE_ROUTE_TYPES = ["boundary_line", "reference_path"]
TYPE_OPTIONS_BY_KIND = {
    "pose": POSE_TYPES,
    "polygon": ZONE_TYPES,
    "route": sorted(set(ROUTE_TYPES + LINE_ROUTE_TYPES)),
}

TRANSLATIONS = {
    "en": {
        "window_title": "Semantic Map GUI",
        "tools_toolbar": "Tools",
        "open_yaml": "Open Semantic YAML",
        "save_yaml": "Save Semantic YAML",
        "select": "Select",
        "add_pose": "Add Pose",
        "add_box_zone": "Add Box Zone",
        "add_polygon": "Add Polygon",
        "add_line": "Add Line",
        "add_route": "Add Route",
        "snap": "Snap",
        "rect_lock": "Rect Lock",
        "objects": "Objects",
        "name": "Name",
        "type": "Type",
        "yaw": "Yaw",
        "center_x": "Center X (m)",
        "center_y": "Center Y (m)",
        "move_dx": "Move dX (m)",
        "move_dy": "Move dY (m)",
        "move_button": "Move By dx/dy (m)",
        "set_center": "Set Center To x/y (m)",
        "label_size": "Label Size",
        "show_origin": "Show Origin",
        "yaml_preview": "YAML Preview",
        "delete_selected": "Delete Selected",
        "refresh_preview": "Refresh YAML Preview",
        "language": "Language",
        "status_idle": "u: -, v: -, x: -, y: -",
        "add_pose_title": "Add Pose",
        "add_polygon_title": "Add Polygon",
        "add_route_title": "Add Route",
        "error_title": "Semantic Map GUI",
        "err_rect_points": "Rectangle zone requires 4 corner points.",
        "err_zone_name": "Zone name cannot be empty.",
        "err_line_points": "Line requires 2 points.",
        "err_line_length": "Line length is too small.",
        "err_line_name": "Line name cannot be empty.",
        "err_pose_name": "Pose name cannot be empty.",
        "err_polygon_points": "Polygon requires at least 3 points.",
        "err_polygon_name": "Polygon name cannot be empty.",
        "err_route_points": "Route requires at least 2 points.",
        "err_route_name": "Route name cannot be empty.",
        "err_delete_select": "Please select an object from the Objects list before deleting.",
        "err_move_select": "Please select an object before moving it.",
        "err_center_select": "Please select an object before setting its center.",
        "err_map_mismatch": "The semantic map references a different image than the currently loaded ROS map.",
        "err_save_yaml": "Failed to save semantic map YAML: {error}",
        "open_dialog": "Open semantic map",
        "save_dialog": "Save semantic map",
        "yaml_filter": "YAML Files (*.yaml *.yml)",
    },
    "zh": {
        "window_title": "语义地图标注工具",
        "tools_toolbar": "工具",
        "open_yaml": "打开语义 YAML",
        "save_yaml": "保存语义 YAML",
        "select": "选择",
        "add_pose": "添加 Pose",
        "add_box_zone": "添加矩形区域",
        "add_polygon": "添加多边形",
        "add_line": "添加直线",
        "add_route": "添加路径",
        "snap": "吸附",
        "rect_lock": "矩形约束",
        "objects": "对象列表",
        "name": "名称",
        "type": "类型",
        "yaw": "朝向",
        "center_x": "中心 X (米)",
        "center_y": "中心 Y (米)",
        "move_dx": "平移 dX (米)",
        "move_dy": "平移 dY (米)",
        "move_button": "按 dX/dY 平移",
        "set_center": "设置中心到 x/y",
        "label_size": "文字大小",
        "show_origin": "显示原点",
        "yaml_preview": "YAML 预览",
        "delete_selected": "删除选中对象",
        "refresh_preview": "刷新 YAML 预览",
        "language": "语言",
        "status_idle": "u: -, v: -, x: -, y: -",
        "add_pose_title": "添加 Pose",
        "add_polygon_title": "添加多边形",
        "add_route_title": "添加路径",
        "error_title": "语义地图标注工具",
        "err_rect_points": "矩形区域需要 4 个角点。",
        "err_zone_name": "区域名称不能为空。",
        "err_line_points": "直线需要 2 个点。",
        "err_line_length": "直线长度太小。",
        "err_line_name": "直线名称不能为空。",
        "err_pose_name": "Pose 名称不能为空。",
        "err_polygon_points": "多边形至少需要 3 个点。",
        "err_polygon_name": "多边形名称不能为空。",
        "err_route_points": "路径至少需要 2 个点。",
        "err_route_name": "路径名称不能为空。",
        "err_delete_select": "请先在对象列表或地图上选中一个对象再删除。",
        "err_move_select": "请先选中一个对象再移动。",
        "err_center_select": "请先选中一个对象再设置中心点。",
        "err_map_mismatch": "导入的语义地图引用了与当前底图不同的图像。",
        "err_save_yaml": "保存语义地图 YAML 失败: {error}",
        "open_dialog": "打开语义地图",
        "save_dialog": "保存语义地图",
        "yaml_filter": "YAML 文件 (*.yaml *.yml)",
    },
}


def point_in_polygon(x: float, y: float, polygon: list[list[float]]) -> bool:
    inside = False
    count = len(polygon)
    if count < 3:
        return False
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        intersects = ((y1 > y) != (y2 > y)) and (
            x < (x2 - x1) * (y - y1) / ((y2 - y1) or 1e-12) + x1
        )
        if intersects:
            inside = not inside
    return inside


def distance_point_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx = bx - ax
    dy = by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    return math.hypot(px - proj_x, py - proj_y)


def distance_point_to_point(px: float, py: float, qx: float, qy: float) -> float:
    return math.hypot(px - qx, py - qy)


def get_object_center(kind: str, item) -> tuple[float, float]:
    if kind == "pose":
        return item.x, item.y
    points = item.polygon if kind == "polygon" else item.points
    if not points:
        return 0.0, 0.0
    center_x = sum(point[0] for point in points) / len(points)
    center_y = sum(point[1] for point in points) / len(points)
    return center_x, center_y


def translate_object(kind: str, item, dx: float, dy: float) -> None:
    if kind == "pose":
        item.x += dx
        item.y += dy
        return
    points = item.polygon if kind == "polygon" else item.points
    for point in points:
        point[0] += dx
        point[1] += dy


def is_axis_aligned_rectangle(points: list[list[float]], tolerance: float = 1e-6) -> bool:
    if len(points) != 4:
        return False
    xs = sorted(point[0] for point in points)
    ys = sorted(point[1] for point in points)
    return abs(xs[0] - xs[1]) <= tolerance and abs(xs[2] - xs[3]) <= tolerance and abs(ys[0] - ys[1]) <= tolerance and abs(ys[2] - ys[3]) <= tolerance


class AnnotationDialog(QDialog):
    def __init__(
        self,
        title: str,
        default_name: str,
        type_options: list[str],
        parent: QWidget | None = None,
        default_yaw: float = 0.0,
        show_yaw: bool = False,
        labels: dict[str, str] | None = None,
    ):
        super().__init__(parent)
        self.setWindowTitle(title)
        layout = QFormLayout(self)
        labels = labels or {"name": "Name", "type": "Type", "yaw": "Yaw"}

        self.name_edit = QLineEdit(default_name)
        self.type_combo = QComboBox()
        self.type_combo.addItems(type_options)

        layout.addRow(labels["name"], self.name_edit)
        layout.addRow(labels["type"], self.type_combo)

        self.yaw_spin: QDoubleSpinBox | None = None
        if show_yaw:
            self.yaw_spin = QDoubleSpinBox()
            self.yaw_spin.setRange(-math.pi * 4.0, math.pi * 4.0)
            self.yaw_spin.setDecimals(4)
            self.yaw_spin.setSingleStep(0.1)
            self.yaw_spin.setValue(default_yaw)
            layout.addRow(labels["yaw"], self.yaw_spin)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addRow(buttons)

    def values(self) -> tuple[str, str, float]:
        yaw = self.yaw_spin.value() if self.yaw_spin is not None else 0.0
        return self.name_edit.text().strip(), self.type_combo.currentText(), yaw


class MapCanvas(QGraphicsView):
    mouseMoved = Signal(float, float, float, float)
    mapClicked = Signal(float, float, str)
    rectangleFinished = Signal(list)
    poseFinished = Signal(float, float, float)
    selectedObjectChanged = Signal(str, int)
    objectGeometryChanged = Signal()

    def __init__(self, semantic_map: SemanticMap, parent: QWidget | None = None):
        super().__init__(parent)
        self.semantic_map = semantic_map
        self.selected_ref: tuple[str, int] | None = None
        self.scene_obj = QGraphicsScene(self)
        self.setScene(self.scene_obj)
        self.map_item: QGraphicsPixmapItem | None = None
        self.temp_points: list[list[float]] = []
        self.active_mode = "select"
        self.drag_start_map: list[float] | None = None
        self.pose_anchor_map: list[float] | None = None
        self.drag_object_ref: tuple[str, int] | None = None
        self.drag_vertex_ref: tuple[str, int, int] | None = None
        self.drag_last_map: list[float] | None = None
        self.line_start_map: list[float] | None = None
        self.snap_enabled = True
        self.snap_step = self.semantic_map.map_info.resolution
        self.rectangle_lock_enabled = True
        self.label_font_size = 10.0
        self.show_origin = True
        self.setRenderHint(QPainter.Antialiasing, True)
        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setMouseTracking(True)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.AnchorUnderMouse)

    def load_map_pixmap(self, image_path: str) -> None:
        pixmap = QPixmap(image_path)
        if pixmap.isNull():
            raise MapLoadError(f"Failed to load map image: {image_path}")

        self.scene_obj.clear()
        self.map_item = self.scene_obj.addPixmap(pixmap)
        self.scene_obj.setSceneRect(QRectF(pixmap.rect()))
        self.resetTransform()
        self.fitInView(self.scene_obj.sceneRect(), Qt.KeepAspectRatio)
        self.redraw()

    def set_mode(self, mode: str) -> None:
        self.active_mode = mode
        self.temp_points = []
        self.drag_start_map = None
        self.pose_anchor_map = None
        self.drag_object_ref = None
        self.drag_vertex_ref = None
        self.drag_last_map = None
        self.line_start_map = None
        self.viewport().update()

    def wheelEvent(self, event) -> None:  # type: ignore[override]
        zoom_factor = 1.15 if event.angleDelta().y() > 0 else 1.0 / 1.15
        self.scale(zoom_factor, zoom_factor)

    def mouseMoveEvent(self, event) -> None:  # type: ignore[override]
        scene_pos = self.mapToScene(event.position().toPoint())
        u = scene_pos.x()
        v = scene_pos.y()
        x, y = self.semantic_map.map_info.pixel_to_map(u, v)
        x, y = self._snap_point(x, y)
        self.mouseMoved.emit(u, v, x, y)
        if self.active_mode == "select" and self.drag_vertex_ref is not None:
            kind, index, vertex_index = self.drag_vertex_ref
            item = self._get_object_by_ref(kind, index)
            if item is not None:
                points = item.polygon if kind == "polygon" else item.points
                if 0 <= vertex_index < len(points):
                    if kind == "polygon" and self.rectangle_lock_enabled and is_axis_aligned_rectangle(points):
                        opposite = points[(vertex_index + 2) % 4]
                        item.polygon[:] = self._make_rectangle_points(opposite, [x, y])
                    else:
                        points[vertex_index][0] = x
                        points[vertex_index][1] = y
                    self.redraw()
                    self.objectGeometryChanged.emit()
                    return
        if self.active_mode == "select" and self.drag_object_ref is not None and self.drag_last_map is not None:
            kind, index = self.drag_object_ref
            item = self._get_object_by_ref(kind, index)
            if item is not None:
                dx = x - self.drag_last_map[0]
                dy = y - self.drag_last_map[1]
                translate_object(kind, item, dx, dy)
                self.drag_last_map = [x, y]
                self.redraw()
                self.objectGeometryChanged.emit()
                return
        if self.active_mode == "line_route" and self.line_start_map is not None:
            self.temp_points = [self.line_start_map, [x, y]]
            self.redraw()
            return
        if self.active_mode == "pose" and self.pose_anchor_map is not None:
            self.temp_points = [self.pose_anchor_map, [x, y]]
            self.redraw()
        if self.active_mode == "rectangle_zone" and self.drag_start_map is not None:
            self.temp_points = self._make_rectangle_points(self.drag_start_map, [x, y])
            self.redraw()
        super().mouseMoveEvent(event)

    def mousePressEvent(self, event) -> None:  # type: ignore[override]
        if event.button() == Qt.LeftButton and self.active_mode == "select":
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            hit_vertex = self._hit_test_vertex(x, y)
            if hit_vertex is not None:
                kind, index, _vertex_index = hit_vertex
                self.selected_ref = (kind, index)
                self.drag_vertex_ref = hit_vertex
                self.drag_object_ref = None
                self.drag_last_map = [x, y]
                self.selectedObjectChanged.emit(kind, index)
                self.redraw()
                return
            hit_ref = self._hit_test(x, y)
            if hit_ref is not None:
                self.selected_ref = hit_ref
                self.drag_object_ref = hit_ref
                self.drag_vertex_ref = None
                self.drag_last_map = [x, y]
                self.selectedObjectChanged.emit(hit_ref[0], hit_ref[1])
                self.redraw()
                return
            self.selected_ref = None
            self.drag_object_ref = None
            self.drag_vertex_ref = None
            self.drag_last_map = None
            self.selectedObjectChanged.emit("", -1)
            self.redraw()
            return
        if event.button() == Qt.LeftButton and self.active_mode == "line_route":
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            self.line_start_map = [x, y]
            self.temp_points = [self.line_start_map, [x, y]]
            self.redraw()
            return
        if event.button() == Qt.LeftButton and self.active_mode == "pose":
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            self.pose_anchor_map = [x, y]
            self.temp_points = [self.pose_anchor_map, [x, y]]
            self.redraw()
            return
        if event.button() in {Qt.LeftButton, Qt.RightButton} and self.active_mode in {"polygon", "route"}:
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            button_name = "left" if event.button() == Qt.LeftButton else "right"
            self.mapClicked.emit(x, y, button_name)
            return
        if event.button() == Qt.LeftButton and self.active_mode == "rectangle_zone":
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            self.drag_start_map = [x, y]
            self.temp_points = self._make_rectangle_points(self.drag_start_map, [x, y])
            self.redraw()
            return
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # type: ignore[override]
        if event.button() == Qt.LeftButton and self.active_mode == "select" and self.drag_object_ref is not None:
            self.drag_object_ref = None
            self.drag_last_map = None
            self.objectGeometryChanged.emit()
            return
        if event.button() == Qt.LeftButton and self.active_mode == "select" and self.drag_vertex_ref is not None:
            self.drag_vertex_ref = None
            self.drag_last_map = None
            self.objectGeometryChanged.emit()
            return
        if event.button() == Qt.LeftButton and self.active_mode == "line_route" and self.line_start_map is not None:
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            points = [self.line_start_map, [x, y]]
            self.line_start_map = None
            self.temp_points = points
            self.redraw()
            self.rectangleFinished.emit(points)
            return
        if event.button() == Qt.LeftButton and self.active_mode == "pose" and self.pose_anchor_map is not None:
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            dx = x - self.pose_anchor_map[0]
            dy = y - self.pose_anchor_map[1]
            yaw = math.atan2(dy, dx) if abs(dx) > 1e-9 or abs(dy) > 1e-9 else 0.0
            pose_x, pose_y = self.pose_anchor_map
            self.pose_anchor_map = None
            self.temp_points = [[pose_x, pose_y], [x, y]]
            self.redraw()
            self.poseFinished.emit(pose_x, pose_y, yaw)
            return
        if event.button() == Qt.LeftButton and self.active_mode == "rectangle_zone" and self.drag_start_map is not None:
            scene_pos = self.mapToScene(event.position().toPoint())
            x, y = self.semantic_map.map_info.pixel_to_map(scene_pos.x(), scene_pos.y())
            x, y = self._snap_point(x, y)
            rectangle_points = self._make_rectangle_points(self.drag_start_map, [x, y])
            self.drag_start_map = None
            self.temp_points = rectangle_points
            self.redraw()
            self.rectangleFinished.emit(rectangle_points)
            return
        super().mouseReleaseEvent(event)

    def update_temp_points(self, points: list[list[float]]) -> None:
        self.temp_points = points
        self.viewport().update()

    def set_selected_ref(self, selected_ref: tuple[str, int] | None) -> None:
        self.selected_ref = selected_ref
        self.redraw()

    def set_snap(self, enabled: bool, step: float | None = None) -> None:
        self.snap_enabled = enabled
        if step is not None and step > 0.0:
            self.snap_step = step

    def set_rectangle_lock(self, enabled: bool) -> None:
        self.rectangle_lock_enabled = enabled

    def set_label_font_size(self, size: float) -> None:
        self.label_font_size = max(6.0, size)
        self.redraw()

    def set_show_origin(self, enabled: bool) -> None:
        self.show_origin = enabled
        self.redraw()

    def _snap_point(self, x: float, y: float) -> tuple[float, float]:
        if not self.snap_enabled or self.snap_step <= 0.0:
            return x, y
        origin_x = self.semantic_map.map_info.origin_x
        origin_y = self.semantic_map.map_info.origin_y
        snapped_x = origin_x + round((x - origin_x) / self.snap_step) * self.snap_step
        snapped_y = origin_y + round((y - origin_y) / self.snap_step) * self.snap_step
        return snapped_x, snapped_y

    def _get_object_by_ref(self, kind: str, index: int):
        collection = {
            "pose": self.semantic_map.task_points,
            "polygon": self.semantic_map.zones,
            "route": self.semantic_map.routes,
        }[kind]
        if 0 <= index < len(collection):
            return collection[index]
        return None

    def _hit_test(self, x: float, y: float) -> tuple[str, int] | None:
        threshold = max(self.semantic_map.map_info.resolution * 6.0, 0.08)

        for index, item in enumerate(self.semantic_map.task_points):
            if math.hypot(x - item.x, y - item.y) <= threshold:
                return ("pose", index)

        for index, route in enumerate(self.semantic_map.routes):
            if len(route.points) < 2:
                continue
            for start, end in zip(route.points, route.points[1:]):
                if distance_point_to_segment(x, y, start[0], start[1], end[0], end[1]) <= threshold:
                    return ("route", index)

        for index, zone in enumerate(self.semantic_map.zones):
            polygon = zone.polygon
            if len(polygon) < 3:
                continue
            if point_in_polygon(x, y, polygon):
                return ("polygon", index)
            for start, end in zip(polygon, polygon[1:] + polygon[:1]):
                if distance_point_to_segment(x, y, start[0], start[1], end[0], end[1]) <= threshold:
                    return ("polygon", index)

        return None

    def _hit_test_vertex(self, x: float, y: float) -> tuple[str, int, int] | None:
        threshold = max(self.semantic_map.map_info.resolution * 6.0, 0.08)

        for index, zone in enumerate(self.semantic_map.zones):
            for vertex_index, point in enumerate(zone.polygon):
                if distance_point_to_point(x, y, point[0], point[1]) <= threshold:
                    return ("polygon", index, vertex_index)

        for index, route in enumerate(self.semantic_map.routes):
            for vertex_index, point in enumerate(route.points):
                if distance_point_to_point(x, y, point[0], point[1]) <= threshold:
                    return ("route", index, vertex_index)

        return None

    @staticmethod
    def _make_rectangle_points(start: list[float], end: list[float]) -> list[list[float]]:
        min_x = min(start[0], end[0])
        max_x = max(start[0], end[0])
        min_y = min(start[1], end[1])
        max_y = max(start[1], end[1])
        return [
            [min_x, min_y],
            [max_x, min_y],
            [max_x, max_y],
            [min_x, max_y],
        ]

    def redraw(self) -> None:
        if self.map_item is None:
            return
        for item in list(self.scene_obj.items()):
            if item is self.map_item:
                continue
            self.scene_obj.removeItem(item)

        self._draw_routes()
        self._draw_zones()
        self._draw_points()
        self._draw_origin()
        self._draw_temp_geometry()

    def _style_text_item(self, text_item, color: QColor) -> None:
        font = text_item.font()
        font.setPointSizeF(self.label_font_size)
        text_item.setFont(font)
        text_item.setDefaultTextColor(color)

    def _draw_origin(self) -> None:
        if not self.show_origin:
            return
        u, v = self.semantic_map.map_info.map_to_pixel(
            self.semantic_map.map_info.origin_x,
            self.semantic_map.map_info.origin_y,
        )
        pen_x = QPen(QColor("#ff3b30"))
        pen_x.setWidthF(1.8)
        pen_y = QPen(QColor("#0a84ff"))
        pen_y.setWidthF(1.8)
        self.scene_obj.addLine(u - 10, v, u + 10, v, pen_x)
        self.scene_obj.addLine(u, v - 10, u, v + 10, pen_y)
        self.scene_obj.addEllipse(u - 2.5, v - 2.5, 5, 5, pen_x)
        text = self.scene_obj.addText("Origin (0,0)")
        self._style_text_item(text, QColor("#333333"))
        text.setPos(u + 6, v + 6)

    def _draw_points(self) -> None:
        default_pen = QPen(QColor("#ff3b30"))
        default_pen.setWidthF(1.6)
        selected_pen = QPen(QColor("#ffd60a"))
        selected_pen.setWidthF(2.4)
        for index, item in enumerate(self.semantic_map.task_points):
            pen = selected_pen if self.selected_ref == ("pose", index) else default_pen
            u, v = self.semantic_map.map_info.map_to_pixel(item.x, item.y)
            self.scene_obj.addEllipse(u - 3, v - 3, 6, 6, pen)
            yaw_dx = math.cos(item.yaw) * 12.0
            yaw_dy = -math.sin(item.yaw) * 12.0
            self.scene_obj.addLine(u, v, u + yaw_dx, v + yaw_dy, pen)
            text = self.scene_obj.addText(f"{item.name} ({item.type})")
            self._style_text_item(
                text,
                QColor("#b00020") if self.selected_ref != ("pose", index) else QColor("#7a5c00"),
            )
            text.setPos(u + 4, v + 4)

    def _draw_zones(self) -> None:
        default_pen = QPen(QColor("#0a84ff"))
        default_pen.setWidthF(1.4)
        selected_pen = QPen(QColor("#ffd60a"))
        selected_pen.setWidthF(2.6)
        for index, zone in enumerate(self.semantic_map.zones):
            if len(zone.polygon) < 2:
                continue
            pen = selected_pen if self.selected_ref == ("polygon", index) else default_pen
            polygon_points = [QPointF(*self.semantic_map.map_info.map_to_pixel(x, y)) for x, y in zone.polygon]
            polygon = self.scene_obj.addPolygon(QPolygonF(polygon_points), pen)
            polygon.setBrush(QColor(10, 132, 255, 50) if self.selected_ref != ("polygon", index) else QColor(255, 214, 10, 60))
            anchor = polygon_points[0]
            text = self.scene_obj.addText(f"{zone.name} ({zone.type})")
            self._style_text_item(
                text,
                QColor("#005bbb") if self.selected_ref != ("polygon", index) else QColor("#7a5c00"),
            )
            text.setPos(anchor.x() + 4, anchor.y() + 4)
            if self.selected_ref == ("polygon", index):
                self._draw_vertex_handles(zone.polygon)

    def _draw_routes(self) -> None:
        default_pen = QPen(QColor("#34c759"))
        default_pen.setWidthF(1.6)
        selected_pen = QPen(QColor("#ffd60a"))
        selected_pen.setWidthF(2.6)
        for index, route in enumerate(self.semantic_map.routes):
            if len(route.points) < 2:
                continue
            pen = selected_pen if self.selected_ref == ("route", index) else default_pen
            pixel_points = [self.semantic_map.map_info.map_to_pixel(x, y) for x, y in route.points]
            for start, end in zip(pixel_points, pixel_points[1:]):
                self.scene_obj.addLine(start[0], start[1], end[0], end[1], pen)
            anchor = pixel_points[0]
            text = self.scene_obj.addText(f"{route.name} ({route.type})")
            self._style_text_item(
                text,
                QColor("#0d7a32") if self.selected_ref != ("route", index) else QColor("#7a5c00"),
            )
            text.setPos(anchor[0] + 4, anchor[1] + 4)
            if self.selected_ref == ("route", index):
                self._draw_vertex_handles(route.points)

    def _draw_vertex_handles(self, points: list[list[float]]) -> None:
        pen = QPen(QColor("#111111"))
        pen.setWidthF(1.1)
        for x, y in points:
            u, v = self.semantic_map.map_info.map_to_pixel(x, y)
            handle = self.scene_obj.addEllipse(u - 3.5, v - 3.5, 7, 7, pen)
            handle.setBrush(QColor("#ffd60a"))

    def _draw_temp_geometry(self) -> None:
        if not self.temp_points:
            return
        pen = QPen(QColor("#ff9500"))
        pen.setWidthF(1.2)
        pixel_points = [self.semantic_map.map_info.map_to_pixel(x, y) for x, y in self.temp_points]
        for index, (u, v) in enumerate(pixel_points):
            if self.active_mode == "pose" and index == 1:
                continue
            self.scene_obj.addEllipse(u - 2.5, v - 2.5, 5, 5, pen)
        if len(pixel_points) >= 2:
            for start, end in zip(pixel_points, pixel_points[1:]):
                self.scene_obj.addLine(start[0], start[1], end[0], end[1], pen)


class MainWindow(QMainWindow):
    def __init__(self, map_yaml_path: str):
        super().__init__()
        self.language = "zh"
        self.setWindowTitle(self._t("window_title"))
        self.resize(1400, 900)

        metadata = load_ros_map_metadata(map_yaml_path)
        map_info = MapInfo(
            frame_id=metadata.frame_id,
            resolution=metadata.resolution,
            width=metadata.width,
            height=metadata.height,
            origin=metadata.origin,
            image=metadata.image,
        )
        self.semantic_map = SemanticMap(map_info=map_info)
        self.current_semantic_path: Path | None = None
        self.counters = {"pose": 1, "polygon": 1, "route": 1}

        self.canvas = MapCanvas(self.semantic_map)
        self.canvas.load_map_pixmap(metadata.image)
        self.canvas.mouseMoved.connect(self.on_mouse_moved)
        self.canvas.mapClicked.connect(self.on_map_clicked)
        self.canvas.rectangleFinished.connect(self.on_rectangle_finished)
        self.canvas.poseFinished.connect(self.on_pose_finished)
        self.canvas.selectedObjectChanged.connect(self.on_canvas_selected_object)
        self.canvas.objectGeometryChanged.connect(self.on_canvas_object_geometry_changed)

        self.object_list = QListWidget()
        self.object_list.setSelectionMode(QAbstractItemView.SingleSelection)
        self.object_list.currentItemChanged.connect(self.on_selection_changed)
        self.selected_ref: tuple[str, int] | None = None

        self.name_edit = QLineEdit()
        self.name_edit.editingFinished.connect(self.apply_item_edits)
        self.type_combo = QComboBox()
        self.type_combo.currentIndexChanged.connect(self.apply_item_edits)
        self.yaw_spin = QDoubleSpinBox()
        self.yaw_spin.setRange(-math.pi * 4.0, math.pi * 4.0)
        self.yaw_spin.setDecimals(4)
        self.yaw_spin.setSingleStep(0.1)
        self.yaw_spin.valueChanged.connect(self.apply_item_edits)
        self.center_x_spin = QDoubleSpinBox()
        self.center_x_spin.setRange(-1000.0, 1000.0)
        self.center_x_spin.setDecimals(3)
        self.center_x_spin.setSingleStep(0.05)
        self.center_y_spin = QDoubleSpinBox()
        self.center_y_spin.setRange(-1000.0, 1000.0)
        self.center_y_spin.setDecimals(3)
        self.center_y_spin.setSingleStep(0.05)
        self.move_dx_spin = QDoubleSpinBox()
        self.move_dx_spin.setRange(-1000.0, 1000.0)
        self.move_dx_spin.setDecimals(3)
        self.move_dx_spin.setSingleStep(0.05)
        self.move_dy_spin = QDoubleSpinBox()
        self.move_dy_spin.setRange(-1000.0, 1000.0)
        self.move_dy_spin.setDecimals(3)
        self.move_dy_spin.setSingleStep(0.05)
        self.label_size_spin = QDoubleSpinBox()
        self.label_size_spin.setRange(6.0, 36.0)
        self.label_size_spin.setDecimals(1)
        self.label_size_spin.setSingleStep(1.0)
        self.label_size_spin.setValue(10.0)
        self.label_size_spin.valueChanged.connect(self.on_label_size_changed)
        self.show_origin_checkbox = QCheckBox()
        self.show_origin_checkbox.setChecked(True)
        self.show_origin_checkbox.toggled.connect(self.on_show_origin_toggled)
        self.move_button = QPushButton("Move By dx/dy (m)")
        self.move_button.clicked.connect(self.move_selected_by_delta)
        self.set_center_button = QPushButton("Set Center To x/y (m)")
        self.set_center_button.clicked.connect(self.move_selected_to_center)
        self.language_combo = QComboBox()
        self.language_combo.addItem("中文", "zh")
        self.language_combo.addItem("English", "en")
        self.language_combo.currentIndexChanged.connect(self.on_language_changed)

        self.yaml_preview = QPlainTextEdit()
        self.yaml_preview.setReadOnly(True)

        self.status_label = QLabel(self._t("status_idle"))

        self._build_ui()
        self.canvas.set_snap(True, self.semantic_map.map_info.resolution)
        self.canvas.set_rectangle_lock(True)
        self.refresh_object_list()
        self.refresh_yaml_preview()
        self.apply_language()

    def _t(self, key: str, **kwargs) -> str:
        template = TRANSLATIONS[self.language].get(key, key)
        return template.format(**kwargs)

    def _build_ui(self) -> None:
        self.toolbar = QToolBar(self._t("tools_toolbar"))
        self.addToolBar(self.toolbar)

        self.open_action = QAction(self._t("open_yaml"), self)
        self.open_action.triggered.connect(self.open_semantic_map)
        self.toolbar.addAction(self.open_action)

        self.save_action = QAction(self._t("save_yaml"), self)
        self.save_action.triggered.connect(self.save_semantic_map)
        self.toolbar.addAction(self.save_action)

        self.toolbar.addSeparator()

        self.mode_actions: dict[str, QAction] = {}
        for key, mode in [
            ("select", "select"),
            ("add_pose", "pose"),
            ("add_box_zone", "rectangle_zone"),
            ("add_polygon", "polygon"),
            ("add_line", "line_route"),
            ("add_route", "route"),
        ]:
            action = QAction(self._t(key), self)
            action.triggered.connect(lambda checked=False, value=mode: self.canvas.set_mode(value))
            self.mode_actions[key] = action
            self.toolbar.addAction(action)

        self.toolbar.addSeparator()

        self.snap_action = QAction(self._t("snap"), self)
        self.snap_action.setCheckable(True)
        self.snap_action.setChecked(True)
        self.snap_action.toggled.connect(self.on_snap_toggled)
        self.toolbar.addAction(self.snap_action)

        self.rect_lock_action = QAction(self._t("rect_lock"), self)
        self.rect_lock_action.setCheckable(True)
        self.rect_lock_action.setChecked(True)
        self.rect_lock_action.toggled.connect(self.on_rect_lock_toggled)
        self.toolbar.addAction(self.rect_lock_action)

        self.toolbar.addSeparator()

        self.language_label = QLabel(self._t("language"))
        self.toolbar.addWidget(self.language_label)
        self.toolbar.addWidget(self.language_combo)

        self.toolbar.addSeparator()

        self.delete_button = QPushButton(self._t("delete_selected"))
        self.delete_button.clicked.connect(self.delete_selected)
        self.toolbar.addWidget(self.delete_button)

        self.preview_button = QPushButton(self._t("refresh_preview"))
        self.preview_button.clicked.connect(self.refresh_yaml_preview)
        self.toolbar.addWidget(self.preview_button)

        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        self.objects_label = QLabel(self._t("objects"))
        right_layout.addWidget(self.objects_label)
        right_layout.addWidget(self.object_list)

        form = QFormLayout()
        self.name_label = QLabel(self._t("name"))
        self.type_label = QLabel(self._t("type"))
        self.yaw_label = QLabel(self._t("yaw"))
        self.center_x_label = QLabel(self._t("center_x"))
        self.center_y_label = QLabel(self._t("center_y"))
        self.move_dx_label = QLabel(self._t("move_dx"))
        self.move_dy_label = QLabel(self._t("move_dy"))
        self.label_size_label = QLabel(self._t("label_size"))
        self.show_origin_label = QLabel(self._t("show_origin"))
        form.addRow(self.name_label, self.name_edit)
        form.addRow(self.type_label, self.type_combo)
        form.addRow(self.yaw_label, self.yaw_spin)
        form.addRow(self.center_x_label, self.center_x_spin)
        form.addRow(self.center_y_label, self.center_y_spin)
        form.addRow(self.move_dx_label, self.move_dx_spin)
        form.addRow(self.move_dy_label, self.move_dy_spin)
        form.addRow(self.label_size_label, self.label_size_spin)
        form.addRow(self.show_origin_label, self.show_origin_checkbox)
        right_layout.addLayout(form)
        right_layout.addWidget(self.move_button)
        right_layout.addWidget(self.set_center_button)
        self.yaml_preview_label = QLabel(self._t("yaml_preview"))
        right_layout.addWidget(self.yaml_preview_label)
        right_layout.addWidget(self.yaml_preview)
        right_layout.addWidget(self.status_label)

        splitter = QSplitter()
        splitter.addWidget(self.canvas)
        splitter.addWidget(right_panel)
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 0)
        self.setCentralWidget(splitter)

    def next_name(self, kind: str) -> str:
        value = self.counters[kind]
        self.counters[kind] += 1
        return f"{kind}_{value}"

    def apply_language(self) -> None:
        self.setWindowTitle(self._t("window_title"))
        self.toolbar.setWindowTitle(self._t("tools_toolbar"))
        self.open_action.setText(self._t("open_yaml"))
        self.save_action.setText(self._t("save_yaml"))
        for key, action in self.mode_actions.items():
            action.setText(self._t(key))
        self.snap_action.setText(self._t("snap"))
        self.rect_lock_action.setText(self._t("rect_lock"))
        self.language_label.setText(self._t("language"))
        self.delete_button.setText(self._t("delete_selected"))
        self.preview_button.setText(self._t("refresh_preview"))
        self.objects_label.setText(self._t("objects"))
        self.name_label.setText(self._t("name"))
        self.type_label.setText(self._t("type"))
        self.yaw_label.setText(self._t("yaw"))
        self.center_x_label.setText(self._t("center_x"))
        self.center_y_label.setText(self._t("center_y"))
        self.move_dx_label.setText(self._t("move_dx"))
        self.move_dy_label.setText(self._t("move_dy"))
        self.label_size_label.setText(self._t("label_size"))
        self.show_origin_label.setText(self._t("show_origin"))
        self.move_button.setText(self._t("move_button"))
        self.set_center_button.setText(self._t("set_center"))
        self.yaml_preview_label.setText(self._t("yaml_preview"))
        if self.status_label.text().startswith("u:") or self.status_label.text().startswith("x:") or self.status_label.text() == TRANSLATIONS["en"]["status_idle"] or self.status_label.text() == TRANSLATIONS["zh"]["status_idle"]:
            self.status_label.setText(self._t("status_idle"))

    def on_language_changed(self) -> None:
        self.language = self.language_combo.currentData()
        self.apply_language()

    def on_snap_toggled(self, checked: bool) -> None:
        self.canvas.set_snap(checked, self.semantic_map.map_info.resolution)

    def on_rect_lock_toggled(self, checked: bool) -> None:
        self.canvas.set_rectangle_lock(checked)

    def on_label_size_changed(self, value: float) -> None:
        self.canvas.set_label_font_size(value)

    def on_show_origin_toggled(self, checked: bool) -> None:
        self.canvas.set_show_origin(checked)

    def on_mouse_moved(self, u: float, v: float, x: float, y: float) -> None:
        self.status_label.setText(f"u: {u:.2f}, v: {v:.2f}, x: {x:.3f}, y: {y:.3f}")

    def dialog_labels(self) -> dict[str, str]:
        return {"name": self._t("name"), "type": self._t("type"), "yaw": self._t("yaw")}

    def on_map_clicked(self, x: float, y: float, button: str) -> None:
        if self.canvas.active_mode in {"polygon", "route"}:
            if button == "left":
                self.canvas.temp_points.append([x, y])
                self.canvas.update_temp_points(self.canvas.temp_points)
                self.canvas.redraw()
            elif button == "right":
                self.finalize_temp_shape()

    def on_pose_finished(self, x: float, y: float, yaw: float) -> None:
        if self.canvas.active_mode != "pose":
            return
        self.add_pose(x, y, yaw)

    def on_rectangle_finished(self, points: list[list[float]]) -> None:
        if self.canvas.active_mode == "line_route":
            self.on_line_finished(points)
            return
        if self.canvas.active_mode != "rectangle_zone":
            return
        if len(points) != 4:
            self.show_error(self._t("err_rect_points"))
            return
        dialog = AnnotationDialog(self._t("add_polygon_title"), self.next_name("polygon"), ZONE_TYPES, self, labels=self.dialog_labels())
        if dialog.exec() != QDialog.Accepted:
            self.canvas.set_mode("select")
            self.canvas.redraw()
            return
        name, type_name, _ = dialog.values()
        if not name:
            self.show_error(self._t("err_zone_name"))
            self.canvas.set_mode("select")
            self.canvas.redraw()
            return
        self.semantic_map.zones.append(Zone(name=name, type=type_name, polygon=points.copy()))
        self.canvas.set_mode("select")
        self.after_model_changed(select_ref=("polygon", len(self.semantic_map.zones) - 1))

    def on_line_finished(self, points: list[list[float]]) -> None:
        if len(points) != 2:
            self.show_error(self._t("err_line_points"))
            return
        start, end = points
        if distance_point_to_point(start[0], start[1], end[0], end[1]) <= 1e-9:
            self.show_error(self._t("err_line_length"))
            self.canvas.set_mode("select")
            self.canvas.redraw()
            return
        dialog = AnnotationDialog(self._t("add_route_title"), self.next_name("route"), LINE_ROUTE_TYPES, self, labels=self.dialog_labels())
        if dialog.exec() != QDialog.Accepted:
            self.canvas.set_mode("select")
            self.canvas.redraw()
            return
        name, type_name, _ = dialog.values()
        if not name:
            self.show_error(self._t("err_line_name"))
            self.canvas.set_mode("select")
            self.canvas.redraw()
            return
        self.semantic_map.routes.append(Route(name=name, type=type_name, points=points.copy()))
        self.canvas.set_mode("select")
        self.after_model_changed(select_ref=("route", len(self.semantic_map.routes) - 1))

    def on_canvas_selected_object(self, kind: str, index: int) -> None:
        if not kind or index < 0:
            self.selected_ref = None
            self.canvas.set_selected_ref(None)
            self.object_list.clearSelection()
            return
        self.selected_ref = (kind, index)
        self.canvas.set_selected_ref(self.selected_ref)
        self.restore_selection()

    def on_canvas_object_geometry_changed(self) -> None:
        kind, item = self.find_selected_object()
        if item is None:
            return
        center_x, center_y = get_object_center(kind, item)
        self.center_x_spin.blockSignals(True)
        self.center_y_spin.blockSignals(True)
        self.center_x_spin.setValue(center_x)
        self.center_y_spin.setValue(center_y)
        self.center_x_spin.blockSignals(False)
        self.center_y_spin.blockSignals(False)
        if kind == "pose":
            self.yaw_spin.blockSignals(True)
            self.yaw_spin.setValue(item.yaw)
            self.yaw_spin.blockSignals(False)
        self.refresh_yaml_preview()

    def add_pose(self, x: float, y: float, yaw: float) -> None:
        dialog = AnnotationDialog(
            self._t("add_pose_title"),
            self.next_name("pose"),
            POSE_TYPES,
            self,
            default_yaw=yaw,
            show_yaw=True,
            labels=self.dialog_labels(),
        )
        if dialog.exec() != QDialog.Accepted:
            self.canvas.set_mode("select")
            self.canvas.redraw()
            return
        name, type_name, yaw = dialog.values()
        if not name:
            self.show_error(self._t("err_pose_name"))
            self.canvas.set_mode("select")
            self.canvas.redraw()
            return
        self.semantic_map.task_points.append(TaskPoint(name=name, type=type_name, x=x, y=y, yaw=yaw))
        self.canvas.set_mode("select")
        self.after_model_changed(select_ref=("pose", len(self.semantic_map.task_points) - 1))

    def finalize_temp_shape(self) -> None:
        points = self.canvas.temp_points
        mode = self.canvas.active_mode
        if mode == "polygon":
            if len(points) < 3:
                self.show_error(self._t("err_polygon_points"))
                return
            dialog = AnnotationDialog(self._t("add_polygon_title"), self.next_name("polygon"), ZONE_TYPES, self, labels=self.dialog_labels())
            if dialog.exec() != QDialog.Accepted:
                self.canvas.set_mode("select")
                self.canvas.redraw()
                return
            name, type_name, _ = dialog.values()
            if not name:
                self.show_error(self._t("err_polygon_name"))
                return
            self.semantic_map.zones.append(Zone(name=name, type=type_name, polygon=points.copy()))
            selected_ref = ("polygon", len(self.semantic_map.zones) - 1)
        elif mode == "route":
            if len(points) < 2:
                self.show_error(self._t("err_route_points"))
                return
            dialog = AnnotationDialog(self._t("add_route_title"), self.next_name("route"), ROUTE_TYPES, self, labels=self.dialog_labels())
            if dialog.exec() != QDialog.Accepted:
                self.canvas.set_mode("select")
                self.canvas.redraw()
                return
            name, type_name, _ = dialog.values()
            if not name:
                self.show_error(self._t("err_route_name"))
                return
            self.semantic_map.routes.append(Route(name=name, type=type_name, points=points.copy()))
            selected_ref = ("route", len(self.semantic_map.routes) - 1)
        else:
            selected_ref = None
        self.canvas.set_mode("select")
        self.after_model_changed(select_ref=selected_ref)

    def refresh_object_list(self) -> None:
        self.object_list.clear()
        for index, item in enumerate(self.semantic_map.task_points):
            list_item = QListWidgetItem(f"pose | {item.name} | {item.type}")
            list_item.setData(Qt.UserRole, ("pose", index))
            self.object_list.addItem(list_item)
        for index, item in enumerate(self.semantic_map.zones):
            list_item = QListWidgetItem(f"polygon | {item.name} | {item.type}")
            list_item.setData(Qt.UserRole, ("polygon", index))
            self.object_list.addItem(list_item)
        for index, item in enumerate(self.semantic_map.routes):
            list_item = QListWidgetItem(f"route | {item.name} | {item.type}")
            list_item.setData(Qt.UserRole, ("route", index))
            self.object_list.addItem(list_item)
        self.restore_selection()

    def populate_type_combo(self, kind: str | None, current_type: str = "") -> None:
        self.type_combo.blockSignals(True)
        self.type_combo.clear()
        if kind is not None:
            self.type_combo.addItems(TYPE_OPTIONS_BY_KIND.get(kind, []))
            if current_type and self.type_combo.findText(current_type) < 0:
                self.type_combo.addItem(current_type)
            if current_type:
                self.type_combo.setCurrentText(current_type)
        self.type_combo.blockSignals(False)

    def find_selected_object(self):
        if self.selected_ref is None:
            return None, None
        kind, index = self.selected_ref
        collection = {
            "pose": self.semantic_map.task_points,
            "polygon": self.semantic_map.zones,
            "route": self.semantic_map.routes,
        }[kind]
        if 0 <= index < len(collection):
            return kind, collection[index]
        return None, None

    def on_selection_changed(self) -> None:
        current = self.object_list.currentItem()
        self.selected_ref = current.data(Qt.UserRole) if current is not None else None
        self.canvas.set_selected_ref(self.selected_ref)
        kind, item = self.find_selected_object()
        if item is None:
            self.name_edit.clear()
            self.populate_type_combo(None)
            self.yaw_spin.setEnabled(False)
            self.type_combo.setEnabled(False)
            self.center_x_spin.setEnabled(False)
            self.center_y_spin.setEnabled(False)
            self.move_dx_spin.setEnabled(False)
            self.move_dy_spin.setEnabled(False)
            self.move_button.setEnabled(False)
            self.set_center_button.setEnabled(False)
            return
        self.name_edit.setText(item.name)
        self.populate_type_combo(kind, item.type)
        self.type_combo.setEnabled(True)
        self.center_x_spin.setEnabled(True)
        self.center_y_spin.setEnabled(True)
        self.move_dx_spin.setEnabled(True)
        self.move_dy_spin.setEnabled(True)
        self.move_button.setEnabled(True)
        self.set_center_button.setEnabled(True)
        center_x, center_y = get_object_center(kind, item)
        self.center_x_spin.blockSignals(True)
        self.center_y_spin.blockSignals(True)
        self.center_x_spin.setValue(center_x)
        self.center_y_spin.setValue(center_y)
        self.center_x_spin.blockSignals(False)
        self.center_y_spin.blockSignals(False)
        if kind == "pose":
            self.yaw_spin.setEnabled(True)
            self.yaw_spin.blockSignals(True)
            self.yaw_spin.setValue(item.yaw)
            self.yaw_spin.blockSignals(False)
        else:
            self.yaw_spin.setEnabled(False)
            self.yaw_spin.blockSignals(True)
            self.yaw_spin.setValue(0.0)
            self.yaw_spin.blockSignals(False)

    def apply_item_edits(self) -> None:
        kind, item = self.find_selected_object()
        if item is None:
            return
        new_name = self.name_edit.text().strip()
        new_type = self.type_combo.currentText().strip()
        if not new_name or not new_type:
            return
        item.name = new_name
        item.type = new_type
        if kind == "pose":
            item.yaw = self.yaw_spin.value()
        self.after_model_changed(select_ref=self.selected_ref)

    def delete_selected(self) -> None:
        kind, item = self.find_selected_object()
        if item is None:
            self.show_error(self._t("err_delete_select"))
            return
        if kind == "pose":
            self.semantic_map.task_points.remove(item)
        elif kind == "polygon":
            self.semantic_map.zones.remove(item)
        else:
            self.semantic_map.routes.remove(item)
        self.selected_ref = None
        self.canvas.set_selected_ref(None)
        self.after_model_changed()

    def move_selected_by_delta(self) -> None:
        kind, item = self.find_selected_object()
        if item is None:
            self.show_error(self._t("err_move_select"))
            return
        dx = self.move_dx_spin.value()
        dy = self.move_dy_spin.value()
        translate_object(kind, item, dx, dy)
        self.after_model_changed(select_ref=self.selected_ref)

    def move_selected_to_center(self) -> None:
        kind, item = self.find_selected_object()
        if item is None:
            self.show_error(self._t("err_center_select"))
            return
        current_x, current_y = get_object_center(kind, item)
        target_x = self.center_x_spin.value()
        target_y = self.center_y_spin.value()
        translate_object(kind, item, target_x - current_x, target_y - current_y)
        self.after_model_changed(select_ref=self.selected_ref)

    def open_semantic_map(self) -> None:
        file_path, _ = QFileDialog.getOpenFileName(self, self._t("open_dialog"), "", self._t("yaml_filter"))
        if not file_path:
            return
        try:
            data = load_yaml_file(file_path)
            semantic_map = SemanticMap.from_dict(data)
            if Path(semantic_map.map_info.image).resolve() != Path(self.semantic_map.map_info.image).resolve():
                raise MapLoadError(self._t("err_map_mismatch"))
            self.semantic_map.task_points = semantic_map.task_points
            self.semantic_map.zones = semantic_map.zones
            self.semantic_map.routes = semantic_map.routes
            self.current_semantic_path = Path(file_path).resolve()
            self.after_model_changed()
        except (MapLoadError, ValueError, TypeError) as exc:
            self.show_error(str(exc))

    def save_semantic_map(self) -> None:
        default_path = self.current_semantic_path or (Path(self.semantic_map.map_info.image).with_name("semantic_map.yaml"))
        file_path, _ = QFileDialog.getSaveFileName(self, self._t("save_dialog"), str(default_path), self._t("yaml_filter"))
        if not file_path:
            return
        try:
            save_yaml_file(file_path, self.semantic_map.to_dict())
            self.current_semantic_path = Path(file_path).resolve()
            self.refresh_yaml_preview()
        except OSError as exc:
            self.show_error(self._t("err_save_yaml", error=exc))

    def refresh_yaml_preview(self) -> None:
        import yaml

        self.yaml_preview.setPlainText(
            yaml.safe_dump(self.semantic_map.to_dict(), allow_unicode=True, sort_keys=False)
        )

    def after_model_changed(self, select_ref: tuple[str, int] | None = None) -> None:
        if select_ref is not None:
            self.selected_ref = select_ref
            self.canvas.set_selected_ref(select_ref)
        self.refresh_object_list()
        self.refresh_yaml_preview()
        self.canvas.redraw()

    def restore_selection(self) -> None:
        if self.selected_ref is None:
            self.object_list.clearSelection()
            return
        for row in range(self.object_list.count()):
            item = self.object_list.item(row)
            if item.data(Qt.UserRole) == self.selected_ref:
                self.object_list.setCurrentItem(item)
                return
        self.selected_ref = None
        self.canvas.set_selected_ref(None)
        self.object_list.clearSelection()

    def show_error(self, message: str) -> None:
        QMessageBox.critical(self, self._t("error_title"), message)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Semantic map annotation GUI for ROS occupancy maps.")
    parser.add_argument("--map", required=True, help="Path to ROS map YAML, e.g. maps/arena.yaml")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        app = QApplication(sys.argv)
        window = MainWindow(args.map)
        window.show()
        return app.exec()
    except MapLoadError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
