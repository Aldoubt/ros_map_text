# Semantic Map GUI

独立桌面工具，用于在 ROS2/Nav2 使用的二维占据地图上标注语义任务点、区域和路径，并导出 `semantic_map.yaml`。

## 功能

- 读取 ROS map YAML，例如 `maps/arena.yaml`
- 自动解析相对 `image` 路径并加载对应的 `.pgm`
- 显示地图，支持缩放、平移
- 实时显示鼠标像素坐标 `u, v` 和 ROS 坐标 `x, y`
- 标注三类对象：
  - `pose` 点：左键按下定位置，拖动一小段确定朝向，松开后输入 `name/type`
  - `box zone` 区域：左键拖拽，自动生成四边形区域
  - `polygon` 区域：左键逐点添加，右键闭合
  - `route` 路径：左键逐点添加，右键结束
- 显示对象列表，支持删除、重命名、修改 `type`
- 选中对象后支持按米制精确平移，或把中心点直接移动到目标 `x/y`
- `Select` 模式下支持直接在地图上点选并拖动已有对象
- 支持拖动选中对象的顶点，直接改框大小、改多边形形状、改路径折点
- 支持绘制两点直线，用于补充场地边界
- 支持栅格吸附 `Snap`，便于按地图分辨率对齐
- 对矩形框支持 `Rect Lock`，拖单个角点时保持正交矩形
- 支持中文 / English 界面切换
- 右侧 `type` 支持按对象类型显示下拉选项
- 支持调节语义文字显示大小
- 支持显示地图坐标原点
- 保存前预览 YAML
- 导入已有 `semantic_map.yaml` 并恢复显示

## 目录结构

```text
tools/semantic_map_gui/
  semantic_map_gui.py
  semantic_map_model.py
  map_io.py
  test_coordinate_transform.py
  README.md
  requirements.txt
```

## 虚拟环境

建议始终使用项目内虚拟环境，避免影响系统 Python：

```bash
bash tools/semantic_map_gui/setup_venv.sh
```

脚本会在 `tools/semantic_map_gui/.venv` 下创建独立环境，并安装 `requirements.txt` 中的依赖。

如果系统缺少 Qt 运行库，可先尝试：

```bash
sudo apt-get install -y libegl1 libxkbcommon-x11-0
```

手动方式如下：

```bash
python3 -m venv tools/semantic_map_gui/.venv
source tools/semantic_map_gui/.venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r tools/semantic_map_gui/requirements.txt
```

## 运行

推荐直接使用启动脚本，它会优先使用本工具自己的 `.venv`：

```bash
bash tools/semantic_map_gui/run_gui.sh --map /home/yangxuan/ros_map_test/maps/arena.yaml
```

如果你已经手动激活了虚拟环境，也可以直接运行：

```bash
source tools/semantic_map_gui/.venv/bin/activate
python tools/semantic_map_gui/semantic_map_gui.py --map /home/yangxuan/ros_map_test/maps/arena.yaml
```

## 使用说明

1. 启动后自动读取 `arena.yaml`，并根据 `image` 字段找到 `arena.pgm`。
2. 鼠标移动时，右侧底部显示：
   - 图像像素坐标 `u, v`
   - ROS 地图坐标 `x, y`
3. 顶部工具栏：
   - `Select`：点选已有对象，直接拖动位置；选中对象会高亮，顶点手柄可单独拖动
   - `Add Pose`：左键按下确定位置，拖动确定朝向，松开后自动带出 `yaw`
   - `Add Box Zone`：左键拖拽框选矩形区域，松开后输入名称和类型
   - `Add Polygon`：左键加顶点，右键闭合
   - `Add Line`：左键按下起点，拖动到终点并松开，生成两点直线
   - `Add Route`：左键加路径点，右键结束
   - `Snap`：开启后，创建和拖动会按地图分辨率吸附
   - `Rect Lock`：开启后，矩形框拖角点时保持矩形
   - `Language`：可切换中文 / English
4. 右侧 `Objects` 列表可选中对象，并修改：
   - `Name`
   - `Type`：下拉选择，`pose / polygon / route` 会显示不同类型候选
   - `Yaw`，仅对 `pose` 生效
   - `Center X / Center Y`：查看或设置选中对象的当前中心位置，单位米
   - `Move dX / Move dY`：按米制增量平移选中对象
   - `Label Size`：调节地图上语义文字大小
   - `Show Origin`：显示或隐藏地图原点标记
5. 删除对象时，可以先在 `Objects` 列表中选中对象，也可以先在地图上点中对象；选中项会高亮显示。
6. 如果选中了 `polygon` 或 `route`，地图上会显示黄色顶点手柄，拖动手柄即可修改形状。
7. `Open Semantic YAML` 可导入已有语义地图。
8. `Save Semantic YAML` 可导出语义地图。

## 坐标约定

严格按 ROS OccupancyGrid 约定：

```text
x = origin_x + (u + 0.5) * resolution
y = origin_y + (height - v - 0.5) * resolution
```

逆变换：

```text
u = (x - origin_x) / resolution - 0.5
v = height - (y - origin_y) / resolution - 0.5
```

## 测试

最小测试脚本会验证 `pixel_to_map` 和 `map_to_pixel` 互逆：

```bash
source tools/semantic_map_gui/.venv/bin/activate
python tools/semantic_map_gui/test_coordinate_transform.py
```

如果你想快速检查启动链路：

```bash
bash tools/semantic_map_gui/run_gui.sh --map maps/arena.yaml
```

## YAML 输出格式

导出结果示例：

```yaml
map:
  frame_id: map
  resolution: 0.02
  width: 200
  height: 200
  origin: [0.0, 0.0, 0.0]
  image: /home/yangxuan/ros_map_test/maps/arena.pgm
task_points: []
zones: []
routes: []
```

所有保存数值会自动保留 3 位小数。

## 已知限制

- 当前导入已有 `semantic_map.yaml` 时，会检查其中的 `map.image` 是否与当前底图一致。
- 当前不依赖 ROS2 运行时，仅作为独立桌面标注工具使用。
