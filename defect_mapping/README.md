# 相机缺陷映射到激光点云

可单独复制整个 `defect_mapping/` 文件夹。工具直接读取已有点云、相机参数和标注，无需安装 COLMAP 或 OpenMVS。

## 安装与自检

在本文件夹内使用 Python 3.10 或以上版本运行。自检使用临时生成的测试数据。

```powershell
python -m pip install -r requirements.txt
python test_mapping.py
```

## 批量映射左右图

以下示例假设数据放在上一级目录，点云为 `../outputs/456/pipeline/laser/laser.ply`。独立使用时按实际位置修改路径。每次运行请指定新输出目录。

```powershell
python map_side_defects.py --camera right --data-root .. --laser ../outputs/456/pipeline/laser/laser.ply --output results/right --overlays
python map_side_defects.py --camera left  --data-root .. --laser ../outputs/456/pipeline/laser/laser.ply --output results/left  --overlays
```

### map_side_defects.py 参数

所有参数均可选。表中 `<camera>` 为 `left` 或 `right`。默认输入路径以 `--data-root` 为基准，手动传入的相对路径以当前工作目录为基准。

| 参数 | 用途 | 默认值 |
|---|---|---|
| `--camera` | 选择左相机 `left` 或右相机 `right` | `left` |
| `--data-root` | 数据根目录 | 当前工作目录 |
| `--annotations` | 批量缺陷标注文件 | `json/defect_infos_by_distance.json` |
| `--images` | 所选相机的图像目录 | `<camera>_images/` |
| `--poses` | 所选相机的米制位姿文件 | `json/<camera>/poses.json` |
| `--intrinsics` | 所选相机的内参 YAML | `extrinsics/<camera>_camera_intrinsic.yaml` |
| `--left-intrinsics` | 指定左相机内参，仅限左图 | 未指定 |
| `--right-intrinsics` | 指定右相机内参，仅限右图 | 未指定 |
| `--laser` | 指定 ASCII XYZ/RGB 点云文件 | `<data-root>/pipeline/laser/laser.ply` |
| `--output` | 保存结果的新目录 | `<data-root>/<camera>_defects/` |
| `--overlays` | 保存带轮廓和命中点的预览图，无需传值 | 关闭 |
| `-h`、`--help` | 显示命令帮助并退出 | — |

三个内参选项只能选一个。左图默认目录或位姿文件缺失时，程序分别回退到 `images/` 和 `json/poses.json`。使用其他点云时，请通过 `--laser` 和 `--poses` 指定同一米制世界坐标系下的点云和位姿。

批量标注为 JSON 数组。每条记录包含 `distance` 和所选相机的图像名、缺陷列表，例如 `right_image_name` 和 `right`。每个缺陷包含 `uuid`、`fault_type`、`score`、`size.contour`。轮廓用原图整数像素 `[x, y]` 表示，空缺陷列表会跳过。

## 单图映射

`map_defects.py` 读取 `defect-regions-v1` 格式的手动标注，无需加载原图。

```powershell
python map_defects.py ../left_images/left_1785227760700.jpg.defects.json --data-root .. --laser ../outputs/456/pipeline/laser/laser.ply --output results/single
```

- **左图和右图**按文件名前缀选择相机，保留投影落入多边形的所有点。左图用 `--poses` 和 `--left-intrinsics`，右图用 `--right-poses` 和 `--right-intrinsics`。
- **前图**使用 `--model` 指定米制 COLMAP 模型目录，默认为 `<data-root>/pipeline/sparse_metric/`。目录中需包含 `images.bin` 或 `images.txt` 及 `cameras.bin`，支持 PINHOLE 和 SIMPLE_PINHOLE。深度图默认为 `<data-root>/depth/<图像主名>.png`，须为单通道 16 位。默认将深度值除以 1000 换算为米，允许的相机 Z 深度差为 0.10 米。可用 `--depth-dir`、`--depth-scale`、`--tolerance` 调整。
- 单图模式优先读取 `<data-root>/pipeline/laser_corrected/laser.ply`，缺失时使用 `<data-root>/pipeline/laser/laser.ply`。指定 `--laser` 可直接选择点云。 省略 `--output` 时，结果写入 `<data-root>/defects/<图像主名>/`。

## 将缺陷点云投回左右图

`project_defects.py` 接收一个已有的缺陷 PLY，将其投到所选相机的标注图像。下面的命令使用上文批量映射的结果。

```powershell
python project_defects.py results/right/defect_laser.ply --camera right --data-root .. --annotations ../json/defect_infos_by_distance.json --output results/right_projection
python project_defects.py results/left/defect_laser.ply --camera left --data-root .. --annotations ../json/defect_infos_by_distance.json --output results/left_projection
```

| 参数 | 用途 |
|---|---|
| `laser` | 必填位置参数，待验证的 ASCII XYZ/RGB 点云 |
| `--output` | 必填，指定一个尚不存在的输出目录 |
| `--camera` | 目标相机，`left`（默认）或 `right` |
| `--annotations` | 指定批量标注 JSON。省略时优先读取图像目录下所选相机的非空 `*.defects.json`，没有对应手动标注时读取 `<data-root>/json/defect_infos_by_distance.json` |
| `--data-root`、`--images`、`--poses` | 与批量映射使用相同的路径规则 |
| `--intrinsics`、`--left-intrinsics`、`--right-intrinsics` | 可选其一，内参要与目标相机一致 |

每张 PNG 显示绿色标注轮廓和画面内的全部红色投影点。验证保留同一像素上的不同深度及轮廓外的点，使用亚像素坐标判断点是否在多边形内。计数可能与批量映射不同。

`projection.json` 按帧记录位姿匹配时间差、画面内点数、落入任一轮廓的去重点数和各区域的命中数。批量标注用 UUID 标识区域，手动标注使用标签。`projected_points[].vertex_index` 从 0 开始，对应本次传入的 PLY，`x` 和 `y` 为投影坐标。

## 前相机投影

`project_front_defects.py` 将世界坐标系中的缺陷点投到模型中所有已注册的 `front_*` 图像，包括无标注的帧。使用与点云共用米制世界坐标系的 COLMAP 模型，无需重新应用侧相机外参或镜像。标注按 `front_image_name` 匹配，每个 `front[].size.contour` 使用对应图像的像素坐标。

默认使用 `images_undistorted/` 下的去畸变前图。程序读取同级的 `calib_front.json`，用原始内参 `K`、畸变系数 `D` 和 COLMAP 针孔内参将原图轮廓转换到去畸变图上。绘图和区域命中统计使用同一组转换后的坐标，原始 JSON 保持不变。

以下示例在本文件夹内运行，使用上文生成的左侧缺陷点云。

```powershell
python project_front_defects.py --data-root .. --images D:/Data/CarData/task_456/images_undistorted --laser results/left/defect_laser.ply
```

若图像目录的父目录名为 `task_<数字>`，且 `<data-root>/outputs/<数字>/` 存在，程序以该目录为下表的 `<base>`，否则使用 `<data-root>`。显式指定的路径优先。

| 参数 | 用途与默认值 |
|---|---|
| `--camera`、`--source-camera` | 缺陷点云来源，`left`（默认）或 `right`，目标为前相机 |
| `--data-root` | 默认当前工作目录。显式传入的相对路径从当前工作目录解析 |
| `--laser` | 默认 `<base>/<camera>_defects/defect_laser.ply`，缺失时查找 `<base>/defects/<camera>/defect_laser.ply` |
| `--model` | 默认 `<base>/pipeline/sparse_metric`，需提供 `cameras.bin` 和 `images.bin` 或 `images.txt`，支持 PINHOLE 与 SIMPLE_PINHOLE |
| `--annotations` | 默认 `<data-root>/json/defect_infos_by_distance_labeled.json` |
| `--images` | 默认 `<data-root>/images_undistorted/`，图像须已去畸变 |
| `--annotation-calibration` | 默认读取图像目录上一级的 `calib_front.json`，包含 `image_width`、`image_height`、`K`、`D`。标定文件在其他位置时指定 |
| `--undistorted` | 仅当标注也已去畸变时使用，跳过轮廓转换，无需指定标定文件 |
| `--raw-calibration` | 显式传入原始标定 JSON 切换到原图模式。使用原图标注，图像目录默认查找 `<data-root>/images/` 或 `image/`。不能与以上两个标定选项同用 |
| `--depth-dir` | 可选。为每张前图提供同名的单通道 16 位 PNG 深度图 |
| `--depth-scale`、`--tolerance` | 深度像素值除以缩放系数（默认 1000）换算为米。允许的相机 Z 深度差默认 0.10 米 |
| `--output` | 默认为 `<base>/front_projection/`，原图模式为 `<base>/front_projection_raw/`。右侧来源加 `right_` 前缀。目录已存在时需指定新目录 |
| `-h`、`--help` | 查看参数并退出 |

图像尺寸须与模型一致。原图按畸变模型投影，深度始终在去畸变坐标系中采样。仅落在原图视野内、超出去畸变视野的点只出现在直接投影结果中。

- `overlays/` 显示绿色标注轮廓和红色投影点。启用深度筛选时，`depth_overlays/` 另存深度一致的投影点。
- `projection.json` 记录每帧和各缺陷的命中数、顶点索引及汇总。`frames[].regions[].contour` 保存投影图上的轮廓坐标。重叠区域分别计数，每帧命中数按顶点去重。
- `points/<图像文件名>.json` 中的 `vertex_indices[i]` 是本次输入 PLY 中从 0 开始的顶点编号，对应 `pixels_xy[i]`。启用深度筛选后，`depth_vertex_indices` 列出通过筛选的顶点编号。

## 侧相机投影约定

点云为 ASCII PLY 1.0，顶点字段依次为 `x y z red green blue`。位姿与点云须共用米制世界坐标系。侧相机按图像时间戳匹配 `frames[].front_image_name` 中 50 毫秒内唯一最近的帧，读取对应侧的 `camera_from_world`。

左右图应已去畸变，尺寸与内参 YAML 一致。程序按水平翻转后标定、原采集方向标注的约定，在投影后执行一次 `x = width - 1 - x`。批量模式为每个像素保留最小正 Z 的激光点。无采样的像素不补点，稀疏点云仍可能存在遮挡误差。

## 输出

- `mapping.json` 记录各区域的命中点。批量结果中，`pixels_xy[i]` 对应 `laser_vertex_indices_zero_based[i]` 指定的输入顶点，编号从 0 开始。重叠区域分别记录。
- 有命中时生成标红的完整点云 `laser_marked.ply` 和去重后的缺陷点云 `defect_laser.ply`。前图有可用深度样本时另存 `defect_depth.ply`。
- 批量运行加 `--overlays` 后，`overlays/` 保存绿色缺陷轮廓和红色命中点的预览图。
