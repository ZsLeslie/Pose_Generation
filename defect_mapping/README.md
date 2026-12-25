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
python map_side_defects.py --camera right --data-root .. --pipeline ../outputs/456/pipeline --output results/right --overlays
python map_side_defects.py --camera left  --data-root .. --pipeline ../outputs/456/pipeline --output results/left  --overlays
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
| `--pipeline` | 点云拼接结果目录 | `pipeline/` |
| `--laser` | 指定 ASCII XYZ/RGB 点云文件 | `<pipeline>/laser/laser.ply` |
| `--output` | 保存结果的新目录 | `<pipeline>` 的上级目录下的 `<camera>_defects/` |
| `--overlays` | 保存带轮廓和命中点的预览图，无需传值 | 关闭 |
| `-h`、`--help` | 显示命令帮助并退出 | — |

三个内参选项只能选一个。左图默认目录或位姿文件缺失时，程序分别回退到 `images/` 和 `json/poses.json`。指定 `--pipeline` 不会自动切换位姿文件，如需使用同一次拼接导出的位姿，请同时传入 `--poses`。

批量标注为 JSON 数组。每条记录包含 `distance` 和所选相机的图像名、缺陷列表，例如 `right_image_name` 和 `right`。每个缺陷包含 `uuid`、`fault_type`、`score`、`size.contour`。轮廓用原图整数像素 `[x, y]` 表示，空缺陷列表会跳过。

## 单图映射

`map_defects.py` 读取 `defect-regions-v1` 格式的手动标注，无需加载原图。

```powershell
python map_defects.py ../left_images/left_1785227760700.jpg.defects.json --data-root .. --pipeline ../outputs/456/pipeline --output results/single
```

- **左图和右图**按文件名前缀选择相机，保留投影落入多边形的所有点。左图用 `--poses` 和 `--left-intrinsics`，右图用 `--right-poses` 和 `--right-intrinsics`。
- **前图**需要 `<pipeline>/sparse_metric/` 中的 `images.bin` 或 `images.txt` 及 `cameras.bin`，支持 PINHOLE 和 SIMPLE_PINHOLE。深度图默认为 `<data-root>/depth/<图像主名>.png`，须为单通道 16 位。默认将深度值除以 1000 换算为米，允许的相机 Z 深度差为 0.10 米。可用 `--depth-dir`、`--depth-scale`、`--tolerance` 调整。
- 单图模式优先读取 `<pipeline>/laser_corrected/laser.ply`，缺失时使用 `<pipeline>/laser/laser.ply`。指定 `--laser` 可直接选择点云。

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

## 投影约定

点云为 ASCII PLY 1.0，顶点字段依次为 `x y z red green blue`。位姿与点云须共用米制世界坐标系。侧相机按图像时间戳匹配 `frames[].front_image_name` 中 50 毫秒内唯一最近的帧，读取对应侧的 `camera_from_world`。

左右图应已去畸变，尺寸与内参 YAML 一致。程序按水平翻转后标定、原采集方向标注的约定，在投影后执行一次 `x = width - 1 - x`。批量模式为每个像素保留最小正 Z 的激光点。无采样的像素不补点，稀疏点云仍可能存在遮挡误差。

## 输出

- `mapping.json` 记录各区域的命中点。批量结果中，`pixels_xy[i]` 对应 `laser_vertex_indices_zero_based[i]` 指定的输入顶点，编号从 0 开始。重叠区域分别记录。
- 有命中时生成标红的完整点云 `laser_marked.ply` 和去重后的缺陷点云 `defect_laser.ply`。前图有可用深度样本时另存 `defect_depth.ply`。
- 批量运行加 `--overlays` 后，`overlays/` 保存绿色缺陷轮廓和红色命中点的预览图。
