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

`--data-root` 默认为当前工作目录。下表中的默认路径相对于数据目录。命令行显式传入的相对路径均从当前工作目录解析。

| 参数 | 默认值 |
|---|---|
| `--annotations` | `json/defect_infos_by_distance.json` |
| `--images` | `left_images/` 或 `right_images/` |
| `--poses` | `json/left/poses.json` 或 `json/right/poses.json` |
| `--intrinsics` | `extrinsics/left_camera_intrinsic.yaml` 或 `extrinsics/right_camera_intrinsic.yaml` |
| `--pipeline` | `pipeline/` |
| `--laser` | 所选 `--pipeline` 目录下的 `laser/laser.ply`，可直接指定其他 PLY |
| `--output` | 与所选 `--pipeline` 目录同级的 `left_defects/` 或 `right_defects/` |

批量标注为 JSON 数组。每条记录包含 `distance` 和所选相机的图像名、缺陷列表，例如 `right_image_name` 和 `right`。每个缺陷包含 `uuid`、`fault_type`、`score`、`size.contour`。轮廓用原图整数像素 `[x, y]` 表示，空缺陷列表会跳过。

## 单图映射

`map_defects.py` 读取 `defect-regions-v1` 格式的手动标注，无需加载原图。

```powershell
python map_defects.py ../left_images/left_1785227760700.jpg.defects.json --data-root .. --pipeline ../outputs/456/pipeline --output results/single
```

- **左图和右图**按文件名前缀选择相机，保留投影落入多边形的所有点。左图用 `--poses` 和 `--left-intrinsics`，右图用 `--right-poses` 和 `--right-intrinsics`。
- **前图**需要 `<pipeline>/sparse_metric/` 中的 `images.bin` 或 `images.txt` 及 `cameras.bin`，支持 PINHOLE 和 SIMPLE_PINHOLE。深度图默认为 `<data-root>/depth/<图像主名>.png`，须为单通道 16 位。默认将深度值除以 1000 换算为米，允许的相机 Z 深度差为 0.10 米。可用 `--depth-dir`、`--depth-scale`、`--tolerance` 调整。
- 单图模式优先读取 `<pipeline>/laser_corrected/laser.ply`，缺失时使用 `<pipeline>/laser/laser.ply`。指定 `--laser` 可直接选择点云。

## 投影约定

点云为 ASCII PLY 1.0，顶点字段依次为 `x y z red green blue`。位姿与点云须共用米制世界坐标系。侧相机按图像时间戳匹配 `frames[].front_image_name` 中 50 毫秒内唯一最近的帧，读取对应侧的 `camera_from_world`。

左右图应已去畸变，尺寸与内参 YAML 一致。程序按水平翻转后标定、原采集方向标注的约定，在投影后执行一次 `x = width - 1 - x`。批量模式为每个像素保留最小正 Z 的激光点。无采样的像素不补点，稀疏点云仍可能存在遮挡误差。

## 输出

- `mapping.json` 记录各区域的命中点。批量结果中，`pixels_xy[i]` 对应 `laser_vertex_indices_zero_based[i]` 指定的输入顶点，编号从 0 开始。重叠区域分别记录。
- 有命中时生成标红的完整点云 `laser_marked.ply` 和去重后的缺陷点云 `defect_laser.ply`。前图有可用深度样本时另存 `defect_depth.ply`。
- 批量运行加 `--overlays` 后，`overlays/` 保存绿色缺陷轮廓和红色命中点的预览图。
