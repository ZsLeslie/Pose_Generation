# 相机位姿生成、激光点云拼接与缺陷映射

- **已有点云和位姿**，可直接[映射缺陷](#映射缺陷)。只需映射功能时，可单独复制 [defect_mapping](defect_mapping/README.md)。
- **只有 COLMAP 模型和原始扫描**，先[生成米制点云和位姿](#生成米制点云和位姿)。

以下命令在项目根目录运行，使用 Python 3.10 或以上版本。

```powershell
python -m pip install -r requirements.txt
```

## 映射缺陷

### 左右相机批量映射

以下命令使用项目现有的 `outputs/456/pipeline/laser/laser.ply` 和 `json/defect_infos_by_distance.json`。每次映射请指定尚不存在的输出目录。

```powershell
python defect_mapping/map_side_defects.py --camera left  --laser outputs/456/pipeline/laser/laser.ply --overlays --output outputs/456/left_defects_02
python defect_mapping/map_side_defects.py --camera right --laser outputs/456/pipeline/laser/laser.ply --overlays --output outputs/456/right_defects_02
```

#### map_side_defects.py 参数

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

点云与位姿必须共用米制世界坐标系。左右图应已去畸变并保留采集时的镜像方向。程序会将投影坐标水平翻转一次，每个像素保留相机前方深度最小的激光点。

在 CloudCompare 中打开 `laser_marked.ply` 查看标红的缺陷，或打开 `defect_laser.ply` 单独查看命中点。`mapping.json` 记录各缺陷对应的像素和原始点云索引。`--overlays` 会在 `overlays/` 下生成带绿色轮廓和红色投影点的预览图。

### 手动标注与单图映射

运行 `python annotate.py` 或双击 `start_annotation.cmd`。打开图像后沿缺陷边缘点击，按 Enter 闭合，按 Ctrl+S 保存标注和预览。以下命令使用一张已有标注的左图。

```powershell
python defect_mapping/map_defects.py left_images/left_1785227760700.jpg.defects.json --laser outputs/456/pipeline/laser/laser.ply --output outputs/single
```

单图脚本根据图像文件名选择相机。前图需要米制 COLMAP 模型和对应深度图。输入格式、深度参数和自检方法见[独立映射工具说明](defect_mapping/README.md)。

### 将缺陷点云投回左右图

下面的命令使用上文批量映射生成的点云。指定 `--annotations` 可验证批量标注中的全部左图或右图。

```powershell
python defect_mapping/project_defects.py outputs/456/left_defects_02/defect_laser.ply --camera left --annotations json/defect_infos_by_distance.json --output outputs/left_projection
python defect_mapping/project_defects.py outputs/456/right_defects_02/defect_laser.ply --camera right --annotations json/defect_infos_by_distance.json --output outputs/right_projection
```

省略 `--annotations` 时，程序优先查找所选相机的 `*.defects.json` 手动标注，找不到有效标注时读取默认批量 JSON。输出 PNG 中绿色为标注轮廓，红点为画面内所有投影点，包括轮廓外的点。每帧的坐标和命中统计保存在 `projection.json`。

### 将缺陷点云投到前相机图像

使用 [project_front_defects.py](defect_mapping/project_front_defects.py) 验证左右相机提取的缺陷点。这里的 `--camera` 指点云来源，目标始终为前相机，投影不做水平翻转。

前相机默认使用去畸变图和 COLMAP 针孔模型。程序从图像目录的上一级读取 `calib_front.json`，将 `json/defect_infos_by_distance_labeled.json` 中的前图轮廓转换到去畸变图上，原标注文件保持不变。

本机任务 456 已有左侧缺陷点云，在项目根目录运行即可。

```powershell
python defect_mapping/project_front_defects.py --images D:/Data/CarData/task_456/images_undistorted
```

程序根据 `task_456` 找到 `outputs/456/` 下的模型和左侧点云，结果写入 `outputs/456/front_projection/`。需要深度筛选时追加 `--depth-dir depth`。使用上文生成的右侧点云时追加 `--camera right --laser outputs/456/right_defects_02/defect_laser.ply`。完整参数和报告字段见[前相机投影说明](defect_mapping/README.md#前相机投影)。

## 生成米制点云和位姿

完整流程需要 COLMAP 命令行程序。若未加入 PATH，请用 `--colmap-bin` 指定可执行文件。

| 默认输入 | 要求 |
|---|---|
| `colmap/sparse/` | 已注册的前相机图像和稀疏模型。默认目录下没有图像位姿文件时，程序会查找 `0/` 子目录 |
| `distance.xlsx` | 按图像名匹配的累计里程，单位为米。也可用 `--distance` 指定每行格式为 `距离 图像名` 的 TXT |
| `scan/scan.json` | 每行一条激光扫描记录，时间戳与相机使用同一时钟 |
| `extrinsics/rig_extrinsics.yaml` | 前相机到左、中、右相机的刚体外参，平移单位为米 |

```powershell
python main.py --output outputs/pipeline
```

程序以参考前相机的光心为原点，X 向右、Y 向下、Z 向前。默认使用按图像名自然排序的第一张已注册前图，可用 `--reference-image` 更换。已有结果时请换用新目录，确认要替换原结果时才使用 `--overwrite`。

| 输出 | 内容 |
|---|---|
| `sparse_metric/` | 米制 COLMAP 模型和尺度拟合报告 `scale_report.json` |
| `laser/` | 拼接点云 `laser.ply`、扫描位姿 `laser_poses.json` 和拼接报告 `laser_report.json` |
| `poses/` | 前、左、中、右四相机的 `poses.json` 和 `poses.csv` |
| `pipeline_report.json` | 输入路径、参考帧、尺度和各阶段统计 |

**使用新生成的结果映射时，同时指定 `--laser` 和 `--poses`。** 这样会使用同一次运行生成的点云与位姿。

```powershell
python defect_mapping/map_side_defects.py --camera right --laser outputs/pipeline/laser/laser.ply --poses outputs/pipeline/poses/poses.json --output outputs/right_defects --overlays
```

### 常用选项

- 默认使用 COLMAP 稀疏点优化雷达外参和测距偏置。`--no-sparse-alignment` 使用固定外参，`--laser-extrinsics` 可指定含 `H_front_from_laser` 的米制 YAML。
- `--skip-laser` 跳过雷达拼接，仅生成米制模型和相机位姿。
- `--sync-pose-outlier-filter` 从四相机位姿中同步剔除雷达插值时排除的异常帧。需启用雷达拼接和异常检测。

### 单独运行与可视化

已有米制模型时，可按需单独拼接点云或导出位姿。`--metric-model` 仅适用于已经按米定标的模型。

```powershell
python src/laser_ply.py --model outputs/pipeline/sparse_metric --output outputs/laser
python src/generate_poses.py --model outputs/pipeline/sparse_metric --metric-model --output outputs/poses
```

使用主流程生成的 CSV 导出交互式轨迹图、静态图和路程统计。

```powershell
python src/visualize_poses.py --csv outputs/pipeline/poses/poses.csv --output outputs/pipeline/plots
```
