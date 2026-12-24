# 四相机位姿、激光拼接与缺陷映射

## 手动标注缺陷

Windows 下双击 `start_annotation.cmd`，也可在装有 Tk 和 Pillow 的 Python 环境运行 `python annotate.py`。

1. 点击“打开图片 / 标注”，选择前相机或左右侧相机原图。后续使用深度图定位时，建议选用重建时使用的去畸变照片。
2. 沿缺陷边缘逐点点击，按 Enter 或点击首点闭合。也可选择“矩形”拖出范围。输入缺陷名称后可继续标注下一个区域。
3. 滚轮缩放，中键拖动平移。右键撤回一个顶点，Esc 取消绘制。选中右侧区域可拖动顶点、改名或删除。Ctrl+Z 撤销。
4. 按 Ctrl+S 同时保存标注数据和带轮廓、编号、名称的原分辨率预览图。例如 `front_1785227794915.jpg.defects.json` 和 `front_1785227794915.jpg.defects.annotated.png` 默认保存到原图目录。打开原图可自动加载同名标注。使用“另存为”时，预览图随 JSON 一起保存到指定目录，可直接打开另存的 JSON 继续编辑。

JSON 中 `imagePath` 指向原图，`imageWidth` 和 `imageHeight` 记录原图尺寸。每个 `shapes` 元素包含缺陷名称 `label` 和按边界顺序排列的 `points`。每个顶点为原图像素坐标 `[x, y]`，左上角为 `[0, 0]`，向右、向下为正。矩形也存为四个顶点，首尾自动相连。

使用 `extrinsics/rig_extrinsics.yaml` 中的刚体外参，将 `colmap/sparse` 中每一帧前相机位姿转换为左、中、右相机位姿。中相机记为 `mid`，与 YAML 一致。

## 批量将左图或右图缺陷映射到激光点云

在项目根目录运行以下命令。使用已安装 `requirements.txt` 依赖的 Python 环境，例如本机的 `lidar` 环境。

```powershell
conda run -n lidar python map_side_defects.py --camera right --overlays
conda run -n lidar python map_side_defects.py --camera left --overlays
```

每次运行只读取 `json/defect_infos_by_distance.json` 中所选相机的非空标注。省略 `--camera` 时默认选择左相机。原来的 `map_left_defects.py` 命令仍可使用。

| 相机 | 图像名与缺陷字段 | 图像目录 | 位姿文件 | 内参文件 |
|---|---|---|---|---|
| `right` | `right_image_name`、`right` | `right_images/` | `json/right/poses.json` | `extrinsics/right_camera_intrinsic.yaml` |
| `left` | `left_image_name`、`left` | `left_images/` | `json/left/poses.json` | `extrinsics/left_camera_intrinsic.yaml` |

程序按时间戳匹配 50 毫秒内唯一最近的帧，使用该帧的 `poses.right.camera_from_world` 或 `poses.left.camera_from_world` 投影。缺少左相机默认图像目录或位姿文件时，分别回退到旧路径 `images/` 或 `json/poses.json`。默认点云为 `outputs/456/pipeline/laser/laser.ply`，须与位姿共用米制世界坐标系。可用 `--annotations`、`--images`、`--poses`、`--intrinsics`、`--laser` 指定输入。内参参数也可按所选相机写成 `--right-intrinsics` 或 `--left-intrinsics`。

沿用下文的侧相机去畸变和镜像约定，程序把投影坐标取整到最近像素，同一像素只保留相机坐标系中正 Z 最小的点。每个缺陷的 `size.contour` 在原图尺寸内独立填充，包含轮廓边界。激光点云较稀疏，没有激光采样的像素不会补点，同像素深度筛选也无法消除所有遮挡。

右图默认输出到 `outputs/456/right_defects/`，左图默认输出到 `outputs/456/left_defects/`。再次运行时用 `--output outputs/456/right_defects_02` 等参数指定新目录。

- `laser_marked.ply` 保留输入点云顺序，将命中点标红。`defect_laser.ply` 仅包含命中点，按输入顶点索引去重并排序。全部未命中时不写 PLY。
- `mapping.json` 中的 `frames[].regions[]` 保留每个缺陷的 `uuid`、`fault_type`、`score`、掩膜像素数及命中点数。`pixels_xy[i]` 是原图左上角起算的 `[x, y]`，对应 `laser_vertex_indices_zero_based[i]` 指定的输入 PLY 顶点，索引从 0 开始。跨帧或重叠区域的对应关系分别记录，未命中的区域保留空列表。
- 加上 `--overlays` 后，`overlays/` 会保存所选相机的原分辨率预览，绿色为缺陷轮廓，红点为命中像素。

## 将任一侧的缺陷点云投影到前相机图像

```powershell
conda run -n lidar python project_front_defects.py --camera left --depth-dir depth
conda run -n lidar python project_front_defects.py --camera right --depth-dir depth
```

`--camera` 指定点云来源，也可以写成 `--source-camera`。默认读取 `outputs/456/left_defects/defect_laser.ply`，指定 `right` 时读取 `outputs/456/right_defects/defect_laser.ply`。显式指定的 `--laser` 优先。两种来源都使用前相机的位姿和内参，已经位于世界坐标系的点无需再做侧相机镜像或外参变换。

程序优先查找 `D:/Data/CarData/task_456/images`，该目录不存在时使用本机的 `D:/Data/CarData/task_456/image`。通过 `--laser`、`--images` 和 `--annotations` 可更换输入。前相机位姿和去畸变内参读取自 `outputs/456/pipeline_cad/sparse_metric`。使用其他点云时，需用 `--model` 指定与点云共用米制世界坐标系的模型。

原图模式从图像目录的上一级读取 `calib_front.json`（可用 `--raw-calibration` 指定），使用其中的 K 和 D 将激光点投影到带镜头畸变的像素坐标。前图不做水平翻转。程序按 `front_image_name` 匹配 `json/defect_infos_by_distance_labeled.json` 中的 `front[].size.contour`，直接使用原始轮廓。深度图仍按去畸变坐标采样，超出深度图视野的原图投影点只出现在直接投影图中。

默认结果写在 `outputs/456/` 下，重跑时用 `--output` 指定新目录。

| 点云来源 | 前相机原图 | 前相机去畸变图（`--undistorted`） |
|---|---|---|
| `left` | `front_projection_raw/` | `front_projection/` |
| `right` | `right_front_projection_raw/` | `right_front_projection/` |

使用 `--undistorted` 时默认读取 `images_undistorted/`。若需将原图标注转换到去畸变图像上，可用 `--annotation-calibration D:/Data/CarData/task_456/calib_front.json`，此参数自动启用去畸变图模式。

- `overlays/` 用绿色绘制标注轮廓，用红色显示全部画面内投影，可能包含被遮挡点。
- `depth_overlays/` 在指定 `--depth-dir` 时额外生成。保留相机 Z 与有效深度差不超过 `--tolerance`（默认 0.10 米）的点。深度 PNG 像素值除以 `--depth-scale`（默认 1000）得到米。
- `projection.json` 记录各帧、各标注的命中数和缺陷点索引。每帧 `points/<图像名>.json` 中的 `vertex_indices[i]` 为输入缺陷 PLY 从 0 开始的顶点序号，`pixels_xy[i]` 是对应的整数像素坐标。启用深度筛选时，`depth_vertex_indices` 列出通过筛选的顶点序号。

## 将单张图像的手动标注映射到激光点云

在项目根目录执行以下命令。程序根据标注 JSON 的 `imagePath` 文件名自动选择相机，运行时无需加载原图。

```powershell
python map_defects.py front_1785227724090.jpg.defects.json --output outputs/456/defects/run_02
python map_defects.py left_1785227760700.json --output outputs/456/defects/left_1785227760700
python map_defects.py right_images/right_1785227493506.jpg.defects.json
```

默认在 `outputs/456/pipeline` 下先查找 `laser_corrected/laser.ply`，找不到时使用 `laser/laser.ply`。可通过 `--pipeline` 和 `--laser` 指定其他目录或点云。输入应为同一世界坐标系下的米制位姿与本项目导出的 ASCII 激光点云。

**左右侧相机直接投影**。请在已去畸变、保留采集时镜像方向的图像上标注。`src/side_camera.py` 按时间戳匹配 50 毫秒内唯一最近的前相机帧，再读取该帧对应侧的 `camera_from_world`。左右相机标定时均做过水平翻转，因此程序在针孔投影后用 `x = 图像宽度 - 1 - x` 将投影点换回标注坐标。投影时忽略 YAML 中的畸变系数。如果去畸变时使用了新内参、裁剪或缩放，请在 YAML 中提供相应的 `camera_matrix` 和图像尺寸。

侧相机的位姿和内参默认路径与批量映射相同。使用 `--poses` 和 `--intrinsics` 可以覆盖自动选择的路径。原有的 `--right-poses`、`--left-intrinsics` 和 `--right-intrinsics` 仍可使用。

投影落入多边形的激光点都会标红，可能包含被遮挡的点。此模式无需深度图，跳过深度筛选和 `defect_depth.ply` 导出。

**前相机深度筛选**。程序从 `sparse_metric` 读取相机参数，按照片名匹配 `depth/` 下的 16 位深度图，可用 `--depth-dir` 修改路径。原图和深度图应有相同视野，程序按宽高比例换算坐标。

程序将深度值除以 `--depth-scale`（默认 1000），丢弃零值和孤立的深度异常点。激光点投回原图后，需落在标注多边形内，且沿相机前方的深度与对应像素相差不超过 `--tolerance`（默认 0.10 米）。这个参数控制筛选范围，不能用作定位精度。

每次运行使用新目录。省略 `--output` 时默认写到 `outputs/456/defects/<图像名>/`。用 CloudCompare 打开 `laser_marked.ply` 查看完整点云中的红点，或打开 `defect_laser.ply` 单独查看命中的激光点。`defect_depth.ply` 为深度图还原的蓝色区域。`mapping.json` 记录各个标注的点数、深度差以及激光点在输入 PLY 中从 0 开始的序号。没有匹配时只输出报告和可用的深度点。

## 将缺陷点云投影到已标注的侧相机图像

```powershell
python project_defects.py outputs/456/front_1785227720580/defect_laser.ply --camera left --output outputs/456/left_projection
python project_defects.py outputs/456/front_1785227720580/defect_laser.ply --camera right --output outputs/456/right_projection
```

这里 `--camera` 选择目标相机，默认是 `left`。程序在所选图像目录中读取 `annotate.py` 生成的 `*.defects.json`，根据 `imagePath` 筛选同侧且有多边形的图像。只有距离标注 JSON 时，请用 `map_side_defects.py --camera right --overlays` 等命令查看命中点。

点云须与位姿共用米制世界坐标系。图像、位姿和内参默认路径与批量映射相同，支持 `--images`、`--poses` 和 `--intrinsics`。手工多边形按亚像素坐标判断，批量距离标注按取整后的像素掩膜判断，两种模式的边界点数量可能不同。

请指定尚不存在的输出目录。每张 PNG 用绿色勾勒标注，用红点显示画面内的投影，包括多边形外的点。`projection.json` 记录匹配帧、时间差、画面内点数、标注内去重点数及各投影点的像素坐标和输入 PLY 序号（从 0 开始）。程序不判断遮挡，标注内点数占画面内点数的比例不能直接衡量标定精度。

## 主程序

推荐入口为项目根目录的 `main.py`，按以下顺序调用项目模块：

1. 通过 `transformZ.align_model()`，根据距离文件恢复整个 sparse 模型的米制尺度，并以参考前相机的光学坐标系定义新世界坐标系。
2. 从米制模型读取前相机位姿，拼接 `scan/scan.json` 的雷达点云，默认使用 COLMAP 稀疏点联合优化雷达外参和测距偏置。
3. 调用 `generate_poses()` 计算左、中、右相机位姿，输出四相机的 JSON 和 CSV。

需要 Python 3.10+、`requirements.txt` 中的依赖，以及运行环境中的 COLMAP 命令行程序。导入项目模块不会执行 COLMAP；只有调用主流程或独立对齐程序时才检查该程序是否可用。

```powershell
python -m pip install -r requirements.txt
python main.py --input colmap/sparse --distance distance.xlsx --extrinsics extrinsics/rig_extrinsics.yaml --output outputs/pipeline
```

默认模型目录为 `colmap/sparse`。如果该目录下没有 `images.bin` 或 `images.txt`，程序会查找 `colmap/sparse/0` 中的模型。默认读取 `scan/scan.json`，可用 `--scan` 更换扫描文件。使用 `--no-sparse-alignment` 可保留固定外参拼接，使用 `--skip-laser` 可跳过整个雷达阶段。

COLMAP 未加入 PATH 时，通过 `--colmap-bin "C:\path\to\colmap.exe"` 指定程序路径。可以通过 `--reference-image front_1785227493507.jpg` 指定参考帧；不指定时，选择按图像名自然排序的第一个已注册前相机。参考帧必须属于 `--front-name-pattern` 和 `--front-camera-id` 筛选后的前相机集合。

参考帧相机中心变为 `(0, 0, 0)`，相机到世界、世界到相机变换均为单位矩阵；新世界轴为该帧光学 X 向右、Y 向下、Z 向前。这里的 Z 轴是参考相机光轴，不代表重力方向。世界坐标变换为 `X_new = s * (R_ref @ X_old + t_ref)`，同时作用于模型位姿和三维点。

**尺度只恢复一次。** 第一步已经将模型变为米制，雷达拼接直接使用该模型的位姿；三相机计算固定使用 `meters_per_colmap_unit=1.0`。原始尺度因子 `s` 单独保存在报告中，不会再次应用于雷达量程、雷达安装偏移或三相机基线。

默认输出结构：

```text
outputs/pipeline/
  sparse_metric/             # 已恢复尺度并对齐的完整 COLMAP 模型
    transform_sim3.txt       # COLMAP 使用的八项 Sim3 参数
    T_new_from_old.txt        # 新旧世界坐标之间的 4x4 相似变换矩阵
    scale_report.json        # 尺度拟合及模型变换验证报告
  laser/
    laser.ply                # 拼接的雷达点云，与 sparse_metric 共用米制世界坐标系
    laser_poses.json         # 实际使用的扫描记录、插值锚点及雷达双向位姿
    laser_report.json        # 匹配、过滤、点数、外参与坐标范围报告
  poses/
    poses.json               # 四相机位姿，含参考坐标系、单位、标定与对齐元数据
    poses.csv                # 每帧 front/left/mid/right 各一行，length_unit=m
  pipeline_report.json       # 完整流程的输入、输出、参考帧、尺度和统计信息
```

重复运行时，显式传入 `--overwrite` 才会替换已有主流程结果。输入 sparse 模型、距离文件、扫描文件和外参文件必须放在输出目录之外。完整模型在临时目录完成转换和验证后才发布到 `sparse_metric`。

尺度拟合延用原程序的累计相机路径弦长最小二乘方法；输入位姿的离群点、采样稀疏和距离数据误差都会影响拟合。原始 sparse 保留全部选中帧；雷达阶段单独检测并排除插值锚点中的离群位姿。四相机导出默认保留全部选中帧，可通过 `--sync-pose-outlier-filter` 同步剔除雷达检测到的异常相机帧。可检查 `scale_report.json` 的拟合误差和 `laser_report.json` 的排除记录。

COLMAP 的相似变换文件采用 `scale qw qx qy qz tx ty tz` 八项格式，见 [COLMAP Sim3 文件实现](https://github.com/colmap/colmap/blob/main/src/colmap/geometry/sim3.cc)。

## 代码结构

```text
main.py                   # 主流程命令入口
annotate.py               # 图像标注界面
mesh_annotation/          # 网格标注及激光点导出
map_defects.py            # 单图手动标注映射，按文件名选择相机
map_side_defects.py       # 左右相机批量映射，map_left_defects.py 保留旧命令
project_defects.py        # 投影到带手动标注的侧相机图像
project_front_defects.py  # 投影到前相机原图或去畸变图
src/
  cli.py                    # 各命令共用选项和侧相机路径规则
  pipeline.py               # 主流程配置与编排
  calibration.py            # 侧相机内参、相机组外参和激光外参
  colmap_io.py              # COLMAP 位姿、针孔内参和稀疏点读取
  distance_io.py            # 里程表、时间戳及图像记录匹配
  scale_estimation.py       # 累计轨迹尺度拟合及可选诊断
  transformZ.py             # 参考相机对齐、COLMAP 调用与验证
  geometry.py               # 四元数、旋转矩阵、相机中心及位姿求逆
  laser_ply.py              # 扫描读取、位姿插值与拼接
  sparse_laser_alignment.py # 稀疏点到平面联合优化
  pointcloud.py             # 点云过滤、PLY 读写与命中点导出
  generate_poses.py         # 位姿计算与 JSON/CSV 导出
  visualize_poses.py        # 轨迹图与统计导出
  annotations.py            # 手工标注读写和距离标注读取
  side_camera.py            # 左右相机的时间匹配和镜像投影
  projection.py             # 前相机投影、深度检查和手工多边形匹配
  defect_overlays.py        # 距离标注轮廓、像素掩膜和叠加绘制
  file_io.py                # JSON 读写和结果目录发布
```

主流程使用 `fit_path_scale` 进行全帧累计轨迹拟合。独立诊断接口 `src.scale_estimation.estimate_metric_scale` 可通过 `ScaleFitOptions` 调整异常步长和拟合残差阈值。诊断结果不会自动改变拼接或位姿导出。

在项目根目录运行 `python -m unittest discover -s tests` 可执行回归测试。

### Python 调用接口

```python
from pathlib import Path
from src.pipeline import PipelineConfig, run_pipeline

result = run_pipeline(PipelineConfig(
    input_model=Path("colmap/sparse"),
    distance_file=Path("distance.xlsx"),
    extrinsics_file=Path("extrinsics/rig_extrinsics.yaml"),
    output_dir=Path("outputs/pipeline"),
    reference_image="front_1785227493507.jpg",
    colmap_bin="colmap",
))
print(result.poses_csv)
```

## 雷达点云拼接

项目内的 `src/laser_ply.py` 根据提供的同名脚本集成，保留里程插值、旋转 SLERP、MAD 位姿异常检测、强度灰度颜色和激光极坐标转换。读取模型使用项目已有的 BIN/TXT 解析器；不需要安装 `pycolmap` 或 `pandas`，新增依赖为 `scipy`。

`main.py` 和 `src/laser_ply.py` 默认启用 `--sparse-alignment`。初始拼接后、滤波前，程序从米制模型的 `points3D.bin` 或 `points3D.txt` 读取稀疏点，按点到平面的距离联合优化雷达外参和统一测距偏置。相机位姿和模型尺度保持不变。优化结果仍写入原定的 `laser.ply` 和 `laser_poses.json`，`laser_report.json` 中的 `sparse_alignment` 记录修正参数及优化前后的距离统计。

缺少稀疏点或有效约束不足时，程序会报错。两个命令均可添加 `--no-sparse-alignment` 关闭优化。Python 接口对应 `PipelineConfig(sparse_alignment=False)` 和 `LaserConfig(..., sparse_alignment=False)`。

扫描文件采用 JSON Lines：每行一个包含 `timestamp`、`distance`、`angle_min`、`angle_increment`、`ranges` 等字段的扫描记录；`intensities` 可选。距离与量程单位均为米，角度单位为弧度。空值、非有限量程及超出配置范围或雷达自身量程限制的点会被过滤。

图像与距离记录按 `name` 匹配，支持唯一的文件名匹配，不以 Excel 行号或 COLMAP 图像 ID 作为对应关系。Excel 有 `time` / `timestamp` 列时读取其时间；否则从 `front_1785227493507.jpg` 这类文件名中提取采集时间。支持秒、毫秒、微秒和纳秒 Unix 时间戳；相机与扫描时间必须使用同一时钟基准。

默认使用相邻前相机时间窗口前后各 20 秒的扫描记录，在两帧累计里程范围内，按 0.01 米网格选择最近的扫描。相机中心按选中扫描的实际里程线性插值，旋转使用 SLERP。重复里程保留最后一次记录，同一条扫描最多拼接一次，不将相同测量重复复制到多个网格位置；不对相机里程范围外的扫描做外推。`--laser-distance-step 0` 可处理每个窗口内所有唯一里程的扫描。

位姿异常检测沿用原脚本的 0.15 米位置残差下限、2° 旋转残差下限、6 倍 MAD 系数及最多 5 轮局部峰值剔除。默认仅从雷达插值中排除这些帧，报告会保存图像名和残差。`--keep-laser-pose-outliers` 可关闭该检测。该步骤不能消除已受离群位姿影响的尺度拟合误差。

开启相机位姿同步过滤：

```powershell
python main.py --sync-pose-outlier-filter --overwrite
```

该开关默认为关闭。开启时，左中右相机位姿生成复用雷达阶段检测出的异常图像名，不重复检测；`poses.json` 和 `poses.csv` 同步移除这些图像对应的整组 `front/left/mid/right` 位姿，保持四相机帧集合一致，并更新导出帧数和位姿数量。原始和米制 sparse 模型、世界坐标系及尺度保持不变。没有检测到异常时保留所有帧。

这里只同步 `excluded_pose_outliers` 中的异常相机帧，不将 `unselected_scan_count` 对应的未选扫描当作异常位姿，也不额外同步因重复或回退里程跳过的相机记录。开启该参数时，需要执行雷达阶段并启用位姿异常检测，因此不能与 `--skip-laser` 或 `--keep-laser-pose-outliers` 同时使用。Python 接口对应 `PipelineConfig(sync_pose_outlier_filter=True)`。

导出元数据记录 `source_frame_count`、`excluded_frame_count`、`excluded_image_names`；`pipeline_report.json` 中的 `pose_outlier_filter` 记录开关状态和实际剔除结果。通用 `generate_poses()` 接口也支持 `exclude_image_names` 参数，用于按源图像名排除整组相机位姿。

扫描按 `[r*sin(angle), 0, -r*cos(angle)]` 转为雷达局部坐标。默认安装外参根据 456 数据中验证的方向，将正扫描角映射到前相机左侧，并保留雷达在前相机坐标中的安装偏移 `[-36, 32.258, -442.5] mm`。如需指定安装外参，可使用 OpenCV YAML。下面的矩阵与当前默认值相同。

```yaml
%YAML:1.0
---
translation_unit: m
H_front_from_laser: !!opencv-matrix
   rows: 4
   cols: 4
   dt: d
   data: [ -1., 0., 0., -0.036,
           0., 0., -1., 0.032258,
           0., -1., 0., -0.4425,
           0., 0., 0., 1. ]
```

通过 `--laser-extrinsics extrinsics/laser_extrinsics.yaml` 指定。矩阵定义为 `X_front = H_front_from_laser @ X_laser`，平移单位为米，前相机坐标必须与本次 `--front-frame work/capture` 使用的光学坐标一致。外参来源和矩阵会写入拼接报告。

已有米制模型时可以独立执行雷达阶段，不调用 COLMAP：

```powershell
python src/laser_ply.py --model outputs/pipeline/sparse_metric --distance distance.xlsx --scan scan/scan.json --output outputs/pipeline/laser
```

独立接口为 `stitch_laser_scans(LaserConfig(...))`，调用者应传入已经米制对齐的模型。体素、SOR、ROR 过滤与原脚本的实际执行逻辑一致，默认关闭；可通过 `LaserConfig` 的 `voxel_size_m`、`sor_neighbors`、`ror_radius_m` 等参数开启。输出是强度灰度 RGB 的 ASCII PLY，不包含彩色图像投影，也不对单次扫描内各激光束的采样时间做运动补偿。

## 独立运行位姿生成

需要 Python 3.10 或以上版本：

```powershell
python -m pip install -r requirements.txt
python src/generate_poses.py
```

默认读取 `images.bin`，没有二进制文件时读取 `images.txt`；默认只选择文件名匹配 `front_*` 的已注册图像，并按图像名排序。输入、输出默认路径相对于项目目录，可从其他工作目录运行脚本。

可指定路径及筛选条件：

```powershell
python src/generate_poses.py --model colmap/sparse --extrinsics extrinsics/rig_extrinsics.yaml --output outputs --front-camera-id 1
```

如果前相机图像没有 `front_` 前缀，设置 `--front-name-pattern "*"`，并按需结合 `--front-camera-id` 筛选。`--model` 应指向直接包含 `images.bin` 或 `images.txt` 的目录，例如其他项目中的 `sparse/0`。

## 尺度与精度

直接对未定标模型独立运行 `generate_poses.py` 时，已知以米为单位的相机间外参不能单独确定绝对尺度。省略尺度参数会暂时假设 `1 COLMAP 单位 = 1 米`，在终端警告，并记录 `scale_status = assumed`。这些位置仅为暂定结果；旋转不受尺度参数影响。主程序 `main.py` 先完成定标，不会使用这个暂定模式。

得到尺度后，重新运行。例如，测量场景中两点的真实距离为 `2 m`，在 COLMAP 重建中距离为 `5`，则 `s = 2 / 5 = 0.4 m/COLMAP 单位`：

```powershell
python src/generate_poses.py --meters-per-colmap-unit 0.4
```

输出始终保留原 COLMAP 世界坐标系和单位，标定平移除以 `s` 后再参与计算，因此能够与原始点云对齐。若还需要米制世界坐标，将输出的平移、相机中心及对应点云坐标统一乘以 `s`。`scale_status = provided` 表示尺度由调用者提供，并不表示代码验证了定标准确性。

上述说明适用于直接输入未定标模型的独立模式。对已经米制对齐的模型，可运行 `python src/generate_poses.py --model outputs/pipeline/sparse_metric --metric-model`，此时输出单位为米，并且不再次缩放模型。

此外，当前 YAML 声明了 `extrinsics_approximate: 1`：前相机工作姿态由绕光心俯仰的假设得到，旋转轴和光心位移未经测量。结果会保留该精度说明。

## 坐标系与计算公式

采用 [COLMAP 官方位姿约定](https://colmap.github.io/format.html#images-txt)：四元数顺序为 `(qw, qx, qy, qz)`，位姿为世界到相机的变换；相机光学坐标轴为 X 向右、Y 向下、Z 向前。所有矩阵对列向量左乘。

令前相机的 COLMAP 位姿为 `H_front_from_world = [R_f, t_f]`，YAML 外参为 `H_camera_from_front = [R_cf, t_cf_m]`，尺度为 `s`：

```text
R_camera_from_world = R_cf @ R_f
t_camera_from_world = R_cf @ t_f + t_cf_m / s
H_world_from_camera = inverse(H_camera_from_world)
camera_center_world = -R_camera_from_world.T @ t_camera_from_world
```

当前 YAML 的 `H_left_from_front`、`H_mid_from_front`、`H_right_from_front` **已经包含**从 `front_capture` 到 `front_work` 的 90° 姿态转换，默认 `--front-frame work` 直接使用这三个矩阵，不能再重复加 90°。

若 COLMAP 使用的是标定时朝向的 `front_capture` 图像，应明确指定：

```powershell
python src/generate_poses.py --front-frame capture
```

此时相机间变换为 `H_camera_from_front_work @ H_front_work_from_front_capture`。该参数只选择 COLMAP 前相机位姿对应的光学坐标系，不会改动输入位姿或点云。

## 输出

- `outputs/poses.json`：每帧的源图像名称、源图像 ID、源相机 ID，以及 `front`、`left`、`mid`、`right` 的四元数、平移、相机中心、世界到相机和相机到世界的 4×4 矩阵；元数据记录尺度假设、前相机姿态选择及标定精度。
- `outputs/poses.csv`：每帧前、左、中、右各一行。`qw...qz` 和 `tx...tz` 表示世界到相机变换，`cx...cz` 表示世界坐标中的相机中心；同时记录尺度和姿态选择。

当前数据含 117 帧前相机位姿，因此计算 351 条左中右位姿，加上原始前相机位姿后 CSV 共 468 行数据。每组三相机位姿对应同一前相机曝光时刻，前提是刚性安装和图像同步；脚本不进行时间插值或侧相机图像匹配。输出是位姿文件，不包含侧相机内参或特征观测，不能作为完整的 COLMAP 稀疏模型直接导入。

## 四相机轨迹可视化

```powershell
python src/generate_poses.py
python src/visualize_poses.py
```

本机也可以直接使用现有环境：

```powershell
& 'D:\Software\miniconda\envs\lidar\python.exe' src/visualize_poses.py
```

可视化仅从 CSV 读取四相机位姿，不依赖 JSON、外参文件或 COLMAP 模型。旧版 CSV 只有左中右相机，需先运行新版 `generate_poses.py` 补齐前相机；若已有真实尺度，请保留生成时使用的 `--meters-per-colmap-unit` 参数。

生成以下文件：

- `outputs/camera_trajectories.html`：可离线打开的交互式三维图。拖动旋转、滚轮缩放、点击图例切换相机；帧滑块同步查看该帧四相机的位置和光轴 +Z 方向。空心圆表示起点，空心菱形表示终点。HTML 内嵌 Plotly，无需服务器或联网。
- `outputs/camera_trajectories.png`：三维轨迹和 XY、XZ、YZ 三个平面投影。圆点为起点，X 为终点，箭头为初始光轴朝向。三维坐标轴保持真实长度比例；二维投影采用独立坐标轴比例，以便观察较小方向上的偏移。
- `outputs/trajectory_summary.csv`：每个相机的帧数、相邻采样点累计路程、起终点直线距离及起终点坐标；长度单位为 COLMAP 单位。累计路程取决于采样密度及位姿噪声，不代表经过平滑或补帧的真实行驶里程。

轨迹使用相机中心 `cx, cy, cz`，不能用世界到相机的平移 `tx, ty, tz` 直接绘制。相机朝向由世界到相机旋转的转置计算。帧按图像名称中的数字自然排序，不按无时序含义的 COLMAP 图像 ID 排序。图中 X、Y、Z 为原始 COLMAP 世界轴，并未假设某个轴对应重力方向。

可指定输入、输出和光轴显示长度：

```powershell
python src/visualize_poses.py --csv outputs/poses.csv --output outputs --arrow-length 0.3 --dpi 200
```

可视化主流程的米制结果：

```powershell
python src/visualize_poses.py --csv outputs/pipeline/poses/poses.csv --output outputs/pipeline/plots
```

可视化程序读取 `length_unit` 标注坐标和路程单位；米制结果使用 `m`，旧版无该列的 CSV 仍按 COLMAP 单位显示。

尺度尚未定标时，图标题会明确标出位置为暂定值，不将坐标直接标为米。绘图与交互导出采用 [Matplotlib](https://matplotlib.org/stable/) 和 [Plotly 的自包含 HTML 导出](https://plotly.com/python/interactive-html-export/)。

## transformZ 距离文件输入

`src/transformZ.py` 的 `--distance` 参数接受 TXT 或 Excel（`.xlsx`、`.xls`、`.xlsm`、`.excel`）。Excel 默认读取第一个工作表，支持当前 `distance.xlsx` 的 `name / distance / time` 列：按列名提取 `name` 和 `distance`，忽略 `time`。也支持无表头的“距离、图像名”或“图像名、距离”两列数据。距离单位为米。

Excel 会先转换为同目录的同名 TXT，例如 `distance.xlsx` → `distance.txt`，每行格式为 `距离 图像名`，然后继续原有尺度计算。转换时校验缺失值、非有限数、负距离和重复图像名；公式单元格使用 Excel 保存的计算结果，需先在 Excel 中计算并保存。若已有 TXT 内容不同，会另存为 `distance.converted.txt` 等名称；内容相同则直接复用。

例如，在原有运行命令中改为 `--distance distance.xlsx` 即可，不需要手动转换。Excel 读取依赖 `openpyxl`（现代 Excel 格式）或 `xlrd`（旧版 XLS），已加入 `requirements.txt`。

## 验证

```powershell
python -m unittest discover -s tests -v
```
