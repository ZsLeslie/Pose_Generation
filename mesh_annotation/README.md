# Mesh 区域标注与雷达点云高亮

在左侧 GLB 纹理视图圈选表面，右侧同步显示真实激光点。程序使用输入文件的原始坐标，不会执行配准、缩放或里程平移。运行期间需要保留项目根目录中的 `map_defects.py` 和 `src/`，用于读写项目现有的 ASCII PLY。

## 启动

Windows 下双击本目录的 `start.cmd`。脚本优先使用本机的 `D:\Software\miniconda\envs\lidar\python.exe`，找不到时使用 PATH 中的 Python。

也可以在项目根目录运行以下命令。已有依赖的环境可跳过安装步骤。建议使用带 Tkinter 的 Python 3.10。

```powershell
python -m pip install -r mesh_annotation/requirements.txt
python -m mesh_annotation
```

默认加载 `mesh/task_456_optimized.glb` 和 `outputs/456/pipeline/laser/laser.ply`。首次打开需等待纹理解码及约 104 万个点的最近表面查询完成。可在启动时指定文件和结果父目录。

```powershell
python -m mesh_annotation --mesh mesh/task_456_optimized.glb --laser outputs/456/pipeline/laser/laser.ply --output outputs/456/mesh_annotations
```

## 操作

1. 拖动下方截面滑块，或在其右侧输入 Z 坐标并按回车。可先输入 `20`，选择“看 +X”。Z 表示当前视点的世界坐标，单位为米，与采集时的绝对里程有区别。
2. 在浏览模式下按住左键转动视角，按住中键平移，滚轮调节视场角。两个视图同步。移出模型内部后可点“截面居中”恢复。
3. 填写名称和容差。切换到“矩形”后在左图按住左键拖动。选择“多边形”后依次单击顶点，用右键或回车闭合。按 Esc 取消草稿。改变视角或窗口尺寸会取消未完成的草稿。
4. 左侧用黄色显示当前视角绘制的区域，右侧红点汇总所有标注在当前视野中的命中点。切换观察方向后，可通过底部下拉列表回到某条标注的原视角。改变名称或容差后，点“应用名称和容差”重新计算选中区域。
5. 用“删除选中”移除指定区域，或用 Ctrl+Z 撤销最后一次新增。点击“导出结果”或按 Ctrl+S 保存。关闭前请先导出需要保留的标注。

## 结果与复现

每次在 `outputs/456/mesh_annotations/run_日期_时间_微秒/` 下新建一组文件。指定 `--output` 后，时间目录建在指定目录内。

| 文件 | 内容 |
| --- | --- |
| `annotations.json` | 数据文件校验值、各区域名称、视点、朝向、视场角、单位深度平面上的边界及容差 |
| `mapping.json` | 各区域的可见候选数、命中数、距离中位数、原始 PLY 从 0 开始的点索引，以及去重后的总数 |
| `laser_marked.ply` | 原始点序和坐标，命中点设为红色，其他点保留原颜色 |
| `defect_laser.ply` | 所有命中点的去重集合，按原始点序排列 |

全部区域都未命中时只生成两个 JSON。界面预览会增强灰度和点大小，导出保留原始未命中点的 RGB。点云可用 CloudCompare 打开。

点“载入标注”选择 `annotations.json` 可继续编辑。也可以按以下方式打开最近一次默认导出的标注。加上 `--export-only` 可在无界面模式重新计算并导出。

```powershell
$run = Get-ChildItem outputs/456/mesh_annotations -Directory -Filter 'run_*' | Sort-Object Name -Descending | Select-Object -First 1
python -m mesh_annotation --annotations "$($run.FullName)/annotations.json"
```

恢复时会比较两个输入文件的 SHA-256，防止替换模型或打乱点序后复用错误的标注。

## 匹配方式与适用范围

- 每个雷达点首先找到网格上的最近表面点。将这个表面点投影到绘制时的视角，判断是否落入多边形，再向它发射射线。若首次交点与目标表面点相距超过 1 毫米，视为被遮挡。最后对雷达点到表面的距离应用用户容差。
- 初始容差为 8 厘米，适用于试看的经验值。该值不代表配准精度。容差过小可能漏点，过大可能选入附近其他表面。沿表面的错位不能靠放宽容差校正。右侧展示实际雷达点，轮廓与左侧可能略有偏移。
- 该版本按可见投影选取区域。网格孔洞后方若有可见表面，也可能被选入。建议在遮挡边缘放大后分次标注。456 数据中雷达点的 Z 最大约为 36.46 米，模型远端可能没有对应测量。
- 支持本任务使用的 OpenMVS 单节点、无节点变换、单材质 GLB，允许多个带索引的三角形图元，使用浮点 POSITION、TEXCOORD_0 及内嵌纹理。雷达输入需为项目生成的 ASCII XYZ/RGB PLY，且与模型同属米制坐标系。截面导航按沿 Z 轴延伸的模型设计。

## 代码结构

| 模块 | 职责 |
| --- | --- |
| `__main__.py`、`app.py` | 启动参数、标注管理和导出操作 |
| `viewer.py`、`camera.py` | 双视图交互、相机坐标与投影 |
| `glb.py`、`render.py` | 读取模型与纹理，绘制网格及点云 |
| `mapping.py` | 最近表面查询、遮挡判断、区域匹配和去重 |
| `storage.py` | 数据加载、标注恢复和文件导出 |
