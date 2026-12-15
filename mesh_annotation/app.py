"""Tk application for annotation, inspection, editing and export."""

import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from .mapping import Region
from .storage import export, restore
from .viewer import Viewer


class Application:
    def __init__(self, root, data, output, matches):
        self.root = root
        self.output = output
        self.data = data
        self.changed = False
        root.title("Mesh 标注与激光点云映射  ·  " + data.sources["mesh"]["name"])
        root.geometry(f"{min(1440, root.winfo_screenwidth()-60)}x{min(850, root.winfo_screenheight()-100)}")
        root.minsize(960, 560)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.viewer = Viewer(root, data, self.add)
        self.label = tk.StringVar(value="区域")
        self.tolerance = tk.StringVar(value="8")
        self.status = tk.StringVar()
        self._toolbar()
        self.viewer.pack(expand=True, fill="both", padx=8)
        self._footer()
        root.bind("<Escape>", self.viewer.cancel)
        root.bind("<Return>", self.viewer.finish)
        root.bind("<Control-s>", lambda event: self.save())
        root.bind("<Control-z>", lambda event: self.undo())
        self.viewer.matches = matches
        self.refresh()
        if matches:
            self.jump()

    @property
    def matches(self):
        return self.viewer.matches

    def _toolbar(self):
        bar = ttk.Frame(self.root, padding=(10, 10, 10, 4))
        bar.pack(fill="x")
        for name in ("浏览", "矩形", "多边形"):
            ttk.Radiobutton(bar, text=name, variable=self.viewer.mode, value=name,
                            command=self.viewer.cancel).pack(side="left", padx=5)
        ttk.Label(bar, text="名称").pack(side="left", padx=(14, 4))
        ttk.Entry(bar, textvariable=self.label, width=16).pack(side="left")
        ttk.Label(bar, text="容差 (cm)").pack(side="left", padx=(12, 4))
        ttk.Entry(bar, textvariable=self.tolerance, width=6).pack(side="left")
        ttk.Button(bar, text="导出结果", command=self.save).pack(side="right", padx=3)
        ttk.Button(bar, text="载入标注", command=self.open).pack(side="right", padx=3)
        ttk.Button(bar, text="撤销新增", command=self.undo).pack(side="right", padx=3)
        ttk.Label(self.root, text="浏览时左键转动视角，中键平移，滚轮缩放。矩形按住左键拖动，多边形逐点单击，右键或回车完成，Esc 取消。",
                  padding=(14, 4)).pack(anchor="w")

    def _footer(self):
        bar = ttk.Frame(self.root, padding=(12, 4))
        bar.pack(fill="x")
        ttk.Label(bar, text="已标注").pack(side="left")
        self.regions = ttk.Combobox(bar, state="readonly", width=38)
        self.regions.pack(side="left", padx=6)
        self.regions.bind("<<ComboboxSelected>>", self.jump)
        ttk.Button(bar, text="回到视角", command=self.jump).pack(side="left")
        ttk.Button(bar, text="应用名称和容差", command=self.update).pack(side="left", padx=4)
        ttk.Button(bar, text="删除选中", command=self.remove).pack(side="left")
        self.summary = ttk.Label(bar)
        self.summary.pack(side="right")
        ttk.Label(self.root, textvariable=self.status, padding=(12, 8),
                  foreground="#13576c").pack(anchor="w")

    def refresh(self, index=-1):
        self.regions["values"] = [f"{i+1}. {m.region.label}   ·   {len(m.indices):,} 点"
                                  for i, m in enumerate(self.matches)]
        count = self.data.mapper.mask(self.matches).sum()
        self.summary.configure(text=f"合计 {count:,} / {len(self.data.points):,} 点")
        if self.matches:
            self.regions.current(index % len(self.matches))
            match = self.matches[self.regions.current()]
            if not match.visible_count:
                self.status.set("该区域没有可见的雷达对应点，请检查覆盖范围或视角。")
            elif not len(match.indices):
                self.status.set(f"可见候选 {match.visible_count:,} 点，均超出容差。请检查配准或修改选中区域的容差。")
            else:
                self.status.set(f"本区域命中 {len(match.indices):,} 点，容差 {match.region.tolerance_m*100:g} cm。"
                                "右侧显示当前视野内全部标注的高亮点。")
        else:
            self.regions.set("")
            self.status.set("拖动截面滑块定位，选择矩形或多边形后在左侧绘制。")
        self.viewer.schedule()

    def _match(self, view, polygon):
        try:
            tolerance = float(self.tolerance.get()) / 100
        except ValueError:
            raise ValueError("容差应为正数，单位为厘米。") from None
        region = Region(self.label.get().strip(), view, polygon, tolerance)
        return self.data.mapper.match(region)

    def add(self, view, polygon):
        try:
            self.matches.append(self._match(view, polygon))
        except ValueError as exc:
            messagebox.showwarning("标注无效", str(exc))
            return
        self.changed = True
        self.refresh()

    def update(self):
        i = self.regions.current()
        if i >= 0:
            region = self.matches[i].region
            try:
                self.matches[i] = self._match(region.view, region.polygon)
            except ValueError as exc:
                messagebox.showwarning("修改无效", str(exc))
                return
            self.changed = True
            self.refresh(i)

    def jump(self, event=None):
        i = self.regions.current()
        if i >= 0:
            region = self.matches[i].region
            self.label.set(region.label)
            self.tolerance.set(f"{region.tolerance_m*100:g}")
            self.viewer.set_view(region.view)
            self.refresh(i)

    def remove(self):
        i = self.regions.current()
        if i >= 0:
            self.matches.pop(i)
            self.changed = True
            self.refresh()
            self.jump()

    def undo(self):
        self.viewer.cancel()
        if self.matches:
            self.regions.current(len(self.matches) - 1)
            self.remove()

    def save(self):
        if not self.matches:
            self.status.set("请先绘制区域。")
            return
        self.status.set("正在导出，请稍候…")
        self.root.update_idletasks()
        try:
            target = export(self.output, self.data, self.matches)
        except (OSError, ValueError) as exc:
            messagebox.showerror("导出失败", str(exc))
            self.status.set("导出失败，当前标注仍保留。")
            return
        self.changed = False
        self.status.set(f"已保存至 {target}")
        description = "已保存标注、映射及高亮点云。" if any(len(m.indices) for m in self.matches) else "没有命中点，仅保存标注和映射报告。"
        messagebox.showinfo("导出完成", f"{description}\n{target}")

    def _discard(self):
        return not self.changed or messagebox.askyesno("尚未导出", "放弃尚未导出的修改？")

    def open(self):
        path = filedialog.askopenfilename(title="选择 annotations.json",
                                          filetypes=[("标注 JSON", "*.json")])
        if path and self._discard():
            try:
                self.viewer.matches = restore(Path(path), self.data)
            except (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError) as exc:
                messagebox.showerror("无法载入", str(exc))
                return
            self.changed = False
            self.viewer.cancel()
            self.refresh()
            self.jump()

    def close(self):
        if self._discard():
            self.root.destroy()
