"""Local defect annotation for front-camera images. Run with python annotate.py."""

from __future__ import annotations

import json
import math
import os
import shutil
import tempfile
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog

from PIL import Image, ImageDraw, ImageFont, ImageTk

from src.annotations import FORMAT, Region, read_annotation, valid_polygon

INK = "#182c40"
BLUE = "#1264cf"
PAPER = "#f4f7fb"
FONT = "Microsoft YaHei UI"
OUTLINE = "#29f2c2"


def sidecar(image_path):
    return image_path.with_name(image_path.name + ".defects.json")


def draw_annotations(image, regions):
    preview = image.copy()
    draw = ImageDraw.Draw(preview)
    size = max(14, round(min(image.size) / 45))
    width = max(2, round(size / 8))
    for name in ("msyhbd.ttc", "NotoSansCJK-Regular.ttc", "DejaVuSans.ttf"):
        try:
            font = ImageFont.truetype(name, size)
            break
        except OSError:
            continue
    else:
        font = ImageFont.load_default()

    for number, region in enumerate(regions, 1):
        boundary = region.points + region.points[:1]
        draw.line(boundary, fill=INK, width=width + 2, joint="curve")
        draw.line(boundary, fill=OUTLINE, width=width, joint="curve")
        text = f"{number}  {region.label}"
        x, y = min(region.points, key=lambda point: point[1])
        stroke = max(1, width // 2)
        left, top, right, bottom = draw.textbbox((0, 0), text, font=font, stroke_width=stroke)
        x = max(-left, min(x, image.width - right))
        y = max(-top, y - bottom - width - 2)
        draw.text((x, y), text, font=font, fill=OUTLINE, stroke_width=stroke, stroke_fill=INK)
    return preview


def save_regions(path, image_path, size, regions):
    try:
        image_ref = os.path.relpath(image_path, path.parent)
    except ValueError:  # Windows paths on different drives
        image_ref = str(image_path)
    data = {
        "format": FORMAT,
        "imagePath": image_ref,
        "imageWidth": size[0],
        "imageHeight": size[1],
        "shapes": [
            {"label": region.label, "shape_type": "polygon", "points": region.points}
            for region in regions
        ],
    }
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
    try:
        temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def save_document(path, image_path, image, regions):
    preview_path = path.with_suffix(".annotated.png")
    if preview_path.resolve() == image_path.resolve():
        raise ValueError("标注预览图与原图重名，请另存为其他名称。")
    with tempfile.TemporaryDirectory(dir=path.parent) as directory:
        staged = Path(directory) / "preview.png"
        previous = Path(directory) / "previous.png"
        draw_annotations(image, regions).save(staged)
        if preview_path.exists():
            shutil.copyfile(preview_path, previous)
        staged.replace(preview_path)
        try:
            save_regions(path, image_path, image.size, regions)
        except (OSError, ValueError, TypeError):
            # Keep the previous preview paired with its JSON if either write fails.
            if previous.exists():
                previous.replace(preview_path)
            else:
                preview_path.unlink(missing_ok=True)
            raise
    return preview_path


def load_document(path):
    annotation = path if path.suffix.lower() == ".json" else sidecar(path)
    image_path = path
    size = None
    regions = []
    if annotation == path or annotation.exists():
        reference, size, regions = read_annotation(annotation)
        if annotation == path:
            image_path = (annotation.parent / reference).resolve()
        elif reference.name != image_path.name:
            raise ValueError("标注记录的图片名称与当前图片不一致。")
    with Image.open(image_path) as source:
        # Keep the source pixel grid aligned with the reconstruction.
        image = source.convert("RGB")
    if size is not None and size != image.size:
        raise ValueError("标注记录的图片尺寸与当前图片不一致。")
    return image_path, image, annotation, regions


class Annotator:
    def __init__(self, root):
        self.root = root
        root.title("缺陷标注")
        root.geometry("1180x740")
        root.minsize(850, 550)
        root.configure(bg=PAPER)
        root.option_add("*Font", (FONT, 10))
        self.image = None
        self.regions = []
        self.saved = []
        self.history = []
        self.selected = None
        self.draft = []
        self.drag = None
        self.pan = None
        self.mode = "polygon"
        self.scale = 1.0
        self.ox = self.oy = 0
        self.fitted = True
        self.tools = {}
        self.status = tk.StringVar(value="打开一张原始照片开始标注")
        self.zoom_text = tk.StringVar()
        self.count = tk.StringVar(value="缺陷区域  ·  0")
        self._build_ui()
        self.set_mode("polygon")
        root.protocol("WM_DELETE_WINDOW", self.close)
        for key, action in {
            "<Control-o>": self.open_file, "<Control-s>": self.save, "<Control-z>": self.undo,
            "<Escape>": self.cancel, "<Return>": self.finish, "<Delete>": self.delete,
            "<F2>": self.rename, "<BackSpace>": self.remove_point,
        }.items():
            root.bind(key, lambda event, fn=action: fn())

    def _build_ui(self):
        header = tk.Frame(self.root, bg="white", padx=14, pady=10)
        header.pack(fill="x")
        tk.Label(header, text="缺陷标注", font=(FONT, 15, "bold"), fg=INK,
                 bg="white").pack(side="left", padx=(2, 22))
        self.button(header, "打开图片 / 标注", self.open_file).pack(side="left")
        self.button(header, "保存标注", self.save, primary=True).pack(side="right", padx=(8, 0))
        self.button(header, "另存为", lambda: self.save(True)).pack(side="right")
        self.filename = tk.Label(header, bg="white", fg="#50647a", anchor="w")
        self.filename.pack(side="left", fill="x", expand=True, padx=16)

        bar = tk.Frame(self.root, bg=PAPER, padx=12, pady=8)
        bar.pack(fill="x")
        for mode, title in (("polygon", "多边形"), ("rectangle", "矩形"), ("edit", "编辑顶点"), ("pan", "平移")):
            btn = self.button(bar, title, lambda m=mode: self.set_mode(m))
            btn.pack(side="left", padx=2)
            self.tools[mode] = btn
        self.button(bar, "撤销", self.undo).pack(side="left", padx=(14, 4))
        self.button(bar, "完成区域", self.finish).pack(side="left")
        self.button(bar, "适应窗口", self.fit).pack(side="right")
        tk.Label(bar, textvariable=self.zoom_text, fg=INK, bg=PAPER).pack(side="right", padx=12)
        tk.Label(self.root, textvariable=self.status, anchor="w", padx=16, pady=7,
                 bg=PAPER, fg=INK).pack(side="bottom", fill="x")
        panel = tk.Frame(self.root, width=240, bg="white", padx=12, pady=12)
        panel.pack(side="right", fill="y")
        panel.pack_propagate(False)
        tk.Label(panel, textvariable=self.count, font=(FONT, 11, "bold"), anchor="w",
                 bg="white", fg=INK).pack(fill="x", pady=(0, 10))
        tk.Label(panel, text="滚轮缩放，按住中键拖动\n右键撤回顶点，Esc 取消\nCtrl+Z 撤销，Ctrl+S 保存",
                 justify="left", anchor="w", bg="white", fg="#52677e").pack(side="bottom", fill="x", pady=8)
        controls = tk.Frame(panel, bg="white")
        controls.pack(side="bottom", fill="x", pady=6)
        self.button(controls, "改名", self.rename).pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.button(controls, "删除", self.delete).pack(side="left", fill="x", expand=True)
        self.listbox = tk.Listbox(panel, relief="flat", borderwidth=0, highlightthickness=0,
                                  bg="white", fg=INK, selectbackground="#dceaff", selectforeground=BLUE,
                                  activestyle="none", exportselection=False)
        self.listbox.pack(fill="both", expand=True)
        self.listbox.bind("<<ListboxSelect>>", self.select)
        self.listbox.bind("<Double-Button-1>", lambda e: self.rename())
        self.canvas = tk.Canvas(self.root, bg="#162230", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        for key, handler in {
            "<Configure>": self.resize, "<Button-1>": self.press, "<B1-Motion>": self.motion,
            "<Motion>": self.motion, "<ButtonRelease-1>": self.release, "<MouseWheel>": self.zoom,
            "<Button-2>": self.start_pan, "<B2-Motion>": self.move_pan,
            "<ButtonRelease-2>": self.stop_pan, "<Button-3>": lambda e: self.remove_point(),
        }.items():
            self.canvas.bind(key, handler)

    @staticmethod
    def button(parent, text, command, primary=False):
        return tk.Button(parent, text=text, command=command, relief="flat", bd=0, padx=12, pady=6,
                         bg=BLUE if primary else "#e8eef6", fg="white" if primary else INK,
                         cursor="hand2", activebackground="#cfdef4", activeforeground=INK)

    def confirm_leave(self):
        if self.draft or self.drag is not None:
            messagebox.showinfo("正在标注", "请先完成当前区域，或按 Esc 取消。", parent=self.root)
            return False
        if self.regions == self.saved:
            return True
        answer = messagebox.askyesnocancel("保存标注", "是否保存当前图片的修改？", parent=self.root)
        return answer is False or (answer is True and self.save())

    def close(self):
        if self.confirm_leave():
            self.root.destroy()

    def open_file(self):
        if not self.confirm_leave():
            return
        name = filedialog.askopenfilename(parent=self.root, title="选择原始照片或已保存的标注", filetypes=[
            ("图像与标注", "*.jpg *.jpeg *.png *.bmp *.tif *.tiff *.webp *.json"),
            ("所有文件", "*.*"),
        ])
        if not name:
            return
        try:
            document = load_document(Path(name))
        except (OSError, ValueError, KeyError, TypeError, Image.DecompressionBombError) as error:
            messagebox.showerror("打开失败", str(error), parent=self.root)
            return
        self.image_path, self.image, self.annotation, self.regions = document
        self.saved = self.regions.copy()
        self.history.clear()
        self.selected = None
        self.pan = None
        self.set_mode("polygon")
        self.fit()
        self.refresh()

    def save(self, save_as=False):
        if not self.image:
            return False
        if self.draft or self.drag is not None:
            self.status.set("请先完成当前区域，或按 Esc 取消后再保存。")
            return False
        path = self.annotation
        if save_as:
            name = filedialog.asksaveasfilename(parent=self.root, title="保存缺陷标注", defaultextension=".json",
                                               initialdir=path.parent, initialfile=path.name,
                                               filetypes=[("JSON 标注", "*.json")])
            if not name:
                return False
            path = Path(name)
        if path.suffix.lower() != ".json" or path.resolve() == self.image_path.resolve():
            messagebox.showerror("保存失败", "请选择以 .json 结尾的标注文件。", parent=self.root)
            return False
        try:
            preview_path = save_document(path, self.image_path, self.image, self.regions)
        except (OSError, ValueError) as error:
            messagebox.showerror("保存失败", str(error), parent=self.root)
            return False
        self.annotation = path
        self.saved = self.regions.copy()
        self.refresh()
        self.status.set(f"已保存 {len(self.regions)} 个区域和预览图    {path.name}    {preview_path.name}")
        return True

    def set_mode(self, mode):
        if self.draft or self.drag is not None:
            self.status.set("请先完成当前区域，或按 Esc 取消后再切换工具。")
            return
        self.mode = mode
        for key, btn in self.tools.items():
            btn.configure(bg=BLUE if key == mode else "#e8eef6", fg="white" if key == mode else INK)
        self.canvas.configure(cursor="fleur" if mode == "pan" else "crosshair")
        if self.image:
            self.status.set({
                "polygon": "逐点点击缺陷边缘，点击首点或按 Enter 闭合。",
                "rectangle": "按住左键从一个角拖到对角，松开后命名。",
                "edit": "从右侧列表选择缺陷，拖动顶点调整边界。",
                "pan": "按住左键拖动图片。",
            }[mode])
        self.overlay()

    def refresh(self):
        self.listbox.delete(0, "end")
        for i, region in enumerate(self.regions):
            self.listbox.insert("end", f" {i+1:02d}    {region.label}")
        if self.selected is not None:
            self.listbox.selection_set(self.selected)
            self.listbox.see(self.selected)
        self.count.set(f"缺陷区域  ·  {len(self.regions)}")
        dirty = "* " if self.saved != self.regions else ""
        self.filename.configure(text=f"{dirty}{self.image_path.name}    {self.image.width} × {self.image.height}")
        self.overlay()

    def select(self, event):
        selection = self.listbox.curselection()
        if not selection:
            return
        if self.draft or self.drag is not None:
            self.refresh()
            return
        self.selected = selection[0]
        self.set_mode("edit")

    def resize(self, event):
        if self.fitted:
            self.fit()
        else:
            self.render()

    def fit(self):
        if self.image:
            w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
            self.scale = min(w / self.image.width, h / self.image.height)
            self.ox = (w - self.image.width * self.scale) / 2
            self.oy = (h - self.image.height * self.scale) / 2
            self.fitted = True
        self.render()

    def zoom(self, event):
        if not self.image or not event.delta:
            return
        factor = 1.2 if event.delta > 0 else 1 / 1.2
        scale = min(32, max(0.01, self.scale * factor))
        self.ox = event.x - (event.x - self.ox) * scale / self.scale
        self.oy = event.y - (event.y - self.oy) * scale / self.scale
        self.scale = scale
        self.fitted = False
        self.render()

    def start_pan(self, event):
        self.pan = (event.x, event.y, self.ox, self.oy)

    def move_pan(self, event):
        if self.pan and self.image:
            x, y, ox, oy = self.pan
            self.ox, self.oy = ox + event.x - x, oy + event.y - y
            self.fitted = False
            self.render()

    def stop_pan(self, event):
        self.pan = None

    def render(self):
        c = self.canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if not self.image:
            c.create_text(w/2, h/2, text="打开图片，开始标注缺陷", font=(FONT, 15), fill="#cfdeed")
            return
        self.zoom_text.set(f"{self.scale:.0%}")
        # Render only the visible part even when zoomed into a large photo.
        left = max(0, math.floor(-self.ox / self.scale))
        top = max(0, math.floor(-self.oy / self.scale))
        right = min(self.image.width, math.ceil((w - self.ox) / self.scale))
        bottom = min(self.image.height, math.ceil((h - self.oy) / self.scale))
        if right > left and bottom > top:
            tile = self.image.crop((left, top, right, bottom))
            size = (max(1, round(tile.width*self.scale)), max(1, round(tile.height*self.scale)))
            method = Image.Resampling.NEAREST if self.scale >= 1 else Image.Resampling.BILINEAR
            self.photo = ImageTk.PhotoImage(tile.resize(size, method))
            c.create_image(self.ox + left*self.scale, self.oy + top*self.scale, image=self.photo, anchor="nw")
        self.overlay()

    def screen(self, point):
        x, y = point
        return self.ox + (x + 0.5)*self.scale, self.oy + (y + 0.5)*self.scale

    def pixel(self, event):
        x = math.floor((event.x - self.ox) / self.scale)
        y = math.floor((event.y - self.oy) / self.scale)
        if 0 <= x < self.image.width and 0 <= y < self.image.height:
            return x, y
        return None

    def overlay(self, preview=None):
        c = self.canvas
        c.delete("region")
        for i, region in enumerate(self.regions):
            color = "#ffdb54" if i == self.selected else OUTLINE
            vertices = [self.screen(pt) for pt in region.points]
            c.create_polygon(vertices, outline=color, width=2, fill="", tags="region")
            x, y = min(vertices, key=lambda p: p[1])
            c.create_text(x, max(12, y-13), text=f"{i+1}  {region.label}", fill=color,
                          font=(FONT, 10, "bold"), anchor="w", tags="region")
            if i == self.selected and self.mode == "edit":
                for x, y in vertices:
                    c.create_oval(x-4, y-4, x+4, y+4, fill=color, outline=INK, tags="region")
        if self.draft:
            vertices = [self.screen(pt) for pt in self.draft]
            if self.mode == "rectangle" and preview:
                c.create_rectangle(*vertices[0], *preview, outline="#ffdb54", width=2, tags="region")
            elif self.mode == "polygon":
                line = vertices + ([preview] if preview else [])
                if len(line) >= 2:
                    c.create_line(line, fill="#ffdb54", width=2, tags="region")
                for i, (x, y) in enumerate(vertices):
                    r = 5 if i == 0 else 3
                    c.create_oval(x-r, y-r, x+r, y+r, fill="#ffdb54", outline=INK, tags="region")

    def press(self, event):
        self.canvas.focus_set()
        if not self.image:
            return
        if self.mode == "pan":
            self.start_pan(event)
            return
        mouse = (event.x, event.y)
        if self.mode == "edit":
            if self.selected is not None:
                region = self.regions[self.selected]
                distances = [math.dist(mouse, self.screen(p)) for p in region.points]
                if min(distances) <= 9:
                    self.drag = (distances.index(min(distances)), region)
            return
        if len(self.draft) >= 3 and math.dist(mouse, self.screen(self.draft[0])) <= 8:
            self.finish()
            return
        point = self.pixel(event)
        if point is not None and point not in self.draft:
            self.draft.append(point)
            self.overlay()

    def motion(self, event):
        if self.pan:
            self.move_pan(event)
        elif self.draft:
            self.overlay((event.x, event.y))
        elif self.drag is not None:
            point = self.pixel(event)
            if point is not None:
                index, original = self.drag
                points = list(original.points)
                points[index] = point
                self.regions[self.selected] = Region(original.label, tuple(points))
                self.overlay()

    def release(self, event):
        self.pan = None
        if self.drag is not None:
            index, original = self.drag
            self.drag = None
            changed = self.regions[self.selected]
            self.regions[self.selected] = original
            if changed != original and valid_polygon(changed.points):
                self.remember()
                self.regions[self.selected] = changed
            self.refresh()
        elif self.mode == "rectangle" and self.draft:
            x, y = self.draft.pop()
            end = self.pixel(event)
            if end and x != end[0] and y != end[1]:
                u, v = end
                self.draft = [(x, y), (u, y), (u, v), (x, v)]
                self.finish()
            else:
                self.overlay()
                self.status.set("请在图片范围内拖出一个矩形。")

    def finish(self):
        if not self.draft:
            return
        if not valid_polygon(self.draft):
            self.status.set("请至少选择三个能围成区域的点。")
            return
        label = simpledialog.askstring("新增缺陷", "缺陷名称", initialvalue="缺陷", parent=self.root)
        if label is not None:
            self.remember()
            self.regions.append(Region(label.strip() or "缺陷", tuple(self.draft)))
            self.selected = len(self.regions)-1
        self.draft.clear()
        self.refresh()
        self.set_mode(self.mode)

    def remember(self):
        self.history.append((self.regions.copy(), self.selected))
        self.history = self.history[-100:]

    def cancel(self):
        self.draft.clear()
        if self.drag is not None:
            self.regions[self.selected] = self.drag[1]
            self.drag = None
        self.pan = None
        self.set_mode(self.mode)

    def remove_point(self):
        if self.draft:
            self.draft.pop()
            self.overlay()

    def undo(self):
        if self.draft:
            self.remove_point()
        elif self.drag is not None:
            self.cancel()
        elif self.history:
            self.regions, self.selected = self.history.pop()
            self.refresh()
            self.status.set("已撤销上一步操作。")

    def delete(self):
        if self.selected is not None and not self.draft and self.drag is None:
            self.remember()
            self.regions.pop(self.selected)
            self.selected = None
            self.refresh()
            self.status.set("已删除区域，按 Ctrl+Z 可恢复。")

    def rename(self):
        if self.selected is None or self.draft or self.drag is not None:
            return
        region = self.regions[self.selected]
        label = simpledialog.askstring("修改缺陷名称", "缺陷名称", initialvalue=region.label, parent=self.root)
        if label and label.strip() and label.strip() != region.label:
            self.remember()
            self.regions[self.selected] = Region(label.strip(), region.points)
            self.refresh()


if __name__ == "__main__":
    window = tk.Tk()
    Annotator(window)
    window.mainloop()
