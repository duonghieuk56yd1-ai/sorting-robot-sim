"""Dựng các chi tiết robot AGV lật khay trong FreeCAD (Part Design) và xuất STL cho MuJoCo.

Macro này làm ĐÚNG các bước bấm chuột trong HUONG_DAN.md (Body -> Sketch -> Pad / Pocket),
dùng để đối chiếu khi bạn tự vẽ, hoặc để sinh nhanh file khi cần.

Chạy trong FreeCAD:  Macro -> Macros... -> chọn file này -> Execute
Chạy không giao diện: freecadcmd ve_robot_freecad.py
Kết quả (cạnh file này):
  freecad/than.FCStd, banh.FCStd, khay.FCStd, xi_lanh.FCStd
  mujoco/stl/than.stl, can_va.stl, banh.stl, khay.stl, go_khay.stl, truc_ban_le.stl, xi_lanh_than.stl, xi_lanh_can.stl

Đơn vị mm. Mỗi file vẽ trong hệ trục của bộ phận đó (gốc = tâm khớp), xem bảng trong HUONG_DAN.md.
"""
import os

import FreeCAD as App
import MeshPart
import Part
import Sketcher

try:
    HERE = os.path.dirname(os.path.abspath(__file__))
except NameError:                                       # chạy bằng Macro trong FreeCAD: không có __file__
    HERE = os.path.join(App.getUserMacroDir(True), "agv")
CAD_DIR = os.path.join(HERE, "freecad")
STL_DIR = os.path.join(HERE, "mujoco", "stl")
os.makedirs(CAD_DIR, exist_ok=True)
os.makedirs(STL_DIR, exist_ok=True)
V = App.Vector


def say(msg):
    """In ra Report view (trong FreeCAD) hoặc terminal; terminal không có UTF-8 thì bỏ dấu cho khỏi lỗi."""
    try:
        App.Console.PrintMessage(msg + "\n")
    except UnicodeEncodeError:
        App.Console.PrintMessage(msg.encode("ascii", "replace").decode() + "\n")


# ------------------------------------------------------------------ trợ giúp
def plane(body, role):
    """Mặt phẳng gốc của Body: 'XY_Plane', 'XZ_Plane', 'YZ_Plane'."""
    return [f for f in body.Origin.OriginFeatures if f.Role == role][0]


def sketch(body, name, role, offset=0.0):
    """Sketch gắn lên mặt phẳng gốc, đẩy ra theo pháp tuyến 'offset' mm (Attachment Offset, ô z)."""
    sk = body.newObject("Sketcher::SketchObject", name)
    sk.AttachmentSupport = [(plane(body, role), "")]
    sk.MapMode = "FlatFace"
    sk.AttachmentOffset = App.Placement(V(0, 0, offset), App.Rotation())
    return sk


def polygon(sk, pts):
    """Đa giác kín qua các điểm (toạ độ trong sketch), nối các đỉnh bằng ràng buộc trùng điểm."""
    n = len(pts)
    first = sk.GeometryCount
    for k in range(n):
        a, b = pts[k], pts[(k + 1) % n]
        sk.addGeometry(Part.LineSegment(V(a[0], a[1], 0), V(b[0], b[1], 0)), False)
    for k in range(n):
        sk.addConstraint(Sketcher.Constraint("Coincident", first + k, 2, first + (k + 1) % n, 1))


def rect(sk, cx, cy, w, h):
    polygon(sk, [(cx - w / 2, cy - h / 2), (cx + w / 2, cy - h / 2), (cx + w / 2, cy + h / 2), (cx - w / 2, cy + h / 2)])


def circle(sk, cx, cy, r):
    sk.addGeometry(Part.Circle(V(cx, cy, 0), V(0, 0, 1), r), False)


def pad(body, name, sk, length, reversed_=False, symmetric=False):
    p = body.newObject("PartDesign::Pad", name)
    p.Profile = sk
    p.Length = length
    p.Reversed = reversed_
    if symmetric:
        p.SideType = "Symmetric"                        # hộp thoại Pad: Side = Symmetric (bản 1.0: "Symmetric to plane")
    sk.Visibility = False
    return p


def pocket(body, name, sk, length, reversed_=False):
    p = body.newObject("PartDesign::Pocket", name)
    p.Profile = sk
    p.Length = length
    p.Reversed = reversed_
    sk.Visibility = False
    return p


def export(objs, fname):
    """Xuất 1 hay nhiều Body ra 1 file STL (mm). Độ lệch bề mặt 0.2 mm, góc 15 độ: đủ mịn mà nhẹ."""
    shape = objs[0].Shape.copy()
    for o in objs[1:]:
        shape = shape.fuse(o.Shape)
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.2, AngularDeflection=0.26, Relative=False)
    path = os.path.join(STL_DIR, fname)
    mesh.write(path)
    bb = shape.BoundBox
    say(f"{fname:18s} {mesh.CountFacets:6d} tam giác | x {bb.XMin:7.1f} .. {bb.XMax:7.1f} | "
          f"y {bb.YMin:7.1f} .. {bb.YMax:7.1f} | z {bb.ZMin:7.1f} .. {bb.ZMax:7.1f} | thể tích {shape.Volume / 1e3:8.1f} cm³")


def save(doc, fname):
    doc.recompute()
    path = os.path.join(CAD_DIR, fname)
    if os.path.exists(path):                            # chạy lại thì ghi đè, không để file .FCBak
        os.remove(path)
    doc.saveAs(path)


# ------------------------------------------------------------------ 1. THÂN (hệ trục robot: gốc ở tâm, trên mặt sàn)
doc = App.newDocument("than")
than = doc.addObject("PartDesign::Body", "Than")
sk = sketch(than, "SketchThan", "XY_Plane", 35)              # đáy thân cao 35 mm (gầm)
rect(sk, 0, 0, 500, 440)
p = pad(than, "PadThan", sk, 175)                            # 35 -> 210 mm
doc.recompute()
# bo 4 cạnh đứng R20
edges = [f"Edge{i + 1}" for i, e in enumerate(p.Shape.Edges)
         if abs(e.Vertexes[0].Point.x - e.Vertexes[-1].Point.x) < 1e-6
         and abs(e.Vertexes[0].Point.y - e.Vertexes[-1].Point.y) < 1e-6]
fil = than.newObject("PartDesign::Fillet", "BoGoc")
fil.Base = (p, edges)
fil.Radius = 20
doc.recompute()
sk = sketch(than, "SketchHoc", "XY_Plane", 35)               # hốc camera 130 x 130 ở tâm đáy
rect(sk, 0, 0, 130, 130)
pocket(than, "HocCamera", sk, 100, reversed_=True)           # khoét lên trên 100 mm: 35 -> 135
cv_t = doc.addObject("PartDesign::Body", "CanVaTruoc")
sk = sketch(cv_t, "SketchCanVaTruoc", "YZ_Plane", 250)       # mặt trước thân x = 250
rect(sk, 0, 85, 420, 70)                                     # rộng 420 (y), z 50 -> 120
pad(cv_t, "PadCanVaTruoc", sk, 20)                           # x 250 -> 270
cv_s = doc.addObject("PartDesign::Body", "CanVaSau")
sk = sketch(cv_s, "SketchCanVaSau", "YZ_Plane", -250)        # mặt sau thân x = -250
rect(sk, 0, 85, 420, 70)
pad(cv_s, "PadCanVaSau", sk, 20, reversed_=True)             # x -250 -> -270
save(doc, "than.FCStd")
export([than], "than.stl")
export([cv_t, cv_s], "can_va.stl")

# ------------------------------------------------------------------ 2. BÁNH (gốc ở tâm bánh, trục quay = trục y)
doc = App.newDocument("banh")
banh = doc.addObject("PartDesign::Body", "Banh")
sk = sketch(banh, "SketchBanh", "XZ_Plane")
circle(sk, 0, 0, 75)                                         # Ø150
p = pad(banh, "PadBanh", sk, 35, symmetric=True)              # dày 35, đối xứng: y -17.5 -> 17.5
doc.recompute()
rim = [f"Edge{i + 1}" for i, e in enumerate(p.Shape.Edges) if hasattr(e.Curve, "Radius") and abs(e.Curve.Radius - 75) < 1e-6]
fil = banh.newObject("PartDesign::Fillet", "BoLop")          # bo 2 mép lốp R5
fil.Base = (p, rim)
fil.Radius = 5
doc.recompute()
sk = sketch(banh, "SketchMoay", "XZ_Plane", 17.5)           # lõm moay-ơ 2 mặt bánh
circle(sk, 0, 0, 45)
pocket(banh, "LomMoayO1", sk, 4)
sk = sketch(banh, "SketchMoay2", "XZ_Plane", -17.5)
circle(sk, 0, 0, 45)
pocket(banh, "LomMoayO2", sk, 4, reversed_=True)
save(doc, "banh.FCStd")
export([banh], "banh.stl")

# ------------------------------------------------------------------ 3. KHAY (gốc ở trục bản lề, khay nằm về phía +y)
doc = App.newDocument("khay")
khay = doc.addObject("PartDesign::Body", "Khay")
sk = sketch(khay, "SketchMatKhay", "XY_Plane", 22.5)        # đáy tấm khay cao hơn bản lề 22.5
rect(sk, 0, 240, 520, 520)                                   # 520 x 520, tâm cách bản lề 240 về bên trái
pad(khay, "PadMatKhay", sk, 15)                              # 22.5 -> 37.5
sk = sketch(khay, "SketchTai", "XY_Plane", 22.5)             # tai nối đầu cần xi lanh, dưới khay
rect(sk, 120, 160, 40, 40)
pad(khay, "PadTai", sk, 30, reversed_=True)                  # 22.5 -> -7.5
go = doc.addObject("PartDesign::Body", "GoKhay")             # gờ: Body riêng để tô màu đỏ trong MuJoCo
for name, cx, cy, w, h in (("GoTruoc", 252, 240, 16, 520),     # gờ trước, sau, trái (mép phải y = -20 để trống)
                           ("GoSau", -252, 240, 16, 520),     # 3 hình chữ nhật chồng nhau ở góc: Body tự gộp
                           ("GoTrai", 0, 492, 520, 16)):
    sk = sketch(go, "Sketch" + name, "XY_Plane", 37.5)       # đặt trên mặt khay
    rect(sk, cx, cy, w, h)
    pad(go, "Pad" + name, sk, 30)                            # gờ cao 30: 37.5 -> 67.5
truc = doc.addObject("PartDesign::Body", "TrucBanLe")
sk = sketch(truc, "SketchTruc", "YZ_Plane")
circle(sk, 0, 0, 12)                                         # Ø24
pad(truc, "PadTruc", sk, 460, symmetric=True)                 # dài 460 dọc trục x
save(doc, "khay.FCStd")
export([khay], "khay.stl")
export([go], "go_khay.stl")
export([truc], "truc_ban_le.stl")

# ------------------------------------------------------------------ 4. XI LANH (gốc ở chốt đáy, trục xi lanh = trục z)
doc = App.newDocument("xi_lanh")
than_xl = doc.addObject("PartDesign::Body", "ThanXiLanh")
sk = sketch(than_xl, "SketchOng", "XY_Plane")
circle(sk, 0, 0, 18.5)                                       # ống Ø37
pad(than_xl, "PadOng", sk, 191.1)
sk = sketch(than_xl, "SketchNap", "XY_Plane", 171.1)
circle(sk, 0, 0, 20.5)                                       # nắp đầu Ø41
pad(than_xl, "PadNap", sk, 20)
sk = sketch(than_xl, "SketchGoi", "XY_Plane", -15)
rect(sk, 0, 0, 40, 60)                                       # gối chốt đáy 40 x 60 x 30
pad(than_xl, "PadGoi", sk, 30)
can = doc.addObject("PartDesign::Body", "CanXiLanh")
sk = sketch(can, "SketchCan", "XY_Plane")
circle(sk, 0, 0, 6)                                          # cần Ø12
pad(can, "PadCan", sk, 127.9)
save(doc, "xi_lanh.FCStd")
export([than_xl], "xi_lanh_than.stl")
export([can], "xi_lanh_can.stl")
say(f"Xong: {CAD_DIR} và {STL_DIR}")
