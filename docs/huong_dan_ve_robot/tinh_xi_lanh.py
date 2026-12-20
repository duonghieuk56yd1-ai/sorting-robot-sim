"""Tính vị trí, góc, chiều dài, hành trình xi lanh dùng ở Bước 5 (cùng cách tools/gen_robot.py làm).

Chạy: python tinh_xi_lanh.py
Mọi điểm xét trong mặt phẳng (y, z) vì bản lề khay và chốt xi lanh đều quay quanh trục x.
"""
import math

# --- số liệu (config/robot.yaml) ---
TRAY = 0.52            # cạnh khay
INSET = 0.02           # bản lề cách mép phải khay
PIVOT_Z = 0.27         # bản lề cao hơn sàn
PLATE_Z = 0.03         # tâm tấm khay cao hơn bản lề
THICK = 0.015          # dày tấm khay
ARM = 0.16             # chốt đầu cần cách bản lề
P = (-0.04, 0.06)      # chốt đáy trên khung (y, z)
TILT = 40              # góc lật tối đa (độ)
BORE = 0.025           # đường kính piston
PRESSURE = 6e5         # 6 bar

yh = -TRAY / 2 + INSET                                 # bản lề: y = -0.24
a_local = (ARM, PLATE_Z - THICK / 2 - 0.015)           # chốt đầu cần trong khung khay: (0.16, 0.0075)


def anchor(theta):
    """Vị trí chốt đầu cần khi khay lật góc theta (rad), toạ độ thân robot."""
    y, z = a_local
    return (yh + y * math.cos(theta) - z * math.sin(theta), PIVOT_Z + y * math.sin(theta) + z * math.cos(theta))


A0, A1 = anchor(0), anchor(math.radians(TILT))
length = math.hypot(A0[0] - P[0], A0[1] - P[1])       # xi lanh dài bao nhiêu khi khay nằm ngang
stroke = math.hypot(A1[0] - P[0], A1[1] - P[1]) - length
alpha = -math.degrees(math.atan2(A0[0] - P[0], A0[1] - P[1]))   # quay quanh x để trục z xi lanh chĩa về A0
rod_len = stroke + 0.02                                # cần dài hơn hành trình 2 cm
rod0 = length - rod_len                                # chỗ cần bắt đầu (tính từ chốt đáy)
barrel = length - 0.03                                 # thân xi lanh
area = math.pi * BORE ** 2 / 4

print(f"bản lề           y = {yh:.3f}, z = {PIVOT_Z}")
print(f"chốt đầu cần     khay ngang A0 = ({A0[0]:.4f}, {A0[1]:.4f}); khay lật {TILT}° A1 = ({A1[0]:.4f}, {A1[1]:.4f})")
print(f"xi lanh          dài {length:.4f} m, nghiêng euler = {alpha:.2f}°, hành trình {stroke * 1000:.1f} mm")
print(f"trong MJCF       cyl_barrel euler=\"{alpha:.2f} 0 0\"; thân fromto 0 -> {barrel:.4f}; "
      f"cyl_rod pos z = {rod0:.5f}; cần dài {rod_len:.4f}; range 0 {stroke + 0.005:.4f}")
print(f"lực đẩy          {area * PRESSURE:.0f} N ở {PRESSURE / 1e5:g} bar (area = {area:.8f} m²)")
