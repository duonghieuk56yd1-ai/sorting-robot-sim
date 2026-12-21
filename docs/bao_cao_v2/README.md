# Báo cáo – bản phác thảo lần 1 (định dạng PTIT)

| File | Nội dung |
|---|---|
| `Bao_cao_Thiet_ke_robot_Nhom02_v2.docx` | **Bản để sửa tiếp** (Word). Mục lục, danh mục hình / bảng / thuật toán là field: sửa xong chọn cả bài (Ctrl+A) rồi F9 để cập nhật số trang |
| `Bao_cao_Thiet_ke_robot_Nhom02_v2.pdf` | Bản xem nhanh / nộp |
| `hinh/` | Ảnh dùng trong báo cáo (bản sao từ `media/images/` + sơ đồ khối) |
| `ve_so_do.py` | Vẽ lại sơ đồ khối Hình 5.1, 5.2, 6.1, 6.2 |
| `tao_bao_cao.js`, `hoan_thien.py` | Script dựng bản đầu (docx-js + LibreOffice). Từ giờ sửa thẳng trong Word, không cần chạy lại |

So với bản PDF trước:
- Các thuật toán đặt trong **khung xanh "Thuật toán x.y"**, ghi rõ hàm trong repo và kết quả đối chiếu: ✔ khớp code, ✎ đã sửa theo code, ✚ mới thêm. Có **Danh mục thuật toán** ở đầu bài.
- Phụ lục A liệt kê mọi chỗ đã sửa so với bản trước; Phụ lục B là lệnh chạy lại từng kết quả.
- Robot vẽ theo ảnh FreeCAD của nhóm: khung nhôm, 2 xi lanh Ø20, pin ghép cell, động cơ có hộp số.

Dựng lại từ đầu (chỉ khi cần):

```bash
node docs/bao_cao_v2/tao_bao_cao.js && python3 docs/bao_cao_v2/hoan_thien.py
```
