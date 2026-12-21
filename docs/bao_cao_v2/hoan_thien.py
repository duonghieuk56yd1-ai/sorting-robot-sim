"""Hoàn thiện báo cáo: chèn mục lục + danh mục hình / bảng / thuật toán (có số trang) rồi xuất DOCX và PDF.

Dùng LibreOffice (UNO) vì nó tính được số trang. Chạy sau tao_bao_cao.js:
    node docs/bao_cao_v2/tao_bao_cao.js && python3 docs/bao_cao_v2/hoan_thien.py
Trong Word, mục lục / danh mục là field: sửa nội dung xong bấm chuột phải -> Update Field (hoặc Ctrl+A, F9).
"""
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import uno
from com.sun.star.beans import PropertyValue

HERE = Path(__file__).resolve().parent
RAW = HERE / "build" / "bao_cao_raw.docx"
NAME = "Bao_cao_Thiet_ke_robot_Nhom02_v2"


def pv(n, v):
    p = PropertyValue()
    p.Name, p.Value = n, v
    return p


def fix_ppr_order(docx):
    """LibreOffice đôi khi ghi <w:sectPr> đứng đầu <w:pPr>; chuẩn OOXML bắt nó đứng cuối (trước pPrChange).
    Word mở vẫn được nhưng bộ kiểm tra báo lỗi: chuyển sectPr về đúng chỗ."""
    import re
    import shutil
    import zipfile
    tmp = docx.with_suffix(".tmp")
    with zipfile.ZipFile(docx) as zin, zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "word/document.xml":
                xml = data.decode("utf-8")

                def reorder(m):
                    inner = m.group(1)
                    sm = re.match(r"(<w:sectPr\b.*?</w:sectPr>)(.*)$", inner, re.S)
                    if not sm or not sm.group(2):
                        return m.group(0)
                    sect, rest = sm.group(1), sm.group(2)
                    k = rest.find("<w:pPrChange")
                    rest = rest + sect if k < 0 else rest[:k] + sect + rest[k:]
                    return "<w:pPr>" + rest + "</w:pPr>"
                xml = re.sub(r"<w:pPr>(.*?)</w:pPr>", reorder, xml, flags=re.S)
                data = xml.encode("utf-8")
            if not item.filename.endswith("/"):
                zout.writestr(item, data)
    shutil.move(tmp, docx)


def main():
    port = 2100 + os.getpid() % 500
    profile = Path(tempfile.mkdtemp(prefix="lo_profile_"))
    proc = subprocess.Popen(["soffice", f"-env:UserInstallation={profile.as_uri()}", "--headless", "--invisible",
                             "--norestore", f"--accept=socket,host=localhost,port={port};urp;"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ctx = None
    for _ in range(120):
        try:
            local = uno.getComponentContext()
            res = local.ServiceManager.createInstanceWithContext("com.sun.star.bridge.UnoUrlResolver", local)
            ctx = res.resolve(f"uno:socket,host=localhost,port={port};urp;StarOffice.ComponentContext")
            break
        except Exception:
            time.sleep(0.5)
    if ctx is None:
        proc.kill()
        sys.exit("Không mở được LibreOffice")
    try:
        desk = ctx.ServiceManager.createInstanceWithContext("com.sun.star.frame.Desktop", ctx)
        doc = desk.loadComponentFromURL(uno.systemPathToFileUrl(str(RAW)), "_blank", 0, (pv("Hidden", True),))

        def put(marker, style=None):
            sd = doc.createSearchDescriptor()
            sd.SearchString = marker
            found = doc.findFirst(sd)
            if found is None:
                print("không thấy", marker)
                return
            idx = doc.createInstance("com.sun.star.text.ContentIndex")
            idx.Title = ""
            if style:
                idx.CreateFromOutline = False
                idx.CreateFromLevelParagraphStyles = True
                uno.invoke(idx.LevelParagraphStyles, "replaceByIndex", (0, uno.Any("[]string", (style,))))
            else:
                idx.CreateFromOutline = True
                idx.Level = 2                                      # chương + mục 1.1, 1.2...
            found.setString("")
            found.getText().insertTextContent(found, idx, False)

        put("{{MUC_LUC}}")
        put("{{DS_HINH}}", "ChuThichHinh")
        put("{{DS_BANG}}", "ChuThichBang")
        put("{{DS_THUAT_TOAN}}", "ChuThichTT")
        for _ in range(2):                                          # lần 2: số trang đúng sau khi mục lục chiếm chỗ
            idxs = doc.getDocumentIndexes()
            for i in range(idxs.getCount()):
                idxs.getByIndex(i).update()
        out_docx, out_pdf = HERE / f"{NAME}.docx", HERE / f"{NAME}.pdf"
        doc.storeToURL(uno.systemPathToFileUrl(str(out_docx)), (pv("FilterName", "MS Word 2007 XML"),))
        doc.storeToURL(uno.systemPathToFileUrl(str(out_pdf)), (pv("FilterName", "writer_pdf_Export"),))
        doc.close(True)
        fix_ppr_order(out_docx)
        print("Đã ghi", out_docx, "và", out_pdf)
    finally:
        try:
            desk.terminate()
        except Exception:
            pass
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()


if __name__ == "__main__":
    main()
