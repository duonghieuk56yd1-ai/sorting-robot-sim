// Sinh báo cáo Word (định dạng PTIT) cho đề tài AGV lật khay.
// Chạy: node docs/bao_cao_v2/tao_bao_cao.js   rồi   python3 docs/bao_cao_v2/hoan_thien.py
// (hoan_thien.py chèn mục lục, danh mục hình / bảng / thuật toán có số trang và xuất DOCX + PDF.)
// Muốn sửa nội dung: sửa trực tiếp file .docx trong Word; script này chỉ để dựng bản đầu.
const fs = require("fs");
const path = require("path");
const D = require("docx");
const {
  Document, Packer, Paragraph, TextRun, ImageRun, Table, TableRow, TableCell, WidthType, BorderStyle, ShadingType,
  AlignmentType, HeadingLevel, PageBreak, Footer, PageNumber, NumberFormat, LevelFormat, VerticalAlign,
  HorizontalPositionRelativeFrom, VerticalPositionRelativeFrom, TextWrappingType, TableLayoutType, LineRuleType,
} = D;

const HERE = __dirname;
const IMG = (f) => fs.readFileSync(path.join(HERE, "hinh", f));
const OUT = path.join(HERE, "build", "bao_cao_raw.docx");
fs.mkdirSync(path.join(HERE, "build"), { recursive: true });

// ------------------------------------------------------------------ khổ giấy, lề (A4; trái 3 cm, phải / trên / dưới 2 cm)
const CM = 567;
const PAGE = { size: { width: 11906, height: 16838 }, margin: { top: 2 * CM, bottom: 2 * CM, left: 3 * CM, right: 2 * CM } };
const TEXT_W = 11906 - 5 * CM; // 9071 DXA
const FONT = "Times New Roman";
const MONO = "Courier New";
const BLUE = "1F5FA8";
const CODE_W = 86;          // số ký tự vừa 1 dòng mã giả (Courier New 8.5 pt)

// ------------------------------------------------------------------ khối nội dung
const P = (text, o = {}) => new Paragraph({ children: runs(text, o.run || {}), alignment: o.align || AlignmentType.JUSTIFIED, ...o.p });
function runs(text, base = {}) {
  // **đậm** đơn giản
  if (Array.isArray(text)) return text;
  const out = [];
  const re = /(\*\*[^*]+\*\*)/g;
  let last = 0, m;
  while ((m = re.exec(text))) {
    if (m.index > last) out.push(new TextRun({ text: text.slice(last, m.index), ...base }));
    const s = m[0];
    out.push(new TextRun({ text: s.slice(2, -2), bold: true, ...base }));
    last = m.index + s.length;
  }
  if (last < text.length) out.push(new TextRun({ text: text.slice(last), ...base }));
  return out;
}
const H1 = (t, pageBreak = true) => new Paragraph({ heading: HeadingLevel.HEADING_1, pageBreakBefore: pageBreak, children: [new TextRun(t)] });
const H2 = (t) => new Paragraph({ heading: HeadingLevel.HEADING_2, children: [new TextRun(t)] });
const H3 = (t) => new Paragraph({ heading: HeadingLevel.HEADING_3, children: [new TextRun(t)] });
const TITLE = (t) => new Paragraph({ style: "TieuDePhu", pageBreakBefore: true, children: [new TextRun(t)] });
const MARK = (t) => new Paragraph({ children: [new TextRun(t)] }); // chỗ hoan_thien.py chèn mục lục / danh mục
const BUL = (t) => new Paragraph({ numbering: { reference: "gach", level: 0 }, children: runs(t), alignment: AlignmentType.JUSTIFIED });
const NUM = (t, ref = "so") => new Paragraph({ numbering: { reference: ref, level: 0 }, children: runs(t), alignment: AlignmentType.JUSTIFIED });
const EQ = (t) => new Paragraph({ alignment: AlignmentType.CENTER, spacing: { before: 60, after: 120 }, children: [new TextRun({ text: t, italics: true })] });
const BR = () => new Paragraph({ children: [new PageBreak()] });

function fig(file, caption, widthCm = 15) {
  const buf = IMG(file);
  const w = buf.readUInt32BE(16), h = buf.readUInt32BE(20); // kích thước PNG
  const wpx = Math.round(widthCm * 37.8), hpx = Math.round((wpx * h) / w);
  return [
    new Paragraph({ alignment: AlignmentType.CENTER, keepNext: true, spacing: { before: 120, after: 60 },
      children: [new ImageRun({ type: "png", data: buf, transformation: { width: wpx, height: hpx } })] }),
    new Paragraph({ style: "ChuThichHinh", children: [new TextRun(caption)] }),
  ];
}

const border = { style: BorderStyle.SINGLE, size: 4, color: "808080" };
const BORDERS = { top: border, bottom: border, left: border, right: border };
function table(caption, header, rows, widths, o = {}) {
  const total = widths.reduce((a, b) => a + b, 0);
  const W = widths.map((x) => Math.round((x / total) * TEXT_W));
  W[W.length - 1] += TEXT_W - W.reduce((a, b) => a + b, 0);
  const cell = (t, i, head) => new TableCell({
    borders: BORDERS, width: { size: W[i], type: WidthType.DXA }, verticalAlign: VerticalAlign.CENTER,
    shading: head ? { fill: "DCE6F2", type: ShadingType.CLEAR, color: "auto" } : undefined,
    margins: { top: 40, bottom: 40, left: 90, right: 90 },
    children: String(t).split("\n").map((line) => new Paragraph({ style: "ChuBang",
      alignment: head ? AlignmentType.CENTER : (o.center && o.center.includes(i) ? AlignmentType.CENTER : AlignmentType.LEFT),
      children: runs(line, head ? { bold: true } : {}) })),
  });
  return [
    new Paragraph({ style: "ChuThichBang", children: [new TextRun(caption)] }),
    new Table({ width: { size: TEXT_W, type: WidthType.DXA }, columnWidths: W, layout: TableLayoutType.FIXED,
      rows: [new TableRow({ tableHeader: true, children: header.map((t, i) => cell(t, i, true)) }),
        ...rows.map((r) => new TableRow({ cantSplit: true, children: r.map((t, i) => cell(t, i, false)) }))] }),
    new Paragraph({ spacing: { after: 60 }, children: [] }),
  ];
}

// Khung thuật toán: tiêu đề (vào danh mục thuật toán), nguồn code + trạng thái đối chiếu, mã giả.
const STATUS = { ok: "✔ Khớp code trong repo", fix: "✎ Đã sửa theo code (bản trước viết khác)", new: "✚ Mới thêm (bản trước chưa có)" };
function algo(title, src, status, note, lines) {
  const thick = { style: BorderStyle.SINGLE, size: 24, color: BLUE };
  const thin = { style: BorderStyle.SINGLE, size: 4, color: "9DB8DA" };
  const fit = (l) => (l.length > CODE_W ? l.replace(/ {2,}▹/, "  ▹") : l);   // dòng dài: bớt khoảng trắng trước chú thích
  const code = lines.map((l) => new Paragraph({ style: "MaGia", children: [new TextRun(fit(l).replace(/^ +/, (s) => "\u00A0".repeat(s.length)))] }));
  return [
    new Table({ width: { size: TEXT_W, type: WidthType.DXA }, columnWidths: [TEXT_W], layout: TableLayoutType.FIXED,
      rows: [new TableRow({ cantSplit: false, children: [new TableCell({
        width: { size: TEXT_W, type: WidthType.DXA }, borders: { top: thin, bottom: thin, right: thin, left: thick },
        shading: { fill: "F2F6FC", type: ShadingType.CLEAR, color: "auto" }, margins: { top: 80, bottom: 80, left: 160, right: 120 },
        children: [
          new Paragraph({ style: "ChuThichTT", children: [new TextRun(title)] }),
          new Paragraph({ style: "NguonTT", children: [new TextRun({ text: "Code: ", bold: true }), new TextRun(src)] }),
          new Paragraph({ style: "NguonTT", children: [new TextRun({ text: "Đối chiếu: ", bold: true }),
            new TextRun({ text: STATUS[status], bold: true, color: status === "ok" ? "1E7B34" : status === "fix" ? "B35A00" : BLUE }),
            ...(note ? [new TextRun(" – " + note)] : [])] }),
          ...code,
        ] })] })] }),
    new Paragraph({ spacing: { after: 80 }, children: [] }),
  ];
}

// ================================================================== NỘI DUNG
const body = [];
const add = (...xs) => xs.forEach((x) => (Array.isArray(x) ? body.push(...x) : body.push(x)));

// ------------------------------------------------------------------ CHƯƠNG 1
add(H1("CHƯƠNG 1. BÀI TOÁN NHÓM ĐẶT RA", false),
  P("Nhóm thiết kế một robot AGV cho trung tâm phân loại bưu kiện kiểu lưới ô. Mỗi robot nhận một kiện ở băng tải, tự chở tới đúng lỗ của địa chỉ đích, lật khay cho kiện rơi xuống bao dưới sàn rồi quay lại nhận kiện tiếp. 40 robot như vậy cùng làm việc thì chia được kiện vào 224 địa chỉ (xã, phường), mục tiêu khoảng 2 000 kiện mỗi giờ, ngang các trung tâm phân loại dùng robot đang chạy ở Việt Nam (khoảng 2 177 kiện/giờ)."),
  P("Trọng tâm của đề tài là thiết kế con robot: cơ cấu (khung, dẫn động, khay lật), bố trí cảm biến, mạch điện và chương trình điều khiển. Kho và bộ điều phối đội được dựng trong mô phỏng làm môi trường để kiểm chứng robot. Trước khi thiết kế, nhóm xác định robot phải chạy và xử lý công việc như thế nào; các lựa chọn cơ khí và cảm biến ở các chương sau đều rút ra từ đó."),
  H2("1.1. Môi trường robot làm việc"),
  table("Bảng 1.1: Môi trường làm việc của robot", ["Hạng mục", "Yêu cầu", "Căn cứ"], [
    ["Năng suất", "≈ 2 000 kiện/giờ", "Theo hệ thống tham khảo"],
    ["Số địa chỉ", "224 lỗ thả", "14 cột × 16 lỗ"],
    ["Bưu kiện", "≤ 5 kg, tối đa 0.40 × 0.30 × 0.24 m", "Kiện chuyển phát thường"],
    ["Mặt bằng", "Sàn thép nâng 49.6 × 20.8 m, cao 1.5 m", "Bao hứng treo dưới sàn"],
    ["Lưới định vị", "Ô 0.8 m, mỗi ô 1 mã QR 80 mm", "Robot 0.5 m lọt trong ô, dư 15 cm mỗi bên"],
    ["Đội robot", "40 AGV, 40 dock sạc", "Ước tính ở mục 1.5"],
    ["Định vị", "Camera đọc QR dưới gầm, không dùng lidar", "Khu kín, lưới cố định"],
    ["Đổ hàng", "Khay lật 1 phía bằng 2 xi lanh khí nén", "Đơn giản, rẻ, nhanh; nâng đều 2 đầu khay"],
    ["An toàn", "Không va chạm giữa các robot", "Khoá ô + luật một chiều"],
  ], [2.2, 4.4, 4.2]),
  H2("1.2. Robot làm việc như thế nào"),
  P("Một chu trình giao hàng gồm 7 bước. Cột cuối là thứ robot phải có để làm được bước đó; các chương 3, 4, 5 thiết kế đúng những thứ này."),
  table("Bảng 1.2: Chu trình làm việc của một robot", ["Bước", "Robot làm gì", "Robot cần có"], [
    ["1. Nhận việc", "Đang ở dock hoặc vừa đổ xong, nhận lệnh từ máy chủ qua Wi-Fi: tới dãy nhận hàng nào", "Wi-Fi, máy tính nhúng"],
    ["2. Tới ô nhận hàng", "Chạy theo lưới, mỗi lần qua tâm ô đọc mã QR để biết mình ở đâu; chỉ vào ô máy chủ đã khoá cho mình", "Bánh vi sai, camera QR dưới gầm, encoder, IMU"],
    ["3. Nhận kiện", "Đứng yên dưới máng; cửa máng mở, kiện trượt xuống khay; robot xác nhận đã có kiện", "Khay có gờ chắn 3 phía, cảm biến có kiện trên khay"],
    ["4. Rời máng", "Lùi ra khỏi gầm máng (ô nhận hàng là ngõ cụt), đọc địa chỉ đích của kiện", "Chạy lùi được, ToF phía sau"],
    ["5. Chở kiện tới lỗ", "Chạy tới ô cạnh lỗ đích, tăng giảm tốc êm (≤ 0.8 m/s²) để kiện không trượt", "Điều khiển gia tốc, ToF phía trước"],
    ["6. Đổ kiện", "Tiến 10 cm về phía lỗ, quay tại chỗ cho lỗ nằm bên phải, cấp khí lật khay 40°, kiểm tra khay đã trống, xả khí cho khay hạ, xác nhận khay về ngang", "Quay tại chỗ, 2 xi lanh khí, công tắc từ, công tắc khay hạ hết, cảm biến có kiện, cảm biến hụt sàn"],
    ["7. Việc tiếp", "Nhận việc mới ngay nếu còn dãy có đơn; hết việc hoặc pin dưới 30% thì về dock, chạy thẳng vào cho tiếp điểm sạc chạm dock", "Tiếp điểm sạc phía trước, đo điện áp pin"],
  ], [1.9, 5.1, 3.8]),
  H2("1.3. Robot xử lý tình huống bất thường"),
  table("Bảng 1.3: Các tình huống bất thường và cách robot xử lý", ["Tình huống", "Robot phát hiện bằng", "Cách xử lý"], [
    ["Vật lạ hoặc kiện rơi trên đường", "ToF trước / sau thấy vật dưới 0.3 m", "Phanh, báo máy chủ; máy chủ khoá ô đó, các robot khác đi vòng"],
    ["Robot lệch đường, sắp tới mép lỗ hoặc mép sàn", "Cảm biến hụt sàn đo xa hơn 6 cm", "STM32 phanh ngay, không chờ máy tính nhúng"],
    ["Va chạm", "Công tắc cản va", "Dừng khẩn, chờ người kiểm tra"],
    ["Cửa máng đã mở nhưng kiện không rơi vào khay", "Cảm biến có kiện không báo sau 3 s", "Báo trạm, rời đi cho robot sau vào"],
    ["Lật khay mà kiện không trượt ra", "Cảm biến có kiện vẫn báo khi khay đã lật hết", "Hạ khay rồi lật lại 1 lần; vẫn còn thì báo lỗi, chở về khu xử lý"],
    ["Khay không lật đủ hoặc không hạ về", "Công tắc từ đầu đẩy hoặc công tắc khay hạ hết không báo", "Không chạy khi khay chưa về ngang; báo lỗi"],
    ["Thiếu khí", "Cảm biến áp bình dưới 5 bar", "Bật máy nén, đủ áp mới đổ"],
    ["Không đọc được mã QR (mã bẩn, lệch quá xa)", "Qua tâm ô mà camera không thấy trọn mã", "Đi tiếp bằng encoder + IMU tới ô sau; mất 2 mã liên tiếp thì dừng, báo"],
    ["Mất Wi-Fi quá 1 s", "Máy tính nhúng mất tin của máy chủ", "Phanh tại chỗ, giữ ô đang đứng"],
    ["Pin yếu", "Đo điện áp pin, BMS", "Báo máy chủ, nhận lệnh về dock"],
  ], [3.4, 3.6, 3.8]),
  H2("1.4. Yêu cầu đối với robot"),
  table("Bảng 1.4: Yêu cầu thiết kế đối với robot", ["Yêu cầu", "Giá trị", "Lý do"], [
    ["Kích thước", "≤ 0.50 × 0.50 m", "Lọt trong ô 0.8 m, chừa 15 cm mỗi bên để 2 robot ở 2 ô cạnh nhau không chạm"],
    ["Tải", "Kiện ≤ 5 kg, ≤ 0.40 × 0.30 × 0.24 m", "Kiện chuyển phát thường"],
    ["Di chuyển", "Tiến, lùi, quay tại chỗ; ≥ 1.2 m/s", "Lưới ô chỉ có đi thẳng và quay 90° ở tâm ô; ô nhận hàng phải lùi ra"],
    ["Dừng đúng chỗ", "Lệch ≤ 2 cm", "Kiện phải rơi gọn vào lỗ 0.6 m"],
    ["Đổ hàng", "1 phía, ≤ 1 s", "Chỉ cần 1 hướng lật, đơn giản và rẻ"],
    ["Định vị", "Không dùng lidar", "Sàn kín, lưới cố định: đọc mã QR rẻ và chính xác hơn"],
    ["Thời gian chạy", "≥ 6 giờ mỗi lần sạc", "Một ca làm việc"],
    ["An toàn", "Tự dừng khi gặp vật cản, mép lỗ, va chạm, mất mạng", "Không phụ thuộc máy chủ"],
  ], [2.2, 3.6, 5.0]),
  H2("1.5. Ước tính số robot"),
  P("Một chuyến trung bình dài 49 m (27 m tới lỗ, 22 m quay về), đo trực tiếp trên bản đồ lưới. Với tốc độ trung bình 1.5 m/s, 6 lần quay, 4 s nhận hàng và 2 s đổ hàng, một chuyến mất khoảng 48 s."),
  EQ("N = Q·T_chuyến / (3600·η_giao thông·η_sạc) = 2000 × 48 / (3600 × 0.75 × 0.8) ≈ 45"),
  P("Với 25% thời gian chờ ở giao lộ và 20% số robot đang sạc, cần khoảng 45 robot cho 2 000 kiện/giờ. Hệ thống chọn 40 robot, tương ứng khoảng 1 800 kiện/giờ lý thuyết; mật độ 40 robot trên 1 086 ô (3.7%) còn xa ngưỡng tắc khoảng 10%."),
);

// ------------------------------------------------------------------ CHƯƠNG 2
add(H1("CHƯƠNG 2. THIẾT KẾ MẶT BẰNG KHO"),
  P("Kho là một sàn thép nâng chia lưới 62 × 26 ô (ô 0.8 m), chỉ có sàn ở chỗ có chức năng. Toàn bộ kho được sinh tự động từ file cấu hình config/warehouse.yaml (chạy tools/gen_world.py), nên đổi kích thước chỉ cần sửa thông số rồi sinh lại."),
  table("Bảng 2.1: Các khu vực trong kho", ["Khu vực", "Thiết kế", "Chức năng"], [
    ["Trục chính", "6 hàng ô chạy Tây – Đông, màu trắng", "Đường chung nối mọi khu; 3 hàng trên sang Đông, 3 hàng dưới sang Tây"],
    ["Cột lỗ thả", "14 cột (8 phía Nam, 6 phía Bắc), làn rộng 4 ô dài 9 ô, màu đỏ nhạt", "2 ô sát lỗ để dừng đổ hàng; 1 làn chỉ đi vào, 1 làn chỉ đi ra"],
    ["Lỗ thả", "224 lỗ 0.6 × 0.6 m, viền đỏ, bao hứng cao 1.3 m treo dưới", "Mỗi lỗ một địa chỉ"],
    ["Khe lấy bao", "Không có sàn giữa 2 dãy lỗ của 2 cột cạnh nhau", "Công nhân đi bên dưới thay bao"],
    ["Khu nhận hàng", "15 băng tải ngoài mép Bắc, mỗi băng 1 dãy ô; 8 dãy đi lên, 7 dãy đi xuống, xen kẽ", "Kiện rơi từ máng xuống khay robot"],
    ["Khu sạc", "Đầu Đông, 4 hàng (sạc / lối vào / lối ra / sạc), 40 dock", "Robot nghỉ và sạc, cũng là vị trí xuất phát"],
  ], [2.2, 4.6, 4.0]),
  ...fig("2_1_mat_bang.png", "Hình 2.1: Mặt bằng kho: trục chính 6 hàng ở giữa, 14 cột lỗ thả hai bên, khu nhận hàng ở mép Bắc, khu sạc ở đầu Đông. Khung A, B, C được phóng to ở Hình 2.3 – 2.5", 16),
  H2("2.1. Khu nhận hàng"),
  P("Mỗi dãy nhận hàng gồm 4 bộ phận nối tiếp:"),
  NUM("Băng tải nằm ngang dài 3.2 m, mặt băng cao hơn sàn 0.9 m, chạy 0.3 m/s về phía sàn."),
  NUM("Máng dốc khoảng 31°, chìa vào 25 cm phía trên ô nhận hàng; đáy máng cao 0.45 m, khay robot cao 0.31 m nằm ngay dưới."),
  NUM("Cửa treo cuối máng, bản lề phía trên: buông xuống chặn kiện, lật lên 80° khi có robot trống đứng dưới; cửa chỉ đóng lại khi robot đã ra hẳn khỏi ô."),
  NUM("Cảm biến quang ở thành máng: máng đã có kiện thì băng dãy đó dừng, nên mỗi máng chỉ có 1 kiện chờ ở cửa."),
  P("Băng tải chạy theo kiểu **tích luỹ theo vùng**: kiện chỉ chạy khi kiện phía trước cách ít nhất 0.75 m, kiện đầu chỉ xuống máng khi máng trống; kiện mới chỉ được đặt lên khi 0.8 m đầu băng còn trống; cửa máng đóng xong thì băng chờ thêm 1.5 s cho cửa hạ kín (Thuật toán 6.8)."),
  P("Các dãy nhận hàng **đi lên và đi xuống xen kẽ**: 8 dãy lẻ N01, N03, …, N15 chỉ đi lên (có 2 chỗ: ô nhận hàng và một chỗ chờ phía sau), 7 dãy chẵn N02, N04, …, N14 chỉ đi xuống trục chính (chỉ có ô nhận hàng). Hàng ngay dưới các ô nhận hàng là hành lang ngang: robot đã có kiện lùi ra hành lang, đi ngang 1 ô sang dãy đi xuống bên cạnh rồi về trục chính, không phải chạy dồn về 2 mép như cách bố trí cũ."),
  H2("2.2. Robot đi trên lưới ô như thế nào"),
  P("Robot không tự tìm đường trong không gian tự do mà chỉ đi trên lưới ô. Ba thứ làm cho việc này chạy được:"),
  BUL("Mỗi ô 0.8 m có một mã QR 80 mm ở tâm. Robot chỉ dừng và quay ở tâm ô; đi qua mã nào thì biết chính xác mình đang ở ô nào, quay hướng nào (Hình 2.2, Thuật toán 5.1)."),
  BUL("Mỗi ô có luật đi một chiều (mũi tên xám trong Hình 2.3 – 2.5): trục chính 3 hàng trên sang Đông, 3 hàng dưới sang Tây; trong cột lỗ, làn vào chỉ đi vào, làn ra chỉ đi ra, ô dừng đổ chỉ rẽ ngang vào. Nhờ vậy hai robot không bao giờ đối đầu nhau trên một ô (Thuật toán 6.3)."),
  BUL("Máy chủ giữ chỗ từng ô theo thời gian; robot chỉ đi vào ô đã được khoá cho mình (Thuật toán 6.4, 6.5)."),
  P("Mũi tên trong các hình được vẽ thẳng từ luật trong chương trình điều phối (sim/traffic.py), nên đúng với cách robot chạy trong mô phỏng. Đường xanh dương và xanh lá là một chuyến đi mẫu."),
  ...fig("2_2_o_luoi.png", "Hình 2.2: Một ô lưới: ô 800 mm, mã QR 80 mm ở tâm, robot 500 × 440 mm chừa 150 mm mỗi bên. Bên phải: robot đứng ở ô dừng đổ, quay cho lỗ nằm bên phải rồi lật khay", 16),
  ...fig("2_3_cot_lo.png", "Hình 2.3: Khung A, một cột lỗ: robot chạy trên trục chính sang Tây, xuống làn vào, rẽ ngang vào ô dừng đổ cạnh lỗ H007; đổ xong ra bằng làn ra để về trục chính", 13),
  ...fig("2_4_nhan_hang.png", "Hình 2.4: Khung B, khu nhận hàng: robot đi lên dãy N03, đứng dưới máng nhận kiện, lùi ra hành lang ngang, đi sang dãy N02 (dãy đi xuống) rồi về trục chính. Ô xám là chỗ chờ của robot kế tiếp", 15),
  ...fig("2_5_khu_sac.png", "Hình 2.5: Khung C, khu sạc: robot vào bằng lối giữa thứ nhất, chạy ngang vào dock K13; rời dock bằng lối giữa thứ hai", 12),
  ...fig("2_6_toan_canh.png", "Hình 2.6: Toàn cảnh kho trong MuJoCo: sàn nâng, các cột lỗ có bao hứng bên dưới, khu nhận hàng ở mép Bắc", 15),
  ...fig("2_7_khu_nhan_hang_3d.png", "Hình 2.7: Khu nhận hàng: mỗi máng giữ đúng 1 kiện chờ ở cửa, kiện tiếp theo nằm trên băng (robot trong ảnh là khối giả của bản demo khu nhận hàng)", 15),
  ...fig("2_8_khu_sac_3d.png", "Hình 2.8: Khu sạc: hai hàng dock hai bên lối giữa, mỗi dock một robot", 15),
);

// ------------------------------------------------------------------ CHƯƠNG 3
add(H1("CHƯƠNG 3. ROBOT – PHẦN CƠ KHÍ"),
  P("Robot là xe dẫn động vi sai 0.50 × 0.44 m, nặng khoảng 30 kg, mang một khay phẳng lật sang phải 40° bằng **2 xi lanh khí nén Ø20** đặt ở đầu trước và đầu sau. Kết cấu theo bản vẽ FreeCAD của nhóm: **khung nhôm định hình hở**, sàn đỡ bằng nhựa, pack pin ghép từ cell trụ, mỗi bánh một động cơ có hộp số. Thông số dưới đây nằm trong config/robot.yaml và là nguồn sinh mô hình mô phỏng (tools/gen_robot.py); bản vẽ chi tiết hoàn thiện trên phần mềm CAD."),
  H2("3.1. Cấu tạo"),
  table("Bảng 3.1: Cấu tạo cơ khí của robot", ["Bộ phận", "Thông số"], [
    ["Khung", "Nhôm định hình 20 × 20: khung đáy, khung nóc, 10 cột đứng, 2 thanh ngang trên nóc; 0.50 × 0.44 m, cao 0.21 m, gầm 35 mm"],
    ["Sàn đỡ", "Tấm nhựa 6 mm trên khung đáy, khoét lỗ vuông 130 × 130 mm ở tâm cho camera QR và 2 rãnh cho bánh"],
    ["Dẫn động", "Vi sai, 2 bánh Ø150 ở giữa thân, khoảng cách bánh 0.36 m, quay tại chỗ được; mỗi bánh 1 động cơ BLDC 24 V có hộp số 1:10 + encoder, đặt nằm ngang cạnh bánh"],
    ["Bánh đỡ", "2 bi cầu Ø40 trước và sau"],
    ["Khay", "0.52 × 0.52 m, mặt khay cao 0.31 m, khung nhôm bên dưới; gờ chắn 3 cm ở trước, sau và trái, mép phải để trống"],
    ["Bản lề khay", "Trục Ø24 dọc thân ở mép phải khay, cách mép 2 cm, cao 0.27 m; đỡ bởi 2 gối bi trên 2 cột nhôm; chặn cơ khí ở 40°"],
    ["Xi lanh khí nén", "2 cây tác động đơn Ø20 ở x = ±0.20 m (đầu trước, đầu sau), chung 1 van 3/2; chốt đáy trên khung, chốt đầu cần dưới khay cách bản lề 0.16 m; hành trình 108 mm"],
    ["Pin", "Pack LiFePO4 8S2P ghép 16 cell 32700 (3.2 V, 6 Ah) → 25.6 V 12 Ah, đặt ở nửa trước, sát sàn"],
    ["Cản va", "2 thanh đỏ trước và sau, có công tắc hành trình"],
    ["Cảm biến gắn trên thân", "18 cảm biến thuộc 9 loại, bố trí ở chương 4"],
    ["Tổng khối lượng", "≈ 30 kg không tải, 35 kg khi chở kiện 5 kg"],
  ], [2.4, 8.4]),
  P("Linh kiện nặng (pin, động cơ, bình khí, máy nén) đặt sát sàn đỡ để trọng tâm thấp; tâm thân để trống cho giá camera QR; tầng mạch (Raspberry Pi 5, STM32) đặt trên tấm mica ở nửa sau, dưới khay."),
  ...fig("3_1_cau_tao.png", "Hình 3.1: Cấu tạo AGV: khung nhôm hở, khay trắng có gờ đỏ, 2 xi lanh, pin, động cơ có hộp số", 16),
  ...fig("3_2_mat_truoc.png", "Hình 3.2: Mặt trước: xả khí thì khay nằm ngang; cấp khí 6 bar, cần 2 xi lanh đẩy 108 mm, khay lật sang phải 40°", 16),
  ...fig("3_3_gam.png", "Hình 3.3: Gầm xe: 2 bánh chủ động ở giữa, 2 bi đỡ trước và sau, camera đọc QR nhìn qua lỗ ở tâm sàn đỡ", 14),
  ...fig("3_4_tach_lop.png", "Hình 3.4: Hình tách lớp, từ dưới lên: gầm (bi đỡ, cảm biến hụt sàn) → sàn đỡ với pin, động cơ, khí nén, 2 xi lanh, camera và 2 bánh kéo ra hai bên → tầng mạch → khung nhôm → bản lề → khay. Linh kiện là khối minh hoạ đúng cỡ đề xuất", 16),
  H2("3.2. Tính toán động cơ bánh"),
  P("Lực kéo cần khi tăng tốc với khối lượng đầy tải m = 35 kg, gia tốc a = 0.8 m/s² và hệ số cản lăn C_rr = 0.015; mô-men mỗi bánh với bán kính r = 0.075 m:"),
  EQ("F = m·(a + C_rr·g) = 35 × (0.8 + 0.015 × 9.81) = 33.1 N;   τ_bánh = (F/2)·r = 16.6 × 0.075 = 1.24 N·m"),
  P("Ở 1.2 m/s, bánh quay 16 rad/s (153 vòng/phút). Chọn động cơ BLDC 24 V khoảng 100 W, mô-men định mức 0.35 N·m, 3 000 vòng/phút, qua hộp số 1:10 hiệu suất 0.85: mô-men ở bánh khoảng 3 N·m (hệ số an toàn 2.4 cho khe tấm sàn và va chạm nhẹ), tốc độ tối đa ở bánh 300 vòng/phút ứng với 2.3 m/s. Mô phỏng giới hạn mô-men bánh 3 N·m và 25 rad/s (1.9 m/s)."),
  H2("3.3. Giữ kiện trên khay khi chạy"),
  P("Kiện nằm trên khay nhờ ma sát (hệ số khoảng 0.5), nên gia tốc cho phép lớn nhất là µg = 4.9 m/s². Bộ điều khiển giới hạn 0.8 m/s² (dư 6 lần). Khi quay tại chỗ 2 rad/s, kiện lệch tâm 0.1 m chịu gia tốc hướng tâm 0.4 m/s², cũng an toàn."),
  H2("3.4. Tính toán cơ cấu lật khay"),
  P("Mô-men cần quanh bản lề khi nâng khay 2.5 kg và kiện 5 kg, cả hai có trọng tâm cách bản lề d = 0.24 m; cánh tay đòn của xi lanh là 0.158 m:"),
  EQ("M = g·(m_khay + m_kiện)·d = 9.81 × 7.5 × 0.24 = 17.7 N·m;   F_cần = M / 0.158 = 112 N"),
  P("Mỗi xi lanh Ø20 ở 6 bar cho lực F = p·A = 6·10⁵ × 3.14·10⁻⁴ = 188 N; 2 xi lanh cho 377 N, hệ số an toàn 3.4. Dùng 2 xi lanh ở 2 đầu thay cho 1 xi lanh ở giữa để nâng đều hai đầu khay: kiện nằm lệch về một đầu thì khay cũng không bị xoắn quanh trục dọc, gối bản lề chịu tải đều. Góc lật 40° lớn hơn góc ma sát arctan(0.5) = 26.6°, nên kiện tự trượt ra. Script sinh robot tự tính hành trình cần để đạt 40° từ vị trí hai chốt: 108 mm (xi lanh ISO 6432 hành trình 125 mm)."),
  table("Bảng 3.2: Thông số cơ cấu lật khay", ["Đại lượng", "Giá trị"], [
    ["Thời gian lật lên 40° (mô phỏng)", "≈ 0.26 s"],
    ["Thời gian hạ về ngang nhờ trọng lượng", "≈ 1.55 s (van tiết lưu hãm tốc)"],
    ["Thể tích 2 xi lanh mỗi lần lật", "68 cm³, tương đương 0.48 lít khí tự do ở 6 bar"],
    ["Khí tiêu thụ mỗi robot", "≈ 21 lít/giờ ở 45 lần đổ mỗi giờ"],
  ], [6, 4.8]),
  P("Vì khay chỉ đổ về bên phải, khi tới ô thả robot quay tại chỗ sao cho lỗ nằm bên phải rồi mới lật (Thuật toán 6.2)."),
);

// ------------------------------------------------------------------ CHƯƠNG 4
add(H1("CHƯƠNG 4. BỐ TRÍ CẢM BIẾN TRÊN ROBOT"),
  P("Robot mang 18 cảm biến thuộc 9 loại. Vị trí mỗi cảm biến được chọn theo hai câu hỏi: robot cần biết gì ở bước nào trong chu trình (Bảng 1.2), và chỗ nào trên thân nhìn thấy điều đó mà không bị khay, bánh hay cản va che. Các cảm biến đã được đưa vào mô hình MuJoCo (màu xanh dương trong ảnh), nên mô phỏng đọc được số đo của chúng."),
  H2("4.1. Nguyên tắc bố trí"),
  BUL("Khay chiếm hết mặt trên và lật sang phải, nên không đặt cảm biến nào trên nóc thân. Cảm biến nhìn ngang đặt ở mặt trước và mặt sau, trên cột nhôm giữa, ngay trên cản va, dưới mép khay (cao 0.14 m)."),
  BUL("Robot chạy cả tiến lẫn lùi (lùi ra khỏi máng và dock), nên cảm biến tránh vật cản có ở cả hai đầu."),
  BUL("Robot quay tại chỗ quanh tâm trục bánh, nên camera QR và IMU đặt đúng tâm đó: khi quay, mã QR không trượt khỏi khung hình, IMU không chịu gia tốc hướng tâm."),
  BUL("Gầm chỉ cao 35 mm: đặt camera sát gầm thì với góc nhìn 70° nó chỉ thấy 2 × 0.03 × tan35° = 42 mm, không chứa nổi mã 80 mm. Vì vậy camera gắn trên giá cao 115 mm, nhìn xuống qua lỗ ở tâm sàn đỡ, thấy 161 × 161 mm."),
  BUL("Sàn có 224 lỗ thủng, nên gầm có cảm biến hụt sàn ở 4 góc, nằm ngoài bánh và bi đỡ để thấy mép lỗ trước khi bánh tới."),
  BUL("Cảm biến an toàn (cản va, hụt sàn, ToF) nối thẳng vào STM32 để phanh trong vài ms, không qua máy tính nhúng."),
  H2("4.2. Bảng cảm biến"),
  P("Toạ độ tính từ tâm robot trên mặt sàn: x hướng tiến, y sang trái, z lên, đơn vị mm."),
  table("Bảng 4.1: Vị trí lắp và lý do bố trí từng cảm biến", ["Cảm biến", "SL", "Vị trí lắp (x, y, z)", "Hướng, vùng nhìn", "Bước", "Vì sao đặt ở đó"], [
    ["Camera global shutter OV9281 + đèn LED vòng", "1", "(0, 0, 115), trên giá ở tâm", "Nhìn thẳng xuống qua lỗ sàn, góc nhìn 70°, thấy 161 × 161 mm", "2, 5, 7", "Đúng tâm quay nên mã luôn ở giữa ảnh khi quay; thấy trọn mã khi robot lệch tâm ô tới 4 cm; có đèn riêng"],
    ["IMU BNO085", "1", "(0, 0, 147), trên giá camera", "–", "2, 5", "Trên trục quay, ít rung và ít nhiễu từ"],
    ["Encoder trong động cơ bánh", "2", "(0, ±150, 75)", "–", "2, 5", "Có sẵn trong động cơ; đo quãng đường giữa 2 mã QR"],
    ["ToF 8×8 vùng VL53L5CX", "2", "(±267, 0, 140), trước và sau", "Chúc xuống 5°, 45° × 45°, xa 1.2 m", "2, 4, 5", "Dưới khay nên không bị che kể cả khi khay lật; chúc 5° để thấy cả kiện thấp rơi trên đường; mặt sau cần vì robot lùi"],
    ["ToF tầm ngắn VL6180X (hụt sàn)", "4", "(±215, ±190, 26), 4 góc gầm", "Nhìn thẳng xuống", "Mọi bước", "Nằm ngoài bánh (y = 180) và bi đỡ (x = 190) nên thấy mép lỗ trước bánh; có sàn đo 26 mm"],
    ["ToF VL53L0X (có kiện)", "2", "Mặt trong gờ trái khay, x = ±130, cao 15 mm trên mặt khay", "Chiếu ngang khay sang mép phải", "3, 6", "Lắp trên khay nên lật theo khay; 2 tia phủ được kiện ngắn nằm lệch"],
    ["Công tắc từ (reed) trên xi lanh", "2", "Thân xi lanh trước, đầu rút và đầu đẩy", "–", "6", "2 xi lanh chung van, chạy cùng nhau nên đo 1 cây là đủ"],
    ["Công tắc khay hạ hết", "1", "Cột trên thanh nóc trái (0, 210, 210–290)", "Khay đè lên khi nằm ngang", "2, 6", "Mép trái nâng cao nhất khi lật, nên chỉ chạm khi khay về ngang hẳn; robot chỉ chạy khi công tắc đóng"],
    ["Cảm biến áp 0–10 bar", "1", "Trên bình khí 0.5 l", "–", "6", "Đo áp trước khi đổ; dưới 5 bar thì bật máy nén"],
    ["Công tắc hành trình cản va", "2", "Sau cản va trước và sau", "–", "Mọi bước", "Chạm là dừng"],
  ], [2.3, 0.6, 2.2, 2.2, 1.0, 3.3], { center: [1, 4] }),
  P("Ngoài cảm biến, mặt trước có 2 tiếp điểm sạc ngay dưới cản va (robot chạy thẳng vào dock), góc sau trên khung nóc có nút dừng khẩn, hai bên thân có dải đèn trạng thái. Trên bus I²C có 8 cảm biến ToF cùng địa chỉ mặc định; lúc khởi động STM32 dùng chân XSHUT bật lần lượt từng con để đặt địa chỉ riêng."),
  ...fig("4_1_cam_bien_truoc.png", "Hình 4.1: Bố trí cảm biến nhìn từ phía trước bên phải", 16),
  ...fig("4_2_cam_bien_sau.png", "Hình 4.2: Bố trí cảm biến nhìn từ phía sau", 16),
  ...fig("4_3_cam_bien_gam.png", "Hình 4.3: Gầm xe: 4 cảm biến hụt sàn ở 4 góc, nằm ngoài bánh và bi đỡ; camera QR có đèn LED vòng ở đúng tâm quay", 14),
  ...fig("4_4_bo_tri_2d.png", "Hình 4.4: Hình chiếu bằng (robot trong ô lưới 800 mm) và hình chiếu cạnh: vùng nhìn của 2 ToF và camera QR, độ cao lắp, tia hụt sàn", 16),
  H2("4.3. Kiểm tra trong mô phỏng"),
  table("Bảng 4.2: Số đo cảm biến trong mô phỏng", ["Trường hợp", "Số đo", "Kết luận"], [
    ["Hụt sàn, robot đứng trên sàn", "25–26 mm ở cả 4 góc", "Ngưỡng 60 mm đủ phân biệt sàn với lỗ"],
    ["ToF trước / sau, đường trống", "1.60 m (tia chạm sàn)", "Đúng như tính: 140 mm ÷ sin 5° = 1.6 m; chỉ xét vật gần hơn 1.2 m"],
    ["Có kiện, khay trống", "Không thấy gì", "–"],
    ["Có kiện, đặt 1 kiện 0.30 × 0.20 m giữa khay", "0.14 m ở cả 2 tia", "Báo có kiện khi 1 trong 2 tia dưới 0.45 m và chạm đúng kiện"],
    ["Có kiện, sau khi lật khay 40°", "Tia không chạm kiện (chạm sàn hoặc không thấy gì)", "Kiện đã ra hết, khay trống"],
    ["Camera QR, robot lệch tâm ô tới 3.5 cm, quay 0°, ±90°, 45°, 183°", "Vị trí sai ≤ 1 mm, hướng sai ≤ 0.2°", "Đọc mã đủ chính xác để dừng lệch ≤ 2 cm (Thuật toán 5.1)"],
    ["Camera QR, robot lệch 7 cm, hoặc lệch 3 cm và quay 30°", "Không thấy trọn mã", "Bỏ qua lần đọc, đi tiếp bằng encoder + IMU tới mã sau"],
  ], [3.8, 3.2, 3.8]),
  ...fig("4_5_camera_qr.png", "Hình 4.5: Camera QR: gầm xe nhìn từ dưới lên và ảnh camera thấy ở 8 vị trí, hướng khác nhau quanh tâm ô (tools/check_qr_cam.py)", 16),
);

// ------------------------------------------------------------------ CHƯƠNG 5
add(H1("CHƯƠNG 5. ROBOT – PHẦN ĐIỆN TỬ"),
  P("Mỗi robot chạy pin LiFePO4 8S2P 25.6 V 12 Ah, công suất trung bình khoảng 32 W, nên chạy được khoảng 7.7 giờ mỗi lần sạc (dùng 80% dung lượng). Máy tính nhúng Raspberry Pi 5 đọc mã QR và nói chuyện với máy chủ điều phối qua Wi-Fi; vi điều khiển STM32 lo động cơ, van khí và cảm biến. Các linh kiện dưới đây là đề xuất, sẽ chốt khi làm bản vẽ CAD."),
  H2("5.1. Linh kiện"),
  table("Bảng 5.1: Linh kiện điện tử đề xuất", ["Nhóm", "Linh kiện đề xuất", "Vai trò", "Giao tiếp"], [
    ["Nguồn", "Pin LiFePO4 8S2P: 16 cell 32700 (3.2 V, 6 Ah) + BMS 8S 20 A", "Nguồn chính 25.6 V 12 Ah, bảo vệ quá dòng / quá xả, cân bằng cell", "–"],
    ["Nguồn", "2 tiếp điểm sạc phía trước, sạc 29.2 V từ dock", "Nạp pin khi đậu vào dock", "–"],
    ["Nguồn", "Hạ áp 24 V → 5.1 V 5 A", "Cấp cho Raspberry Pi 5", "–"],
    ["Nguồn", "Hạ áp 24 V → 5 V 2 A", "Cấp cho STM32 và cảm biến", "–"],
    ["Máy tính", "Raspberry Pi 5 (4 GB)", "Đọc QR, tính vị trí, Wi-Fi tới máy chủ", "USB, UART, Wi-Fi"],
    ["Điều khiển", "STM32H743", "Điều khiển bánh, van khí, đọc cảm biến, dừng khẩn", "CAN, I²C, GPIO, ADC"],
    ["Dẫn động", "2 động cơ BLDC 24 V ~100 W có hộp số 1:10 + encoder, driver BLDC 2 kênh", "Chạy vi sai, đo quãng đường", "CAN"],
    ["Khí nén", "Máy nén khí mini 24 V + bình 0.5 lít + cảm biến áp 0–10 bar", "Giữ áp 6–7 bar", "MOSFET, ADC"],
    ["Khí nén", "1 van điện từ 3/2 thường đóng 24 V + 2 van tiết lưu một chiều", "Cấp khí cho cả 2 xi lanh, xả khí cho khay hạ êm", "MOSFET"],
    ["Khí nén", "2 xi lanh ISO 6432 Ø20 hành trình 125 mm, dùng 1 phía", "Lật khay 40°", "–"],
    ["Cảm biến", "Camera global shutter (đầu OV9281) + đèn LED vòng", "Đọc mã QR mỗi ô", "USB"],
    ["Cảm biến", "2 ToF 8×8 vùng VL53L5CX; 4 ToF VL6180X hụt sàn; 2 ToF VL53L0X có kiện", "Vật cản trước / sau, mép lỗ, kiện trên khay", "I²C"],
    ["Cảm biến", "IMU BNO085", "Góc quay giữa 2 lần đọc QR", "I²C"],
    ["Cảm biến", "2 công tắc cản va, 1 công tắc khay hạ hết, 2 công tắc từ trên xi lanh", "Dừng khẩn, xác nhận khay lật đủ / về ngang", "GPIO"],
  ], [1.5, 4.1, 3.6, 1.6]),
  H2("5.2. Nguyên tắc định vị"),
  P("Camera dưới gầm đọc mã QR khi robot đi qua tâm mỗi ô, cho vị trí và hướng sai số vài mm. Giữa hai mã, encoder bánh và IMU ước lượng quãng đường; sai số chỉ tích luỹ trong 0.8 m rồi về 0 ở mã tiếp theo. Robot không cần lidar vì sàn là khu kín và việc tránh nhau do máy chủ khoá ô. Cách tìm mã trong ảnh và suy ra vị trí robot ở Thuật toán 5.1."),
  ...algo("Thuật toán 5.1: Đọc mã QR từ ảnh camera gầm, suy ra vị trí và hướng robot",
    "sim/qr.py – QrReader.read(), pose_from_fix(); kiểm tra: tools/check_qr_cam.py", "new",
    "trong mô phỏng hiện tại, controller/agv.py vẫn lấy vị trí từ MuJoCo; bộ đọc này dùng để kiểm chứng camera",
    ["Vào: ảnh xám 128 × 128 từ camera gầm; cạnh mã a = 80 mm; camera cao h = 115 mm, góc nhìn 70°",
      "1  lo, hi ← độ sáng ở phân vị 3% và 97% của ảnh",
      "2  nếu hi − lo < 60: KHÔNG THẤY MÃ                  ▹ ảnh đều màu",
      "3  vùng tối ← các điểm ảnh có độ sáng < (lo + hi) / 2",
      "4  nếu vùng tối chạm mép ảnh: KHÔNG THẤY MÃ        ▹ chưa thấy trọn mã",
      "5  s ← 2·h·tan(35°) / 128                          ▹ 1.26 mm mỗi điểm ảnh",
      "6  nếu diện tích vùng tối · s² ∉ [0.6; 1.4] · a²: KHÔNG THẤY MÃ",
      "7  (u, v) ← trọng tâm vùng tối",
      "8  dx ← (u − 63.5)·s;   dy ← −(v − 63.5)·s         ▹ tâm mã so với tâm robot",
      "9  θ ← ¼ · atan2(Σ|∇I|·sin 4φ, Σ|∇I|·cos 4φ)        ▹ φ: hướng gradient; ×4 gộp 4 cạnh",
      "10 ψ ← ψ_IMU + wrap90(−θ − ψ_IMU)                   ▹ chọn hướng gần IMU nhất trong 4 khả năng",
      "11 vị trí robot ← tâm ô − R(ψ) · (dx, dy)"]),
  H2("5.3. An toàn"),
  BUL("Chạm cản va, ToF thấy vật cản dưới 0.3 m, cảm biến hụt sàn đo xa hơn 6 cm, hoặc mất Wi-Fi quá 1 s: STM32 phanh ngay, không chờ Pi."),
  BUL("Van khí thường đóng: mất điện thì xả khí, khay tự hạ về ngang."),
  BUL("Cầu chì chính 15 A sau pin; mỗi nhánh tải có cầu chì riêng; nút dừng khẩn cắt nguồn động cơ."),
  H2("5.4. Ngân sách công suất"),
  table("Bảng 5.2: Ngân sách công suất của một robot", ["Tải", "Trung bình (W)", "Đỉnh (W)"], [
    ["2 động cơ bánh + driver", "15", "80"],
    ["Raspberry Pi 5 + camera + đèn", "11", "20"],
    ["STM32 + cảm biến", "2", "3"],
    ["Máy nén khí (chạy khoảng 1–2 phút mỗi giờ)", "1", "60"],
    ["Van điện từ", "< 1", "3"],
    ["Driver nghỉ, hao hụt hạ áp", "3", "10"],
    ["**Tổng**", "**≈ 32**", "**≈ 176 (7.3 A ở 24 V)**"],
  ], [6.5, 2.0, 2.3], { center: [1, 2] }),
  P("Pin 25.6 V × 12 Ah = 307 Wh; dùng 80% thì 246 Wh ÷ 32 W ≈ 7.7 giờ, đủ một ca. Khí tiêu thụ khoảng 21 lít/giờ nên máy nén mini chỉ chạy 1–2 phút mỗi giờ."),
  ...fig("5_1_nguon.png", "Hình 5.1: Pin 24 V cấp thẳng cho tải lớn, hai mạch hạ áp cấp 5 V cho phần điều khiển", 16),
  P("Động cơ, máy nén và van lấy điện thẳng từ thanh 24 V; Pi 5 và STM32 có mạch hạ áp riêng nên sụt áp khi động cơ tăng tốc không làm khởi động lại máy tính."),
  ...fig("5_2_dieu_khien.png", "Hình 5.2: Máy chủ ra lệnh theo ô qua Wi-Fi; STM32 tự phanh khi va chạm, không chờ Pi", 16),
  P("Pi 5 lo phần cần mạng và hình ảnh; STM32 giữ các vòng an toàn phải phản ứng trong vài ms."),
);

// ------------------------------------------------------------------ CHƯƠNG 6
add(H1("CHƯƠNG 6. PHẦN MỀM VÀ THUẬT TOÁN"),
  P("Máy chủ điều phối quyết định mọi thứ ở tầm đội: nhận đơn, giao việc, lập đường, khoá ô, gỡ kẹt, mở cửa trạm nhận hàng. Robot chỉ làm việc ở tầm ô: chạy tới ô được phép, báo vị trí, lật khay khi được lệnh. Hình 6.1 cho thấy các tầng và file code tương ứng; Hình 6.2 là vòng đời một robot."),
  P("**Cách đọc chương này:** mỗi thuật toán đặt trong một khung xanh có số hiệu (Thuật toán 6.x), ghi rõ hàm trong repo và kết quả đối chiếu với code: ✔ khớp code; ✎ đã sửa theo code vì bản báo cáo trước viết khác; ✚ mới thêm. Danh sách đầy đủ ở Danh mục thuật toán; các điểm đã sửa so với bản trước tổng hợp ở Phụ lục A."),
  ...fig("6_2_cac_tang.png", "Hình 6.1: Các tầng của phần mềm điều phối và file code tương ứng", 15),
  H2("6.1. Điều khiển một robot"),
  P("Bộ điều khiển một robot nhận hàng đợi lệnh goto (chạy tới điểm), face (quay tại chỗ), face_right_to (quay cho điểm nằm bên phải), tilt / level (lật / hạ khay), wait; mỗi chu kỳ 40 ms tính vận tốc hai bánh."),
  ...algo("Thuật toán 6.1: Chạy tới một điểm, bám đoạn thẳng", "controller/agv.py – AgvController.update(), lệnh goto", "ok",
    "bổ sung chi tiết: phanh hẳn khi lệch hướng > 10°, chạy lùi khi đích ngay sau lưng và gần hơn 1 m",
    ["Vào: điểm đầu S (đích lệnh goto trước hoặc vị trí hiện tại), đích G;",
      "     vị trí P, hướng ψ của robot",
      "1  u ← (G − S) / |G − S|;   ψ_đoạn ← góc của u",
      "2  d ← (G − P) · u                          ▹ quãng còn lại dọc đoạn thẳng",
      "3  e ← lệch ngang của P so với đoạn (dương: lệch sang trái)",
      "4  nếu d < 2 cm: XONG",
      "5  lùi ← |ψ_đoạn − ψ| > 150° và |G − S| < 1 m   ▹ ví dụ lùi ra khỏi gầm máng",
      "6  nếu |sai lệch hướng| > 10°:",
      "       phanh tới v < 0.05 m/s rồi quay tại chỗ: ω ← 3 · sai lệch (|ω| ≤ 2 rad/s)",
      "7  ngược lại:",
      "       v* ← min(1.2, √(2 · 0.8 · (d − 1 cm)))         ▹ đường cong phanh",
      "       ω ← 4 · (ψ_đoạn − atan(1.5·e) − ψ)  (|ω| ≤ 2 rad/s)",
      "       nếu lùi: v* ← −min(0.3, v*)",
      "8  v ← v + chặn(v* − v, ±0.8 · Δt)              ▹ gia tốc ≤ 0.8 m/s²: kiện không trượt",
      "9  ω_trái ← (v − 0.18·ω) / 0.075;   ω_phải ← (v + 0.18·ω) / 0.075"]),
  ...algo("Thuật toán 6.2: Đổ hàng ở ô cạnh lỗ", "sim/dispatch.py – Dispatcher.step() (to_drop → dropping); controller/agv.py – face_right_to, tilt, level", "fix",
    "bản trước thiếu bước tiến 10 cm về phía lỗ và giới hạn thời gian giữ ô cạnh lỗ",
    ["Vào: tâm ô dừng đổ c, tâm lỗ đích h",
      "1  goto(c + 0.10 · (h − c) / |h − c|)        ▹ tiến 10 cm về phía lỗ, robot vẫn gọn trong ô",
      "2  quay tại chỗ tới ψ = atan2(h_x − x, −(h_y − y))     ▹ lỗ nằm bên PHẢI robot; sai ≤ 2°",
      "3  chờ 0.15 s",
      "4  mở van: áp 6 bar cho cả 2 xi lanh, tới khi góc khay > 36°",
      "       (công tắc từ đầu đẩy) hoặc quá 3 s",
      "5  chờ 0.5 s                                  ▹ kiện trượt ra",
      "6  xả khí: áp 0, chờ tới khi góc khay < 1° (công tắc khay hạ hết)",
      "7  ô cạnh lỗ chỉ được giữ 8 bước (6.4 s) cho việc đổ; xong thì nhận việc mới ngay"]),
  H2("6.2. Tầng 1 – luật giao thông một chiều"),
  table("Bảng 6.1: Luật giao thông một chiều", ["Khu vực", "Luật"], [
    ["Trục chính", "3 hàng trên chạy sang Đông, 3 hàng dưới chạy sang Tây; đổi hàng theo chiều dọc tự do"],
    ["Cột lỗ", "Làn thứ 2 chỉ đi vào, làn thứ 3 chỉ đi ra; 2 làn sát lỗ không đi dọc, chỉ rẽ ngang vào để đổ hàng"],
    ["Khu nhận hàng", "8 dãy lẻ (N01, N03, …, N15) chỉ đi lên; 7 dãy chẵn (N02, N04, …, N14) chỉ đi xuống trục chính; hành lang ngang ngay dưới ô nhận hàng đi ngang tự do"],
    ["Ô nhận hàng", "Chỉ vào khi đó là đích, từ hàng ngay dưới; chỉ ra bằng cách lùi; không đi xuyên qua"],
    ["Khu sạc", "Lối thứ 2 chỉ đi xa trục chính, lối thứ 3 chỉ đi về trục chính; ô sạc chỉ vào / ra theo chiều ngang"],
  ], [2.4, 8.4]),
  P("Luật một chiều loại bỏ trường hợp hai robot đối đầu trên cùng một ô, kiểu kẹt khó gỡ nhất. Bố trí khu nhận hàng xen kẽ lên / xuống giúp robot có kiện chỉ phải đi ngang 1 ô là có lối xuống trục chính."),
  ...algo("Thuật toán 6.3: Kiểm tra một bước đi có đúng luật không", "sim/traffic.py – Rules.allowed(a, b)", "fix",
    "bản trước ghi khu nhận hàng 13 dãy đi lên, chỉ 2 dãy mép đi xuống",
    ["Vào: ô a, ô b kề nhau. Ra: được đi từ a sang b hay không",
      "1  nếu a hoặc b không phải sàn chạy được: KHÔNG",
      "2  nếu đi ngang (cùng hàng):",
      "      nếu a hoặc b là ô nhận hàng: KHÔNG",
      "      nếu a, b cùng thuộc trục chính: chỉ đúng chiều của hàng (trên: Đông, dưới: Tây)",
      "      còn lại: ĐƯỢC        ▹ hành lang, rẽ vào ô dừng đổ, vào ô sạc",
      "3  đi dọc:",
      "      nếu a hoặc b là ô nhận hàng: ĐƯỢC          ▹ vào từ hàng dưới, ra bằng cách lùi",
      "      ô thuộc cột lỗ: làn sát lỗ cấm đi dọc; làn vào chỉ đi xa trục;",
      "                      làn ra chỉ đi về trục",
      "      ô thuộc khu nhận hàng: dãy lẻ chỉ đi lên; dãy chẵn chỉ đi xuống",
      "      ô thuộc khu sạc: ô sạc cấm đi dọc; lối 2 chỉ đi xa trục; lối 3 chỉ về trục",
      "      vi phạm một điều: KHÔNG; còn lại: ĐƯỢC"]),
  H2("6.3. Tầng 2 – Windowed Cooperative A* (WHCA*)"),
  P("Mỗi robot tìm đường trên trạng thái (ô, hướng, thời điểm). Một bước thời gian là 0.8 s, đủ chạy qua một ô."),
  table("Bảng 6.2: Các hành động của A* và chi phí", ["Hành động", "Chi phí (bước)", "Ô bị chiếm"], [
    ["Chạy tới 1 ô (đúng luật)", "1", "Ô mới"],
    ["Quay 90° tại chỗ", "2", "Ô hiện tại"],
    ["Lùi 1 ô (từ ô nhận hàng hoặc ô sạc)", "3", "Cả 2 ô"],
    ["Đứng chờ (chỉ trong cửa sổ 15 bước)", "1", "Ô hiện tại"],
  ], [6, 2.2, 2.6], { center: [1] }),
  ...algo("Thuật toán 6.4: Lập đường cho một robot – Windowed Cooperative A*", "sim/traffic.py – Traffic.plan(), Traffic.h(), Traffic.commit()", "ok",
    "bổ sung: bỏ đích có robot khác đỗ, chống đổi chỗ, cắt tỉa chờ quá 30 bước, giới hạn 40 000 trạng thái",
    ["Vào: robot r, ô xuất phát s, hướng h0, đích g, thời điểm t0",
      "1  H ← BFS ngược từ g theo luật một chiều (lưu sẵn cho mỗi đích)    ▹ ước lượng còn lại",
      "2  nếu g đang có robot khác đỗ không thời hạn: THẤT BẠI",
      "3  T_w ← t0 + 15                                 ▹ cửa sổ hợp tác ≈ 12 s",
      "4  OPEN ← {(s, h0, t0)} với f = H(s)",
      "5  lặp tới khi OPEN rỗng hoặc đã mở 40 000 trạng thái:",
      "      lấy (c, h, t) có f nhỏ nhất (bằng nhau: ưu tiên đi xa hơn)",
      "      nếu c = g và không robot khác giữ g sau t (trong cửa sổ): trả về đường đi",
      "      sinh con: chờ (c, h, t+1) nếu t < T_w; quay ±90° (c, h±1, t+2);",
      "                tiến (c', h, t+1) nếu đúng luật, vào ô nhận hàng chỉ khi c' = g;",
      "                lùi (c', h, t+3) nếu đang ở ô nhận hàng hoặc ô sạc",
      "      bỏ con nếu: (ô, thời điểm) đã bị robot khác giữ, ô có robot khác đang đỗ,",
      "                  hai robot đổi chỗ cho nhau trong cùng bước,",
      "                  tới cùng (ô, hướng) muộn hơn lần sớm nhất quá 30 bước",
      "      sau T_w: gộp trạng thái theo (ô, hướng) → phần xa chạy như A* thường",
      "6  commit: ghi các cặp (ô, thời điểm) vào bảng giữ chỗ; ô đích giữ thêm 'stay' bước"]),
  P("Bảng giữ chỗ: robot lập xong kế hoạch thì ghi các cặp (ô, thời điểm) vào bảng; robot sau tránh các cặp đó, kể cả hai robot đổi chỗ cho nhau. Chỉ tránh chỗ đã giữ trong 15 bước tới (khoảng 12 s); xa hơn chỉ theo luật, nên mỗi lần lập kế hoạch mất vài chục ms."),
  H2("6.4. Tầng 3 – thi hành an toàn và gỡ kẹt"),
  ...algo("Thuật toán 6.5: Khoá ô khi chạy và chạy liền mạch", "sim/traffic.py – Traffic.advance(); sim/dispatch.py – Dispatcher.drive()", "fix",
    "thêm luật không khoá lối vào ô cụt khi robot khác còn trong đó",
    ["Mỗi chu kỳ, với mỗi robot r có chuỗi ô c0, c1, …, cn theo kế hoạch:",
      "1  cập nhật ô r đã vào theo vị trí thật",
      "2  nhả ô phía sau khi tâm robot cách tâm ô ≥ 0.66 m (nửa ô + nửa thân + dư)",
      "3  khoá thêm ô phía trước, tối đa 3 ô, theo thứ tự:",
      "      dừng nếu ô đã bị robot khác khoá               ▹ ai tới trước khoá trước",
      "      dừng nếu ô kế tiếp là lối vào ô cụt cuối đường (ô cạnh lỗ, ô nhận hàng, ô sạc)",
      "           mà robot khác còn ở trong ô cụt đó",
      "           ▹ lối vào là đường ra duy nhất của robot kia",
      "4  goto tới ô đã khoá xa nhất trên cùng một đoạn thẳng",
      "5  đang chạy cùng hướng, ô mới khoá nằm tiếp trên đường: kéo dài đích,",
      "       không dừng ở từng ô"]),
  ...algo("Thuật toán 6.6: Phát hiện và gỡ kẹt", "sim/dispatch.py – Dispatcher.resolve(); sim/traffic.py – waits_for()", "ok", "",
    ["Mỗi 0.5 s:",
      "1  dựng đồ thị chờ: r → q nếu ô kế tiếp của r đang do q khoá",
      "2  kẹt ← các robot nằm trên một vòng (dò tối đa 40 cạnh) + robot chờ quá 8 s",
      "3  với mỗi robot kẹt (cả đội ≤ 3 lần lập kế hoạch / chu kỳ; mỗi robot ≤ 1 lần / 5 s):",
      "      lập lại đường tới đích cũ, coi mọi ô đang bị robot khác khoá",
      "      là bị chặn trong 15 bước tới",
      "      giới hạn 6 000 trạng thái để không làm chậm cả đội"]),
  P("Hai robot không bao giờ chung một ô dù chạy nhanh hay chậm hơn kế hoạch, vì robot chỉ được vào ô đã khoá cho mình."),
  H2("6.5. Đơn hàng, giao việc và trạm nhận hàng"),
  P("Mỗi kiện là một đơn có sẵn địa chỉ đích (một trong 224 lỗ) ngay khi vào hệ thống, giống mã vạch quét ở đầu băng. Robot nhận kiện là biết ngay ô cần tới."),
  ...algo("Thuật toán 6.7: Sinh dòng đơn hàng về 15 băng", "sim/orders.py – Orders.step()", "new",
    "bản trước dùng lỗ đích ngẫu nhiên, kiện về đều các băng",
    ["Tham số: λ = 1 800 đơn/giờ cho cả 15 băng",
      "1  mỗi băng ℓ có tỉ trọng w_ℓ ~ lognormal(0; 0.5): λ_ℓ = λ·w_ℓ / Σw",
      "                                   ▹ có băng đông, có băng vắng",
      "2  mỗi lỗ k có xác suất p_k ~ lognormal(0; 0.8)        ▹ vài địa chỉ nhiều kiện hơn hẳn",
      "3  mỗi băng lúc chạy lúc ngừng: ngừng 40–120 s, chiếm khoảng 20% thời gian",
      "4  mỗi bước Δt, băng đang chạy sinh 1 đơn với xác suất λ_ℓ / 0.8 · Δt;",
      "       đơn mang sẵn lỗ đích k",
      "5  đơn chưa lên được băng (băng đầy) nằm chờ trong hàng đợi của băng đó"]),
  ...algo("Thuật toán 6.8: Cấp kiện lên băng và băng tải tích luỹ", "sim/dispatch.py – Feeder.step(); sim/conveyor.py – Conveyors.drive(), infeed_clear()", "new", "",
    ["Cấp kiện, mỗi chu kỳ, với mỗi băng ℓ:",
      "1  nếu ℓ có đơn chờ, còn kiện dự trữ, đã quá 1 s từ lần cấp trước,",
      "   trên băng / máng < 3 kiện",
      "   và 0.8 m đầu băng trống: đặt 1 kiện lên đầu băng, gắn với đơn cũ nhất",
      "Băng tích luỹ theo vùng, các kiện trên băng xếp từ máng ra:",
      "2  kiện đầu chạy khi máng trống, cửa đóng và đã đóng quá 1.5 s",
      "3  kiện sau chạy khi kiện trước đang chạy hoặc cách ≥ 0.75 m; không thì đứng yên",
      "4  kiện vào bao được 2 s: ghi nhận đơn xong (đúng / sai bao), thu kiện về kho dự trữ"]),
  ...algo("Thuật toán 6.9: Giao việc theo đơn", "sim/dispatch.py – Dispatcher.assign(), release()", "fix",
    "bản trước gọi robot tới mọi chỗ trống của dãy, không xét dãy có đơn hay không",
    ["Mỗi chu kỳ điều phối (40 ms):",
      "1  rảnh ← robot vừa đổ xong, hoặc đang về / đã ở dock mà đứng yên ở tâm ô",
      "2  với mỗi dãy ℓ: số kiện(ℓ) ← kiện trên băng / máng + đơn đang chờ",
      "      sức chứa(ℓ) ← 2 nếu dãy đi lên (ô nhận hàng + chỗ chờ), 1 nếu dãy đi xuống",
      "      ℓ cần robot nếu min(số kiện, sức chứa) > số robot đã gán cho ℓ",
      "3  xếp các dãy cần robot theo thời điểm đến của đơn cũ nhất (chờ lâu nhất trước)",
      "4  với mỗi dãy (cả đội tối đa 3 lần lập đường mỗi chu kỳ):",
      "      chỗ ← ô nhận hàng nếu trống, không thì chỗ chờ",
      "      có robot rảnh đứng sẵn ở chỗ đó: nhận luôn",
      "      ngược lại: robot rảnh gần nhất (khoảng cách theo luật một chiều),",
      "                 lập đường bằng Thuật toán 6.4",
      "      lập hỏng: robot đó nghỉ 2 s cho robot khác thử",
      "5  robot rảnh còn lại (1 robot mỗi chu kỳ): về dock (A* rộng tới 150 000 trạng thái)",
      "6  robot đã gán mà dãy hết đơn quá 5 s: thả ra thành rảnh"]),
  ...algo("Thuật toán 6.10: Trạm nhận hàng và nhận kiện", "sim/station.py – Stations.step(); sim/dispatch.py – parcel_on(), Dispatcher.step() (loading)", "ok",
    "bổ sung: nhận biết có kiện bằng 2 tia ToF và chạm đúng kiện, không đoán theo khoảng cách",
    ["Trạm, mỗi dãy:",
      "1  mở cửa máng khi: có kiện chờ ở cửa, robot đứng yên ở ô nhận hàng, khay trống",
      "2  giữ cửa mở tới khi không còn robot nào trong ô nhận hàng rồi mới đóng",
      "3  băng của dãy dừng khi cửa mở và thêm 1.5 s sau khi đóng",
      "Robot ở ô nhận hàng:",
      "4  có kiện ← 1 trong 2 tia ToF trên gờ trái chạm một kiện ở gần hơn 0.45 m",
      "5  có kiện quá 1 s: đọc lỗ đích của đơn, lập đường tới ô cạnh lỗ",
      "       (giữ ô đích 6.4 s), rời ô nhận hàng",
      "      lập hỏng (ô cạnh lỗ đang bận): thử lại sau 1 s",
      "6  robot ở chỗ chờ tiến lên ô nhận hàng ngay khi ô trống"]),
  ...fig("6_1_vong_doi.png", "Hình 6.2: Vòng đời một robot: vừa đổ hàng xong nhận ngay việc mới, chỉ về dock khi không dãy nào cần", 16),
  P("Hai ô màu nhấn là hai lúc robot làm việc với kiện; các ô còn lại là di chuyển do Tầng 2 và Tầng 3 điều khiển (Hình 6.1)."),
);

// ------------------------------------------------------------------ CHƯƠNG 7
add(H1("CHƯƠNG 7. MÔ PHỎNG VÀ KẾT QUẢ"),
  P("Từng bộ phận đã chạy đúng trong mô phỏng: kiện đi từ băng tải vào khay, robot chở tới lỗ và đổ trúng bao, cả đội 40 robot chạy liên tục không va chạm. Với đơn hàng có địa chỉ đích, giao việc theo đơn và khu nhận hàng xen kẽ, năng suất cả đội đạt khoảng 850 kiện/giờ, cao hơn nhiều so với 200–585 kiện/giờ của bản trước nhưng vẫn thấp hơn mục tiêu 2 000."),
  H2("7.1. Môi trường mô phỏng"),
  table("Bảng 7.1: Công cụ mô phỏng", ["Thành phần", "Công cụ"], [
    ["Vật lý", "MuJoCo (≥ 3.2; đã chạy với 4.2), bước 4 ms, bộ tích phân implicitfast"],
    ["Kho, robot", "Sinh tự động từ 2 file cấu hình YAML (config/warehouse.yaml, config/robot.yaml)"],
    ["Xi lanh khí nén", "Actuator kiểu cylinder: điều khiển bằng áp suất, có trễ nạp khí 0.08 s; 2 xi lanh chung 1 lệnh van"],
    ["Cơ cấu lật khay", "2 cơ cấu khép kín: thân xi lanh quay quanh chốt đáy, cần trượt, đầu cần nối khay (equality connect)"],
    ["Băng tải", "Kéo kiện bằng cách đặt vận tốc cho kiện nằm trên mặt băng, tích luỹ theo vùng"],
    ["Hiển thị", "Cửa sổ MuJoCo; ROS 2 Humble + RViz qua gói sorting_bridge (bản đồ, mô hình kho, TF robot)"],
  ], [2.6, 8.2]),
  P("Với 40 robot, mô phỏng chạy khoảng 2.2 lần thời gian thực (8 phút mô phỏng mất 3.7 phút) khi tắt tính cảm biến tự động và chỉ đọc cảm biến khi cần."),
  H2("7.2. Kết quả từng bài thử"),
  table("Bảng 7.2: Kết quả các bài thử riêng lẻ", ["Bài thử", "Kết quả", "Chạy lại ở bản này"], [
    ["Thả kiện lên lỗ, lên sàn, lên băng", "Kiện trên lỗ rơi vào bao; trên sàn và trên băng nằm yên", "– (giữ kết quả bản trước)"],
    ["2 xi lanh khí nén 6 bar", "Khay lật tới 40° sau 0.26 s; xả khí thì hạ về ngang sau 1.55 s", "✔"],
    ["Khu nhận hàng, 3 robot xếp hàng ở 1 dãy", "3 chu trình nhả kiện, cả 3 kiện nằm trên khay, không kiện nào rơi", "– (giữ kết quả bản trước)"],
    ["1 robot đổ hàng H005", "Kiện rơi đúng bao; robot cách ô thả 1.6 cm; khay nghiêng tối đa 41.7°", "✔ (tools/test_agv.py)"],
    ["Camera QR đọc mã ở 8 vị trí / hướng", "Sai ≤ 1 mm, ≤ 0.2°; báo đúng 2 trường hợp mã ra ngoài khung", "✔ (tools/check_qr_cam.py)"],
    ["Lập kế hoạch cùng lúc cho 40 robot ở giây 0", "38/40 robot có kế hoạch, không trùng (ô, thời điểm) nào; 2 robot còn lại tự thử lại ở chu kỳ sau", "– (giữ kết quả bản trước)"],
    ["Cầu nối ROS 2", "TF phát đều 50 Hz; lệnh goal_cell đưa R01 từ dock tới đúng ô nhận hàng N01", "– (giữ kết quả bản trước)"],
  ], [3.4, 5.0, 2.4]),
  H2("7.3. Một vòng giao hàng trọn vẹn (40 robot trong kho, R01 chạy)"),
  table("Bảng 7.3: Thời gian từng chặng của một vòng giao hàng (R01)", ["Chặng", "Thời gian (s)"], [
    ["Dock → ô nhận hàng N01", "39.9"],
    ["Chờ kiện rơi vào khay", "1.0"],
    ["Lùi ra khỏi gầm máng → ô cạnh lỗ H109", "44.3"],
    ["Quay cho lỗ bên phải, lật khay", "3.2"],
    ["Về dock", "29.3"],
  ], [8, 2.8], { center: [1] }),
  P("Kiện vào đúng bao H109, robot về dock lệch 1.9 cm (tools/test_fleet.py)."),
  H2("7.4. Cả đội 40 robot làm việc liên tục"),
  table("Bảng 7.4: Kết quả chạy cả đội 40 robot", ["Lần chạy", "Thời gian mô phỏng", "Kiện vào bao", "Năng suất ổn định", "Tâm 2 robot gần nhất"], [
    ["Bản trước, trước khi sửa heuristic ô xuất phát", "6 phút", "45", "585 kiện/giờ", "0.75 m"],
    ["Bản trước, sau khi sửa", "8 phút", "27 (44 chuyến đổ)", "200 kiện/giờ", "0.75 m"],
    ["**Bản này**: đơn hàng 1 800 đơn/giờ, giao việc theo đơn, khu nhận hàng xen kẽ, băng tích luỹ", "8 phút", "89 (90 chuyến đổ)", "**850 kiện/giờ**", "0.73 m"],
  ], [4.4, 1.6, 1.8, 1.6, 1.4], { center: [1, 2, 3, 4] }),
  P("Không có va chạm: thân robot 0.50 × 0.44 m nên tâm phải gần dưới khoảng 0.45 m mới chạm nhau. Gần như mọi chuyến đổ đều vào bao (89/90); trong các đơn đã giao xong sau phút thứ 2, 38/39 đơn vào đúng bao đích. Năng suất tăng hơn 4 lần so với bản trước nhờ:"),
  BUL("Giao việc theo đơn: chỉ gọi robot tới dãy đang có kiện, dãy có đơn chờ lâu nhất trước (Thuật toán 6.9)."),
  BUL("Khu nhận hàng xen kẽ: robot có kiện chỉ đi ngang 1 ô là có lối xuống, hết tắc ở 2 lối ra mép như bản trước."),
  BUL("Băng tải tích luỹ và cấp kiện theo đơn: kiện luôn sẵn ở cửa máng khi robot tới (Thuật toán 6.8)."),
  BUL("Robot dừng lệch 10 cm về phía lỗ rồi mới lật khay, kiện ít rơi hụt lên viền lỗ (Thuật toán 6.2)."),
  P("Năng suất vẫn chưa theo kịp 1 800 đơn/giờ đổ về: đơn chờ trung bình 136 s mới lên robot (90% dưới 239 s), cuối buổi còn 88 đơn chưa lên băng, dồn ở vài băng đông (N02, N09, N11). 68/470 lần lập kế hoạch không thành (14%), robot phải đứng chờ thử lại."),
  ...fig("7_1_doi_40.png", "Hình 7.1: Toàn cảnh kho với 40 robot ở khu sạc và 15 băng tải ở mép Bắc", 15),
  ...fig("7_2_nhan_hang.png", "Hình 7.2: Khu nhận hàng khi cả đội làm việc: robot nhận kiện dưới máng, robot có kiện lùi ra hành lang, robot sau xếp hàng chờ", 15),
  ...fig("7_3_lat_khay.png", "Hình 7.3: Robot đứng cạnh lỗ, lật khay 40° đổ kiện xuống bao", 15),
  ...fig("7_4_doi_dang_chay.png", "Hình 7.4: Cả đội đang làm việc: robot chở kiện chạy trên trục chính trắng, rẽ vào các làn đỏ nhạt để đổ hàng xuống lỗ", 15),
);

// ------------------------------------------------------------------ CHƯƠNG 8
add(H1("CHƯƠNG 8. KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN"),
  P("Hệ thống đã có đủ các phần và từng phần chạy đúng trong mô phỏng: kho phân loại 224 địa chỉ, robot vi sai khung nhôm khay lật bằng 2 xi lanh khí nén, khu nhận hàng tự động với băng tải tích luỹ, dòng đơn hàng có địa chỉ đích, và bộ điều phối 3 tầng giúp 40 robot chạy cùng lúc không va chạm. Năng suất đạt khoảng 850 kiện/giờ, gần một nửa mục tiêu 2 000."),
  H2("8.1. Việc tiếp theo"),
  BUL("Tăng năng suất: giảm số lần lập kế hoạch thất bại (lập lại theo chu kỳ cho cả đội, ưu tiên robot đang chở hàng); chia lại tải cho các băng đông; thử 45–50 robot như ước tính ở mục 1.5."),
  BUL("Đưa định vị bằng camera QR (Thuật toán 5.1) vào vòng điều khiển, thay cho vị trí lấy thẳng từ mô phỏng; thêm sai số encoder / IMU để thử trường hợp mất mã."),
  BUL("Chạy dài 30–60 phút với 20, 30, 40 robot để có đường năng suất theo số robot."),
  BUL("Thêm mô hình pin: robot tự về dock khi pin dưới 30%."),
  BUL("Đưa bộ điều phối vào cầu nối ROS 2 để xem cả đội làm việc trên RViz; thêm lệnh lật khay qua ROS 2."),
  BUL("Hoàn thiện bản vẽ chi tiết khung nhôm trên FreeCAD, xuất STL đưa vào mô phỏng làm hình hiển thị (hướng dẫn: docs/huong_dan_freecad), cập nhật lại thông số trong config/robot.yaml."),
  P("Mã nguồn: github.com/hungnq676/sorting-robot-sim (bản gốc của nhóm); các thay đổi của bản báo cáo này nằm ở bản fork github.com/duonghieuk56yd1-ai/sorting-robot-sim, nhánh claude/laughing-davinci-dkoxvu."),
);

// ------------------------------------------------------------------ PHỤ LỤC
add(H1("PHỤ LỤC A. ĐỐI CHIẾU VỚI BẢN BÁO CÁO TRƯỚC"),
  P("Bảng dưới liệt kê các chỗ bản báo cáo trước (bản PDF) viết khác với code hiện tại trong repo, và các thay đổi thiết kế robot theo bản vẽ FreeCAD của nhóm. Người sửa bản sau có thể dò theo bảng này."),
  table("Bảng A.1: Các điểm đã sửa so với bản báo cáo trước", ["Mục", "Bản trước (PDF)", "Bản này (theo repo)"], [
    ["Khu nhận hàng (2.1, 6.2)", "13 dãy giữa chỉ đi lên, 2 dãy mép N01, N15 là lối xuống", "8 dãy lẻ đi lên, 7 dãy chẵn đi xuống, xen kẽ; robot có kiện đi ngang 1 ô là có lối xuống"],
    ["Đơn hàng (6.5)", "Không có; lỗ đích ngẫu nhiên", "Đơn có sẵn lỗ đích; băng đông / vắng, có lúc ngừng; địa chỉ không đều (Thuật toán 6.7)"],
    ["Giao việc (6.5)", "Dãy còn chỗ thì gọi robot rảnh gần nhất", "Chỉ gọi tới dãy có kiện; ≤ số kiện, ≤ sức chứa; dãy chờ lâu nhất trước; dãy hết đơn thì thả robot (Thuật toán 6.9)"],
    ["Băng tải (2.1)", "Băng dừng khi máng có kiện", "Thêm tích luỹ theo vùng 0.75 m, vùng đầu băng 0.8 m, chờ 1.5 s sau khi đóng cửa (Thuật toán 6.8)"],
    ["Khoá ô (6.4)", "Khoá trước tối đa 3 ô, nhả ở 0.66 m", "Thêm: không khoá lối vào ô cụt khi robot khác còn trong đó (Thuật toán 6.5)"],
    ["Đổ hàng (6.1)", "Quay cho lỗ bên phải, cấp khí, chờ 0.5 s, xả khí", "Tiến 10 cm về phía lỗ trước khi quay; ô cạnh lỗ chỉ giữ 6.4 s (Thuật toán 6.2)"],
    ["Nhận biết có kiện", "Cảm biến có kiện báo", "1 trong 2 tia ToF < 0.45 m và chạm đúng kiện, không đoán theo khoảng cách (Thuật toán 6.10)"],
    ["Kết quả cả đội (7.4)", "200–585 kiện/giờ", "850 kiện/giờ (8 phút, 1 800 đơn/giờ)"],
    ["Kết cấu robot (3)", "Thân hộp kín, 1 xi lanh Ø25, BLDC liền bánh, pin khối", "Khung nhôm hở, 2 xi lanh Ø20, BLDC có hộp số, pin 8S2P ghép cell 32700 (theo ảnh FreeCAD của nhóm)"],
    ["Camera QR (4)", "(0, 0, 30) sát gầm: chỉ thấy 42 mm, nhỏ hơn mã 80 mm", "(0, 0, 115) trên giá, nhìn qua lỗ sàn: thấy 161 mm; thêm thuật toán đọc mã (Thuật toán 5.1)"],
    ["Mô hình mô phỏng", "Mô-men bánh 20 N·m; mã QR vẽ 100 mm; cản va chỉ là hình vẽ", "Mô-men bánh 3 N·m (khớp mục 3.2); mã QR 80 mm; cản va có va chạm và công tắc"],
    ["Mục lục, danh mục", "Chưa có số trang", "Có số trang; thêm Danh mục thuật toán"],
  ], [2.4, 3.8, 4.6]),
);
add(H1("PHỤ LỤC B. CHẠY LẠI CÁC KẾT QUẢ"),
  P("Các lệnh chạy trong thư mục repo (cần Python 3.10+, cài thư viện bằng pip install -r requirements.txt). Máy không có màn hình thì thêm MUJOCO_GL=egl trước lệnh."),
  table("Bảng B.1: Lệnh tạo ra từng kết quả trong báo cáo", ["Kết quả", "Lệnh"], [
    ["Sinh robot từ config/robot.yaml", "python3 tools/gen_robot.py"],
    ["Ảnh cấu tạo, cảm biến (Hình 3.1 – 3.3, 4.1 – 4.4)", "python3 tools/view_robot.py"],
    ["Hình tách lớp (Hình 3.4)", "python3 tools/exploded_robot.py"],
    ["Camera QR (Bảng 4.2, Hình 4.5)", "python3 tools/check_qr_cam.py"],
    ["1 robot đổ hàng (Bảng 7.2)", "python3 tools/test_agv.py"],
    ["1 vòng giao hàng (Bảng 7.3)", "python3 tools/test_fleet.py"],
    ["Cả đội 40 robot (Bảng 7.4)", "python3 tools/run_fleet.py --minutes 8"],
    ["Bản đồ (Hình 2.1 – 2.5)", "python3 tools/draw_map_detail.py"],
    ["Sơ đồ khối (Hình 5.1, 5.2, 6.1, 6.2)", "python3 docs/bao_cao_v2/ve_so_do.py"],
  ], [4.8, 6.0]),
);

// ================================================================== PHẦN ĐẦU: bìa, lời mở đầu, mục lục, danh mục
const cover = [
  new Paragraph({ children: [new ImageRun({ type: "png", data: IMG("khung_bia.png"), transformation: { width: 700, height: 1046 },
    floating: { horizontalPosition: { relative: HorizontalPositionRelativeFrom.PAGE, offset: 360000 },
      verticalPosition: { relative: VerticalPositionRelativeFrom.PAGE, offset: 324000 }, behindDocument: true,
      wrap: { type: TextWrappingType.NONE } } })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { before: 900, after: 0 }, children: [new TextRun({ text: "HỌC VIỆN CÔNG NGHỆ BƯU CHÍNH VIỄN THÔNG", bold: true, size: 28 })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 0 }, children: [new TextRun({ text: "KHOA KỸ THUẬT ĐIỆN TỬ I", bold: true, size: 28 })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 400 }, children: [new TextRun({ text: "───────────────", size: 24 })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 500 }, children: [new ImageRun({ type: "png", data: IMG("logo_ptit.png"), transformation: { width: 130, height: 169 } })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 0 }, children: [new TextRun({ text: "BÁO CÁO MÔN HỌC", bold: true, size: 36 })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 400 }, children: [new TextRun({ text: "THIẾT KẾ ROBOT", bold: true, size: 36 })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 120 }, children: [new TextRun({ text: "ĐỀ TÀI:", bold: true, size: 28 })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 0 }, children: [new TextRun({ text: "THIẾT KẾ ROBOT AGV LẬT KHAY CHO", bold: true, size: 32, color: "C00000" })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 600 }, children: [new TextRun({ text: "TRUNG TÂM PHÂN LOẠI BƯU KIỆN", bold: true, size: 32, color: "C00000" })] }),
  ...[["Giảng viên hướng dẫn", "TS. Phạm Hoàng Anh"], ["Sinh viên thực hiện", "Nguyễn Quang Hưng - B23DCDK061"], ["", "Dương Trần Trung Hiếu - B23DCDK050"],
    ["", "Lưu Giang Sơn - B23DCDK113"], ["", "Phạm Trung Đức Anh - B23DCDK011"], ["Nhóm", "02"], ["Lớp", "D23DKRB"]].map(([a, b]) =>
    new Paragraph({ spacing: { after: 0 }, indent: { left: 1000 }, tabStops: [{ type: "left", position: 4000 }],
      children: [new TextRun({ text: a, bold: true }), new TextRun({ text: "\t: " + b, bold: true })] })),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { before: 300, after: 0 }, children: [new TextRun({ text: "Bản phác thảo lần 1 – sửa theo repo, tháng 12/2026", italics: true, size: 22, color: "666666" })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { before: 900 }, children: [new TextRun({ text: "Hà Nội – 2026", bold: true, italics: true, underline: {} })] }),
];

const front = [
  new Paragraph({ heading: HeadingLevel.HEADING_1, children: [new TextRun("LỜI MỞ ĐẦU")] }),
  P("Thương mại điện tử phát triển kéo theo lượng bưu kiện tăng rất nhanh, trong khi khâu chia chọn ở các trung tâm khai thác vẫn còn dựa nhiều vào sức người. Các trung tâm phân loại dùng đội robot tự hành chạy trên sàn lưới ô đã được đưa vào vận hành ở Việt Nam và cho năng suất trên 2 000 kiện mỗi giờ, với chi phí đầu tư và mặt bằng nhỏ hơn nhiều so với hệ thống băng chia truyền thống."),
  P("Xuất phát từ thực tế đó, nhóm chúng em lựa chọn đề tài **“Thiết kế robot AGV lật khay cho trung tâm phân loại bưu kiện”**. Robot là xe dẫn động vi sai khung nhôm, nhận kiện từ băng tải, tự chạy trên lưới ô có mã QR tới đúng lỗ của địa chỉ đích, rồi lật khay bằng 2 xi lanh khí nén để kiện rơi xuống bao dưới sàn. Một đội 40 robot cùng làm việc chia được kiện vào 224 địa chỉ."),
  P("Báo cáo tập trung vào thiết kế con robot: xác định bài toán và kịch bản làm việc, tính toán cơ khí cho bộ dẫn động và cơ cấu lật khay, bố trí cảm biến, thiết kế phần điện tử, và chương trình điều khiển. Kho phân loại và bộ điều phối cả đội được dựng trên phần mềm mô phỏng MuJoCo kết hợp ROS 2 để kiểm chứng robot trong điều kiện gần với thực tế. Các thuật toán trong chương 5 và 6 được đối chiếu với mã nguồn và đánh dấu trong khung riêng."),
  P("Do giới hạn về thời gian và kiến thức, báo cáo khó tránh khỏi thiếu sót. Nhóm rất mong nhận được ý kiến đóng góp của thầy để tiếp tục hoàn thiện thiết kế. Chúng em xin chân thành cảm ơn TS. Phạm Hoàng Anh đã hướng dẫn nhóm trong suốt quá trình thực hiện."),
  P("**Xin chân thành cảm ơn!**", { align: AlignmentType.LEFT }),
  TITLE("MỤC LỤC"), MARK("{{MUC_LUC}}"),
  new Paragraph({ heading: HeadingLevel.HEADING_1, pageBreakBefore: true, children: [new TextRun("DANH MỤC HÌNH")] }), MARK("{{DS_HINH}}"),
  new Paragraph({ heading: HeadingLevel.HEADING_1, pageBreakBefore: true, children: [new TextRun("DANH MỤC BẢNG")] }), MARK("{{DS_BANG}}"),
  new Paragraph({ heading: HeadingLevel.HEADING_1, pageBreakBefore: true, children: [new TextRun("DANH MỤC THUẬT TOÁN")] }),
  P("Các thuật toán được đánh dấu trong khung xanh ở chương 5 và 6, mỗi khung ghi hàm tương ứng trong repo và kết quả đối chiếu: ✔ khớp code; ✎ đã sửa theo code; ✚ mới thêm.", { run: { italics: true } }),
  MARK("{{DS_THUAT_TOAN}}"),
  new Paragraph({ heading: HeadingLevel.HEADING_1, pageBreakBefore: true, children: [new TextRun("DANH MỤC TỪ VIẾT TẮT")] }),
  ...table("Bảng 0.1: Từ viết tắt và thuật ngữ", ["Viết tắt", "Tiếng Anh", "Nghĩa"], [
    ["AGV", "Automated Guided Vehicle", "Xe tự hành dẫn đường"],
    ["BLDC", "Brushless DC motor", "Động cơ một chiều không chổi than"],
    ["BMS", "Battery Management System", "Mạch quản lý pin"],
    ["IMU", "Inertial Measurement Unit", "Cảm biến quán tính (góc quay, gia tốc)"],
    ["MJCF", "MuJoCo XML format", "Định dạng mô tả mô hình của MuJoCo"],
    ["QR", "Quick Response code", "Mã vạch hai chiều đặt ở tâm mỗi ô"],
    ["ROS 2", "Robot Operating System 2", "Nền tảng phần mềm robot"],
    ["ToF", "Time of Flight", "Cảm biến khoảng cách đo thời gian bay của ánh sáng"],
    ["WHCA*", "Windowed Hierarchical Cooperative A*", "A* hợp tác có cửa sổ thời gian, lập đường cho nhiều robot"],
  ], [1.8, 4.2, 4.8]),
];

// ================================================================== TÀI LIỆU
const footer = () => new Footer({ children: [new Paragraph({ alignment: AlignmentType.CENTER, children: [new TextRun({ children: [PageNumber.CURRENT], size: 24 })] })] });
const doc = new Document({
  creator: "Nhóm 02 – D23DKRB", title: "Báo cáo Thiết kế robot – AGV lật khay", description: "Bản phác thảo lần 1",
  styles: {
    default: { document: { run: { font: FONT, size: 26 }, paragraph: { spacing: { line: 276, lineRule: LineRuleType.AUTO, after: 120 } } } },
    paragraphStyles: [
      { id: "Heading1", name: "Heading 1", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { font: FONT, size: 28, bold: true }, paragraph: { spacing: { before: 0, after: 240 }, keepNext: true, outlineLevel: 0 } },
      { id: "Heading2", name: "Heading 2", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { font: FONT, size: 26, bold: true }, paragraph: { spacing: { before: 240, after: 120 }, keepNext: true, outlineLevel: 1 } },
      { id: "Heading3", name: "Heading 3", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { font: FONT, size: 26, bold: true, italics: true }, paragraph: { spacing: { before: 180, after: 80 }, keepNext: true, outlineLevel: 2 } },
      { id: "TieuDePhu", name: "TieuDePhu", basedOn: "Normal", next: "Normal",
        run: { font: FONT, size: 28, bold: true }, paragraph: { spacing: { before: 0, after: 240 } } },
      { id: "ChuThichHinh", name: "ChuThichHinh", basedOn: "Normal", next: "Normal",
        run: { font: FONT, size: 24, italics: true }, paragraph: { alignment: AlignmentType.CENTER, spacing: { before: 60, after: 240, line: 252, lineRule: LineRuleType.AUTO } } },
      { id: "ChuThichBang", name: "ChuThichBang", basedOn: "Normal", next: "Normal",
        run: { font: FONT, size: 24, bold: true }, paragraph: { alignment: AlignmentType.CENTER, keepNext: true, spacing: { before: 120, after: 80 } } },
      { id: "ChuThichTT", name: "ChuThichTT", basedOn: "Normal", next: "Normal",
        run: { font: FONT, size: 24, bold: true, color: BLUE }, paragraph: { keepNext: true, spacing: { before: 0, after: 40 } } },
      { id: "NguonTT", name: "NguonTT", basedOn: "Normal", next: "Normal",
        run: { font: FONT, size: 21 }, paragraph: { keepNext: true, spacing: { before: 0, after: 20, line: 240, lineRule: LineRuleType.AUTO } } },
      { id: "MaGia", name: "MaGia", basedOn: "Normal", next: "Normal",
        run: { font: MONO, size: 17 }, paragraph: { spacing: { before: 0, after: 0, line: 240, lineRule: LineRuleType.AUTO } } },
      { id: "ChuBang", name: "ChuBang", basedOn: "Normal", next: "Normal",
        run: { font: FONT, size: 23 }, paragraph: { spacing: { before: 0, after: 0, line: 252, lineRule: LineRuleType.AUTO } } },
    ],
  },
  numbering: { config: [
    { reference: "gach", levels: [{ level: 0, format: LevelFormat.BULLET, text: "–", alignment: AlignmentType.LEFT,
      style: { paragraph: { indent: { left: 567, hanging: 284 } } } }] },
    { reference: "so", levels: [{ level: 0, format: LevelFormat.DECIMAL, text: "%1.", alignment: AlignmentType.LEFT,
      style: { paragraph: { indent: { left: 567, hanging: 340 } } } }] },
  ] },
  sections: [
    { properties: { page: PAGE }, children: cover },
    { properties: { page: { ...PAGE, pageNumbers: { start: 1, formatType: NumberFormat.LOWER_ROMAN } } }, footers: { default: footer() }, children: front },
    { properties: { page: { ...PAGE, pageNumbers: { start: 1, formatType: NumberFormat.DECIMAL } } }, footers: { default: footer() }, children: body },
  ],
});
Packer.toBuffer(doc).then((b) => { fs.writeFileSync(OUT, b); console.log("Đã ghi", OUT); });
