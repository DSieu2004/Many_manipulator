# Báo cáo khoa học bằng LaTeX

Mở [báo cáo PDF](build/dual_arm_report.pdf) trong PDF Preview của VS Code.
Nguồn chính: [dual_arm_report.tex](dual_arm_report.tex).

Bài viết bằng tiếng Việt theo bố cục bài báo nghiên cứu: tóm tắt, giới thiệu,
kiến trúc, phương pháp phối hợp, suy diễn SMC/Lyapunov, thiết lập thực nghiệm,
kết quả, giới hạn, tài liệu tham khảo và phụ lục tín hiệu đầy đủ.
Không gán tên tác giả hoặc cơ quan chưa được cung cấp.

## Nguồn thực nghiệm

Dùng duy nhất phiên chính **20261030_160519_654863205**:

- 6/6 bu-lông; 244,550 s mô phỏng; 122.276 mẫu ở 500 Hz.
- 46,710 s tay cấp thực sự chuyển động đồng thời spindle tay lắp quay.
- RMS 12 khớp: 3,835568 × 10⁻⁵ rad; ảnh scene dựng từ mẫu t = 48,862 s.
- [analysis.json](analysis.json): chỉ số từng khớp, kiểm tra tổng mô-men,
  mặt trượt và trạng thái clipping; số liệu này được tính lại từ CSV gốc.
- [evidence/](evidence/): bản lưu cố định của metadata, sự kiện và đồ thị phiên chính.
- [figures/](figures/): ảnh và hình cô đọng, cùng phụ lục thiết kế theo kích thước A4.

Phần so sánh PD–SMC dùng benchmark riêng đã lưu tại
[results/dual_arm/smc/benchmark_summary.json](../../results/dual_arm/smc/benchmark_summary.json),
được ghi rõ là kịch bản khác, không trộn với số liệu phiên hợp tác chính.

Các hình và bảng đã lưu đủ để biên dịch lại báo cáo, dù log nguồn được dọn sau này.
Tính lại dữ liệu cần đúng CSV theo [checksum nguồn](evidence/source_recording.json).
Mẫu đóng recorder cuối có thể chứa pose sau bước tích phân kế tiếp so với trường
SMC nội bộ; sai lệch sai số vị trí tối đa quan sát khoảng 1,3 × 10⁻⁸ rad.
Kiểm tra đẳng thức mặt trượt dùng các trường nội bộ cùng thời điểm; RMSE dùng
q và q_ref trên toàn bộ mẫu, không bỏ mẫu cuối.

## Sửa và xuất PDF trong VS Code

Đã cấu hình **LaTeX Workshop** để build bằng **Tectonic 0.17.0** và tiện ích
**PDF Preview** (`tomoki1207.pdf`) để xem PDF trong editor.

1. Mở nguồn LaTeX, sửa nội dung và lưu. LaTeX Workshop tự biên dịch khi lưu.
2. Nhấn **Ctrl+Alt+B** để build thủ công; **Ctrl+Alt+V** mở preview của LaTeX Workshop.
3. Nhấp file PDF để dùng PDF Preview. Bản xuất nằm trong thư mục `build/` này.

Có thể chạy task **Build scientific paper PDF** từ **Terminal → Run Task**,
hoặc chạy ở thư mục workspace:

```bash
./papers/dual_arm_assembly/build.sh
```

Công cụ nằm tại `.deps/tectonic-0.17.0/tectonic`; lần đầu cần mạng để tải gói TeX.
Bản Linux musl 0.17.0 được lấy từ
[release chính thức](https://github.com/tectonic-typesetting/tectonic/releases/tag/tectonic%400.17.0),
đã đối chiếu SHA-256 archive:

```text
8533d07f9ccbd7a65824b9e0459041bca34af1eb33daba48f59215593753a3b7
```

Báo cáo dùng font hệ thống Liberation Serif và DejaVu; máy khác cần các font này.
Tectonic cũng có thể thay bằng XeLaTeX với các package tương ứng.

## Tạo lại hình cho đúng phiên nguồn

Không cần bước này nếu chỉ sửa nội dung LaTeX. Nếu có đủ CSV của đúng phiên:

```bash
.venv/bin/python scripts/dual_arm/evaluate_cooperation.py \
  reports/assembly/20261030_160519_654863205 --output papers/dual_arm_assembly/evidence
.venv/bin/python papers/dual_arm_assembly/prepare_figures.py reports/assembly/20261030_160519_654863205
.venv/bin/python papers/dual_arm_assembly/prepare_appendix.py reports/assembly/20261030_160519_654863205
./papers/dual_arm_assembly/build.sh
```

Thay phiên nguồn phải cập nhật toàn bộ bảng/hình và nội dung mô tả liên quan,
không chỉ đổi liên kết `latest`. Giới hạn thống kê, mô hình ren và phạm vi
chứng minh ổn định đã được trình bày trong bài.
