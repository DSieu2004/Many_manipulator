# Bài báo: trạm phân loại băng tải 4 tay UR10e

Có hai bản: tiếng Việt [conveyor_report.tex](conveyor_report.tex) và tiếng Anh
[conveyor_report_en.tex](conveyor_report_en.tex). Mở file .tex trong VS Code. LaTeX Workshop dùng công thức
"Tectonic (Vietnamese PDF)" của workspace và tự biên dịch khi lưu. PDF nằm ở
[build/conveyor_report.pdf](build/conveyor_report.pdf) và
[build/conveyor_report_en.pdf](build/conveyor_report_en.pdf).

Biên dịch cả hai bản từ terminal: `./papers/quad_arm_conveyor/build.sh`

Hình có hai bộ nhãn (`figures/*.pdf` tiếng Việt, `figures/*_en.pdf` tiếng Anh);
`prepare_figures.py` sinh cả hai, `render_layout.py vi|en` sinh ảnh bố trí.

## Tái tạo số liệu

```bash
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py reach      # bản đồ tầm với
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py plan       # lập quỹ đạo đơn tay + 24 DOF + tuần tự
# chạy mujoco_viewer (SMC, ghi dữ liệu) rồi:
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py execute
.venv/bin/python scripts/quad_arm/conveyor_feasibility.py evaluate --run reports/conveyor/<run>
MUJOCO_GL=egl .venv/bin/python papers/quad_arm_conveyor/prepare_figures.py reports/conveyor/<run>
```

Mọi con số trong bài lấy từ `metrics.tex` do `prepare_figures.py` sinh ra.
Phiên thực thi đã phân tích: `reports/conveyor/20261214_143449_feasibility` (dữ liệu thô đã xóa;
hình, số liệu và `metrics.tex` đã lưu sẵn nên bài vẫn biên dịch được).
