# datasets · 数据与样本

* `samples/`：少量灯效/靶面样图（可直接入库，单张 < 1 MB）。
* 录包（`.bag`/`.mcap`）、演示视频（`.mp4`）不入库，按 `docs/40-中期考核提交清单.md`
  放 Release 或网盘，仓库内只保留索引与复现命令。
* 大文件（`.STEP`/`.onnx`/`.bag`/`.mp4`）走 Git LFS（见 `.gitattributes`）。
* 命名：`<场景>-<side>-<日期>-<说明>.png`，如 `rune-blue-20261120-pending.png`。
