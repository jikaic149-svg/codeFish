# 当前项目进度

更新日期：2026-12-10。此文件只保存当前有效状态，不再逐条追加完整开发经过。

## 阅读与记录规则

- 后续 AI 先读本文件，再按任务读 [README](README.md) 与相关源码；需要历史依据时才查 [history 索引](docs/history/README.md)，不要默认通读全部历史。
- 每次任务的详细记录写入 `docs/history/YYYY-MM-DD/process.md`，同日追加，保留需求、决策、验证结果和未完成项；无明确日期的旧记录放入 `undated/`，不猜日期。
- 本文件只更新当前结论、最近验证和下一步，建议控制在 60 行内；历史参数、失败试验和已撤回方案不能覆盖当前源码。
- 文件治理：未经用户明确要求，不在项目内新增报告、导出或临时文件／目录；优先修改已有文件、复用已有层级。该规则与按日归档方式已写入本机 `tidy-skill`，不另建项目规则文件。

## 当前实现与约束

- 固件源码版本 `2.8.0-prop-surge-tail-rudder`（分配配置 `prop_surge_tail_bias`），上位机 `workstation-37-layout`；不据此推断设备当前烧录版本，启动新循迹前需先刷写本版固件。
- `main/` 为固件；`upper/src/` 为后台、`upper/web/` 为网页，入口仍为 `upper/start.cmd`；`vision/src/` 为视觉代码，配置在 `vision/configs/`，模型在 `vision/models/`，训练与评估在 `vision/experiments/`。
- 自动循迹架构（已去除 Phase-1 切桨补丁与双层引导套娃）：PC 平面 KF（含图像时刻 IMU 转向预测、0.4s 预测上限与两帧重捕获）→ 统一 `PathGuidance`（自适应圆角、巡航 `0.14 m/s`、弯道最低水流速度 `0.06 m/s`、弯前平滑减速包络与切向横偏航向参考）→ Wi-Fi 航向/推进目标 → S3 本地 yaw PID（2.5/0.02/0.1、死区 ±1°、增益 1.5）。
- 固件航向分配：双桨同相严格跟随 `surge`（差动=0，`surge=0` 时桨与尾摆驱动均为 0）；鱼尾由单旋钮 `kHeadingTailDriveRatio` 控制（默认 `0.40f` 遥控式自然轻摆，12–20% 巡航对应 5.5°–7.1° 摆幅且满 24° 偏置不超 32° 限位；设为 `0.0f` 即纯静态尾舵，`kHybridTailAmplitudeGain=1.0f`、等比共享行程、偏置与摆幅包络独立推进）。遥测 `allocation` 与 CSV 均分列原始偏航 `raw_yaw_pct`、限速前目标 `target_common_pct` 与已提交值。
- 保留用户既有 `pool_calibration.local.json`、STOP/急停、租约、输出故障保护与遥控三模式原行为；`kLeaseMs=0` 保持最后目标，断网时 PC 请求全停不保证送达。

## 近期完成与验证

- 2026-12-10 按用户确认将当前场地尺寸改为 **3.5×1.3 米**：同步视觉启动/复用标定、动力测量记录与页面；保留既有四角并重算本地透视矩阵，历史 CSV/JSON 不改。视觉需重启并重新点选鱼头后使用；离线验证见[当日记录](docs/history/2026-12-10/process.md)。
- 2026-12-09 重构前先提交本地 Git 快照 `393abcb`，随后完成全链路去“屎山”重构、标定失败解冻修复与底层编码 Skill 升级：移除固件 `12%/55%/40%` 切桨补丁、默认启用 `kHeadingTailDriveRatio = 0.40f` 自然轻摆、解除摆幅包络抢占、修复 LoRa 旧按键接管状态残留；合并上位机 `PathGuidance` 双层套娃并保留弯道 `0.06 m/s` 最低尾舵水流速度；修复 `HEAD_DIRECTION / MARKER_ROI / POOL_CALIB` 无效标定抛出异常后画面永久冻结卡死的 Bug；同步 `station.py` 握手契约、CSV 三态遥测列与前端/文档；将反“屎山”代码书写逻辑固化进 `~/.codex/AGENTS.md`、`embedded-firmware-workflow`、`ponytail` 与 `gemini-lead-architect`。验证：固件主机 C++ 断言（`0.40f` 与 `0.0f` 及模式键回归）PASS；ESP32-S3 完整编译链接 PASS，产出 OTA 镜像 `build/releases/RobotFish-ESP32S3-OTA-20261210-003728.bin`（959,216 B）；上位机/视觉核心回归 **73/73 PASS**（全量 14 组含新增解冻用例 117 项）、`audit_host_logic.py` **8/8 PASS**、`node --check upper/web/workstation.js` PASS。详见[当日记录](docs/history/2026-12-09/process.md)与[循迹说明](docs/guides/vision-control.md)。
- 2026-12-08 完成平面 KF 的 IMU 辅助弧线预测与两帧遮挡恢复，删除无调用的旧 `yaw_filter.py`；详见[当日记录](docs/history/2026-12-08/process.md)。
- 2026-12-06 完成增量 YOLO 模型部署（旧权重归档在 `vision/models/fish_body_yolo/archive/`）、独立原始录像工具与目录分层整理；详见[当日记录](docs/history/2026-12-06/process.md)。

## 未完成与下一步

- 本轮离线代码重构、目标编译与回归已完成；未烧录固件、未重启后台、未做实鱼水测。
- **水下首要风险（已从实测 CSV 实锤）**：JY61P 无磁力计，在 `113904` 静止期实测漂移 `-51.8 °/min`（`094008` 为 `+62.9 °/min`）；闭环仿真确认无漂移时 9/9 完赛，但 50 °/min 漂移会在 U 弯导致出池。建议下水前先做 JY61P 上电静止自校准，并在后续授权接入“运动航迹/视觉航向慢速修正 IMU 零偏漂移”。
- 下水验收步骤：刷入 `build/releases/RobotFish-ESP32S3-OTA-20261210-003728.bin` 并重启上位机/视觉，验证默认自然轻摆（`0.40f`）直道与单弯，再补测 10/15/20% 速度前馈表替换旧 `measured_hybrid_dynamics_20261025.json`。
- 当前本地提交位于 `393abcb`（重构前快照），本轮重构改动尚未提交新 commit，待审阅或水测确认后提交。
