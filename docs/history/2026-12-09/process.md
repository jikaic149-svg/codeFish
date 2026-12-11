# 2026-12-09 过程记录

## 1. 重构前 Git 快照备份
- 在修改代码前按用户要求将工作区现状提交为本地 Git 快照：`393abcb`（`chore: 重构前完整快照备份（含 Phase-1 切桨解耦、IMU 平面 KF 与曝光增量 YOLO）`），保留完整可回滚点。

## 2. 循迹退化根因诊断与 Codex 联合数值验证
- 核查最新循迹记录 `build/records/vision/heading-20261209-113904-044393.csv` 与 `heading-20261209-113628-826724.csv`，并与 11 月 20 日基线（`093640`/`094008`）及静态尾角水测（`02_static_turn.png`）对比，完成 2,626 工况点扫描与 18 组闭环对照。
- 确认核心问题：
  1. Phase-1 固件 `applyHeadingAllocation` 在 `0 < surge <= 12%` 或 `|yaw| >= 55%` 切桨并强抬 40% 摆尾，与“双桨主推 + 鱼尾偏置转向”意图相反；导致 12% 无滞回高频抖振（`113904` 摆尾开关 106 次）、超速降油门反出 40% 摆尾（有效配对 439/632 = 69.5%）、`surge = 0` 且大转向仍强给 40% 摆尾（41 / 80 帧），且纯桨分支被锁在 `< 19.8°` 舵角。
  2. 鱼尾不自然源于频繁开关重置相位/摆幅、`transitionBudget` 被偏置变化抢空、`preserveTailBias = true` 叠加 `1.5×` 摆幅将满偏置有效半幅压至 8°。
  3. 上位机 `phase1_guidance` 将弯道速度压至最低 `0.0185 m/s`，与旧 1:1 混合前馈表共同把 `surge` 推入 0–12% 切桨区。
  4. 源码排查发现 `ControlState::accept` 在 LoRa 旧按键接管 `HeadingTarget` 时未清理独立分配标志位。

## 3. 全链路去“屎山”重构与底层 Skill 沉淀（四路分工 + 主控 P0/P1 验收）
- **固件（`2.8.0-prop-surge-tail-rudder`，profile `prop_surge_tail_bias`）**：
  - 涉及文件：`CMakeLists.txt`、`main/config/ControlConfig.h`、`main/ControlState.h`、`main/config/messages/MotionPlan.h`、`main/Mode/Motion/MotionMode.cpp`、`main/Device/Actuator/TailMotion.cpp`、`main/network.cpp`。
  - 移除 `kHeadingDecoupled*` 硬切桨魔数；`HeadingTarget` 下双桨同相严格跟随 `surge`（差动=0，`surge=0` 时桨与尾摆驱动均为 0）；保留单旋钮 `kHeadingTailDriveRatio = 0.0f`（`0` 为纯静态尾舵，`>0` 为遥控式自然伴随轻摆），恢复 `kHybridTailAmplitudeGain = 1.0f` 与 `preserveTailBias = false`（等比共享行程）；解除 `MotionMode.cpp` 偏置对摆幅包络步长的抢占；修复 LoRa 旧按键（`1..4, 6, 7, 9..13`，排除模式键 `5/14/15/16`）接管时的标志残留；遥测 `allocation` 新增 `target_common_pct` 与 `raw_yaw_pct`。
- **上位机引导、握手与三态遥测**：
  - 涉及文件：`vision/configs/control.json`、`vision/src/control_config.py`、`vision/src/path_guidance.py`、`upper/src/station.py`、`upper/tools/audit_host_logic.py`、`vision/src/angle_observation.py`、`vision/src/observer_runtime.py`、`upper/web/workstation.js`、`docs/guides/vision-control.md`、`upper/README.md` 及配套单元测试。
  - 合并 `tangent_tracking` 与 `phase1_guidance` 为单一清晰引导链路（自适应圆角 + 弯前温和减速包络 + 切向横偏阻尼），巡航 `0.14 m/s`、最低水流速度 `0.06 m/s`（弯道与偏航时不再压至 0.02 m/s 断流）；保留 `planar_kf` 与反馈超时保护不变；`station.py` 握手切换为 `prop_surge_tail_bias` 并移除旧 `1.5×` 与 `heading_bias_priority_supported` 拦截；CSV 末尾追加 `output_target_common_pct`、`output_raw_yaw_pct`，前端终端状态行同步展示。
- **底层编码 Skill 升级**：
  - 更新 `~/.codex/AGENTS.md`、`~/.codex/skills/embedded-firmware-workflow/references/architecture-code.md`、`~/.codex/skills/ponytail/SKILL.md`、`~/.gemini/config/skills/gemini-lead-architect/SKILL.md`，固化“禁止 `if (phaseN)` 叠补丁、禁止多布尔标志拼分支、控制链路单调性/零输入/无滞回禁忌自检、模式交接清状态、三态遥测口径”与主控 P1 反屎山拦截门禁。

## 4. 验证结果与边界
- 固件主机 C++ 断言（`g++ -std=c++17`，覆盖 `ratio=0` 与 `ratio=0.4`、单调性、零输入、大偏置行程共享、独立包络、遥控三模式及 LoRa `code == 5` 与旧按键接管）：**PASS**（退出码 0）。
- ESP32-S3 目标构建（`build.ps1`，在临时 ASCII 路径规避 Windows `ccache` 中文路径问题）：**PASS**（退出码 0），生成 OTA 镜像 `build/releases/RobotFish-ESP32S3-OTA-20261210-002048.bin`（959,216 字节）；未烧录或操作实鱼。
- 上位机/视觉回归（`D:/python/venvs/yolo/ultralytics/8.4.118/Scripts/python.exe`）：14 个测试模块共 **116 项全量 PASS**（6.03 s）；`upper/tools/audit_host_logic.py` **8/8 PASS**（1 项 `--browser` 跳过）；`node --check upper/web/workstation.js` **PASS**。
- 边界与待办：未自动烧录固件或重启用户已有后台，需先刷入 `2.8.0-prop-surge-tail-rudder` 固件并重启上位机/视觉；实鱼下水后建议先用默认纯尾舵（`ratio=0.0`）验证直道与弯道，再按需对照 `ratio=0.35–0.5` 自然轻摆，并为定型配方补测 10/15/20% 速度前馈表替换旧 `measured_hybrid_dynamics_20261025.json`。

## 5. 切换默认自然轻摆（0.40）、修复标定失败卡死与陀螺仪漂移量化诊断
- **默认配方定型**：按用户选择将 `main/config/ControlConfig.h` 中 `kHeadingTailDriveRatio` 设为 `0.40f`（12–20% 巡航对应 5.5°–7.1° 自然轻摆，满 24° 偏置仍低于 32° 机械限位）；重跑 `g++` 主机断言与 ESP32-S3 全量构建 PASS，产出最新 OTA 镜像 `build/releases/RobotFish-ESP32S3-OTA-20261210-003728.bin`（959,216 字节），清理旧 `002048` 镜像。
- **标定失败画面卡死根因与修复**：`vision/src/observer_runtime.py` 在 `HEAD_DIRECTION / MARKER_ROI / POOL_CALIB` 冻结画面后，若点击或框选抛出 `ValueError`（如目标丢失、点击过近、框内无鱼或四点共线），`except` 未清空 `self.frozen / self.interaction`，导致前端永久停留在静态 `/api/vision/frame`。已改为标定失败立即解冻恢复实时流并保留错误提示；新增 `test_failed_head_body_or_pool_calibration_unfreezes_preview`，73/73 核心回归 PASS。
- **水下闭环仿真与 JY61P 陀螺仪漂移诊断**：
  - 闭环仿真（新固件 + 新 `PathGuidance` + IMU-KF）：无漂移时标称、0.6× 弱舵、1.4× 强舵共 9/9 完赛（U 弯 P95 = 5.3 cm、S 弯 10.2 cm、反光弯 7.1 cm，0 暂停）；15 °/min 漂移时 U 弯最小墙距降至 5.0 cm；50 °/min 漂移时 U 弯撞墙出池。
  - 实测 CSV 静止窗口直接读出严重零偏漂移：`heading-20261209-113904-044393.csv` 第 0–14.5 s 静止期 `imu_yaw` 由 `+59.80°` 漂至 `+47.30°`（**-51.8 °/min**）；`heading-20261120-094008-845488.csv` 第 0–26.5 s 静止期由 `+58.20°` 漂至 `+85.96°`（**+62.9 °/min**）。根因为 JY61P 属 6 轴无磁力计 IMU，且当前驱动与上位机均未做 Z 轴零偏校准或视觉航向慢速漂移修正。
