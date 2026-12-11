# 2026-12-12 过程记录

## 1. 全项目架构与 12-10 最新循迹数据联合诊断（Gemini 主控 + 三路 Codex 并行只读审计）
- **数据范围**：`build/records/vision/heading-20261210-{031457,031656,034215,040728}-*.{csv,json}`、`heading-20261209-113904-*.csv`、`upper/logs/workstation.jsonl*` 及透视测试图 `pool-perspective-1796807323949627400.png`。
- **核心发现与用户决策**：
  1. **场地尺寸错配畸变**：12-10 四趟水测采集时仍使用旧 `3.0×1.6 m` 标定，而真实水池为 `3.5×1.3 m`（长宽比畸变 `1.44×`），导致视觉单方向角偏差上限 `10.31°`、`040728` 最急弯真实半径仅 `0.120 m`、第 39.6 s 鱼体中心距上壁仅 `2.15 cm`。
  2. **反光丢框与 `track_changed` 误杀**：`040728` 有效段 757 次 Wi-Fi 航向请求 100% 成功（P50 RTT `85.4 ms`）；行 `950→962` 仅丢框 `0.607 s`（跨过 `search_hold_s=0.6 s` 导致 `_lock_id` 自增换号），真鱼仅位移 `6.5 cm`，却被 `observer_runtime.py` 一刀切判定 `track_changed` 强退循迹。
  3. **画线急弯提示**：用户要求在画线时直接提示“这里的弯道太小”。
  4. **运动分配物理边界与去补丁决策**：用户明确实鱼特性为“**双桨主要负责推进加速、差速转向效果不好，鱼尾偏置才是转向主力**”，确认不开启自动循迹双桨差速；同时指出固件“过 40% 转向且 `surge>0` 强塞 `22%` 摆尾”与上位机“弯道低速暗中保底 `8%` 油门”叠加产生超速区 `0%↔22%` 抽搐与抢权矛盾，拍板全部删除，回归单一线性职责。
  5. **明确否决与暂缓项**：用户明确否决“视觉航迹纠正 IMU 零偏”方案（不做）；速度环前馈表与内环 PID 参数暂不动，待下次实测数据后整定。

## 2. 第一批修改与 Git 基线提交（`fb3b541`）
- **Codex 实施修改**：
  - `vision/src/planar_kf.py`、`vision/src/observer_runtime.py`：同 `pool_id` 下检测器 `track_id` 变更时，复用 `PlanarKalmanTracker.reachable_from_visual` 物理可达包络判定；近距重捕获无缝继承身份并走既有双帧确认，远距假目标跳变仍触发 `track_changed` 停机。
  - `vision/src/path_guidance.py`、`vision/src/observer_runtime.py`：画线松手（`task=='up'`）及 `AUTO_START` 时实时准备圆角路径并检出局部半径 `< min_turn_radius_m`（`0.50 m`）的过急弯段，状态栏明确提示最小半径并在预览画面以红圈标出位置（仅提示不阻断启动）。
  - `upper/tests/test_observer_continuity.py`、`upper/tests/test_path_guidance.py`：补齐 `0.61 s / 6.5 cm` 换 ID 不断循迹、远距换 ID 停机及急/缓弯画线提示回归测试。
- **验证**：`test_heading_observer.py` + `test_observer_continuity.py` + `test_path_guidance.py` **46/46 PASS**；`audit_host_logic.py` **8/8 PASS**。随后锁定本地基线快照 commit `fb3b541`。

## 3. 第二批解耦清理、固件编译与推送（`1e6cc73`）
- **固件端（Codex）**：
  - `main/ControlState.h`、`main/config/ControlConfig.h`：移除 `kHeadingTurnTailDrivePercent = 22.0f` 补丁，自动循迹尾摆驱动改为严格连续线性 `request.tailDrivePercent = surge * kHeadingTailDriveRatio`（`0.40f`），保留 `preserveTailBias = true`、满舵前 `26°`/后 `36°` 与双桨差速 `0`。
  - `main/network.cpp`：将身份与遥测接口的 `heading_bias_priority_supported` 对齐为 `true`。
  - **验证与编译产物**：`g++ -std=c++17` 主机全区间（`0.01%` 步长）单调性/满舵/遥控三模式断言 PASS；经 `build.ps1`（ASCII 临时目录规避 ccache 中文路径）编译导出新 OTA 镜像 `build/releases/RobotFish-ESP32S3-OTA-20261212-013217.bin`（959,792 字节，SHA256 `ce6c303077cb819fc6a0b38e64431b650ba97238bd747de403505fccd68d09aa`），未覆盖历史镜像、未连接或烧录实鱼。
- **上位机与视觉端（Codex）**：
  - `vision/configs/control.json`、`vision/src/control_config.py`、`vision/src/observer_runtime.py`、`vision/src/vision_speed.py`、`vision/src/web_runtime.py`：彻底移除弯道 `8%` 暗中保底油门（`turn_min_power_pct` / `min_power_percent`），由正规速度闭环统一管理推进油门。
  - `upper/src/station.py`：在 `allocation` 转发白名单补齐 `target_common_pct` 与 `raw_yaw_pct`，修复 12-10 CSV 两列为空的接口遗漏。
  - **验证**：5 组核心回归测试 **72/72 PASS**，`audit_host_logic.py` **8/8 PASS**。提交 commit `1e6cc73` 并推送至 `origin/main`。

## 4. 高保真多路径物理世界 SIL 闭环仿真（离线，位于 `build/analysis/sim_20261212/`）
- **架构与资产**：
  - `physics_params.json`：基于 11-20/12-09/12-10 实测数据还原至 `3.5×1.3 m` 尺度，辨识 4 组共 40 项物理与退化参数区间（含满偏保速 `0.683`、转向流模型上限 `23.84 °/s`、整鱼刚体包络 `0.494 m × 0.10 m`、Wi-Fi RTT `85–162 ms`、相机 `48 ms` 节拍及反光丢框时长）。
  - `firmware_sil.dll`（由 `firmware_sil.cpp` 直接链接最新 `main/` C++ 源码零警告编译）：还原 WIT 串口解码、两级 4 Hz 滤波、异步网络队列、`100 ms` PID 与 `20 ms` 限速，并支持 `legacy_22pct_patch=0/1` 对照。
  - `run_physical_sil.py`：耦合生产 `PlanarKalmanTracker` / `PathGuidance` / `VisualSpeedLoop` 与 `10 ms` 3-DOF 不可穿透池壁物理引擎，完成 **8 条路径 × 5 种工况（40 组）** 仿真，生成 `summary_metrics.csv`、`summary_report.json` 及诊断大图 `fig1_8routes_trajectories.png`、`fig2_dynamics_and_stress.png`（主控多模态直审通过）。
- **关键结论与边界**：
  - `R1`（偏航直道）、`R2`（大 L 弯）、`R3`（全场 S 弯）、`R8`（横流扰动）全 5 工况 100% 完赛、0 碰壁；新版尾摆峰值由旧版 `17.3%–21.2%` 尖刺降至平滑 `8.2%–10.3%`。
  - `R5`（`1.3 m` 窄池极限 U 弯）在标称、弱水动力及 `15 °/min` 漂移下完赛且 0 碰壁（最小整鱼墙距 `3.1–4.2 cm`），但在 `52 °/min` 重漂移下碰壁 149 次卡死；`R6`（贴墙死角急弯）5 工况均顶墙卡死，画线急弯红圈预警精准命中。
  - **新发现待优化项**：`R4` / `R7` 经 `0.61 s` 反光丢框换 `track_id` 时，新版成功避开旧版 `track_changed` 误杀，但因 `planar_kf.max_predict_s (0.40 s) + pause_limit (0.25 s) = 0.65 s` 与双帧重捕获（`~0.05 s`）总计 `0.66 s` 擦边触发 `waiting_feedback` 超时退出。后续按需可将 `waiting_feedback` 暂停等待窗由 `0.25 s` 放宽至 `0.60 s`。
  - **仿真边界**：体宽与电调死区为先验区间，转向增益来自闭环日志回归（RMSE `6.23 °/s`），结果用于路径风险与策略对比，不等同于实鱼水测验收。

## 5. 本机 Skill 工作留痕规范固化
- 按用户要求（便于工作审查、后续接续与同事辅助），同步在 `~/.gemini/config/skills/gemini-lead-architect/SKILL.md`、`~/.codex/AGENTS.md` 与 `~/.codex/skills/tidy-skill/SKILL.md` 固化“实质性任务收尾必更 `process.md` 与按日 `docs/history/YYYY-MM-DD/process.md`”的工作留痕门禁。
