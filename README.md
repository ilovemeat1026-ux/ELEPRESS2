# ELEPRESS2 — G1 电梯按钮自主按压 (r3z0608retest04b, 冻结版)

宇树 G1 EDU+ 人形机器人**自主按电梯按钮**的完整可运行包。本仓库是
`run_forward_soft_r3z0608retest04b.py` 这条“视觉对中 → 底盘微调 → 伸臂按压”流程
所依赖的全部代码、C++ 源/头文件、预编译 aarch64 二进制、URDF/网格、视觉服务与配置。

> **版本说明**：本包对应 2026-12-14 17:48 冻结的 retest04b（依据同机快照
> `BASELINE_20261214_1748`）。**此仓库只放这一版**；另一个仓库 `ELEPRESS`
> 里的 r3z02/r3z03 是不同版本，两边不要混用。retest04 与 wiggle6 仅作历史参考保留。

> ⚠️ **安全**：本包所有运动均为**人工启动**。运行脚本在终端等待人工输入 `RUN` 才会
> 让底盘/手臂运动；不存在自动上电即动。实跑前必须先确认机器人站位、周围无人，
> 且停掉其他导航/控制进程（`guidebot-nav-guard`、`target_press*`、`base_adjust*`、
> `right_arm_*` 等，脚本会自检并拒绝启动）。

---

## 1. 目录结构（必须保持“兄弟目录”布局）

仓库根目录应与运行时 `$HOME` 下的这 6 个 `GuideBot_*` 目录**同级**：

```
ELEPRESS2/                          # = $HOME (或任意工作根)
├── GuideBot_goal_press_11/         # ★ 主流程：run_forward_soft_r3z0608retest04b.py
│   ├── run_forward_soft_r3z0608retest04b.py  # ★ 现役入口
│   ├── run_forward_soft_r3z0608retest04.py   # 历史参考 (旧入口, 勿用)
│   ├── run_residual3.py            # 模块路径/工具 (被主流程 import)
│   ├── approach_scene.py           # 墙面观测 (被 run_residual3 import)
│   ├── approach_scene_avg_nodepth4_lock.py   # 现用视觉观测 (高度锁定, 不跳按钮)
│   ├── stance.py                   # 站位搜索
│   ├── press_contact_planner_wiggle7.py      # ★ 按压规划 (1cm半径3轮四向扫, ≥10次深按)
│   ├── press_contact_planner_wiggle6.py      # 历史参考 (旧规划, 勿用)
│   ├── base_adjust_soft4.cpp       # 底盘微调源码
│   ├── base_policy.hpp / goal_policy.hpp
│   ├── leg_speed_probe.cpp
│   ├── arm_residual3/              # 手臂控制器
│   │   ├── target_press_quick_deep7_retest04.cpp
│   │   ├── acquire_settle2.hpp / contact_guard_quick_r3g.hpp /
│   │   │   contact_retreat_policy.hpp / press_guard.hpp / press_guard_r2.hpp /
│   │   │   quick_timing.hpp
│   │   ├── build_quick_deep7_retest04.sh
│   │   └── build/target_press_quick_deep7_retest04   # 预编译 aarch64
│   └── build/
│       ├── base_adjust_soft4        # 预编译 aarch64
│       └── leg_speed_probe          # 预编译 aarch64
├── GuideBot_arm_geometry_01/       # 运动学 / 可达 / 净空 / 读状态
│   ├── kinematics.py / reach110_50_plan.py / reach_clearance.py
│   ├── tracking_bias.hpp
│   ├── read_state_pose.cpp / read_state_pose_safe.cpp (+ build 脚本, 预编译)
│   ├── build/read_state_pose, build/read_state_pose_safe
│   └── official_mesh/right_wrist_roll_rubber_hand.STL
├── GuideBot_arm_preset_01/native/  # 手臂原生控制头文件 (7 个 .hpp)
├── GuideBot_wall_target_press_01/  # 按压规划依赖: hover_search_r3 / gravity_model / press_planner
├── GuideBot_wall_target_reach_01/  # 规划依赖: planner.py / wall_guard.hpp
├── GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf
├── GuideBot_vision_fast_20261213b/ # 视觉服务 (panel_web.py :8765 + stream_fast + 全部 .py)
├── GuideBot_hand_tracking_05/web/  # panel_web 提供的网页 UI (index/hand/hand_track/wall.html)
├── .local/state/guidebot/camera_body_calibration_01/current.json   # 相机-机身标定
└── MANIFEST.md5
```

模块都通过 `Path(__file__).resolve().parent.parent/'GuideBot_*'` 解析兄弟目录，
因此**只要这 6 个 `GuideBot_*` 目录同级，路径即自动正确**，无需改 sys.path。

---

## 2. 系统依赖

- 运行平台：**Linux aarch64**（机器人主控 ELF2 / RK3588）。仓库内二进制均为 aarch64，
  已用 `file` 校验为 `ELF 64-bit LSB pie executable, ARM aarch64`。
- Python 3（`/usr/bin/python3`），`numpy`、`scipy`、`opencv-python(cv2)`。
- 宇树 SDK2：`/opt/unitree_robotics/unitree_sdk2`（编译/运行 DDS 需要）。
- 运行建议设 `OPENBLAS_NUM_THREADS=1`（避免多线程抢 CPU 导致视觉卡顿）。

---

## 3. 配置放置（首次接入必做）

1. **相机-机身标定**（`Path.home()/.local/state/guidebot/camera_body_calibration_01/current.json`
   被主流程与 `run_residual3` 直接读取）：
   ```bash
   mkdir -p ~/.local/state/guidebot/camera_body_calibration_01
   cp .local/state/guidebot/camera_body_calibration_01/current.json \
      ~/.local/state/guidebot/camera_body_calibration_01/current.json
   ```
   > current.json 为**本机**相机-机身外参标定（session `merged:clean_excl2_12`）。
   > **换机/换相机必须重新标定**，否则按压会打偏。

2. **视觉服务数据目录**（自动生成，无需手动放）：
   `/home/lxy/.local/state/guidebot/hand_tracking_05/panel_ui/{captures,references}`
   由 `panel_web.py` 在首次采集时创建（含 1.9GB 历史采集，**未随仓库上传**）。
   队友首次使用需重新“标定/采集”目标按钮参考。

3. **换机器时改 BASE IP**（当前机器人 Tailscale `100.101.36.77:8765`）：
   ```bash
   grep -rn "100.101.36.77" --include=*.py .
   ```
   涉及：`GuideBot_goal_press_11/{approach_scene.py, approach_scene_avg_nodepth4_lock.py,
   run_residual3.py}`，`GuideBot_vision_fast_20261213b/{panel_web.py, preview.py, 等}`。
   同时 `panel_web.py` 的 `NEW_ROOT`、`ROOT`、`start.py` 的 `root` 与 `--data-root`
   写死了 `/home/lxy/...`，换用户名/目录需同步修改。
   构建脚本 `build_quick_deep7_retest04.sh`、`build_quick_soft4.sh` 也写死
   `-I/home/lxy/GuideBot_arm_preset_01/native` 等，重编译时按新路径调整。

---

## 4. 启动视觉服务

```bash
cd GuideBot_vision_fast_20261213b
/usr/bin/python3 start.py            # 后台拉起 panel_web.py，监听 :8765
# 或前台：
# /usr/bin/python3 panel_web.py --host 0.0.0.0 --port 8765 \
#   --data-root /home/lxy/.local/state/guidebot/hand_tracking_05/panel_ui
```
- 网页：`http://<机器人IP>:8765/`（含 `/wall` 墙面视图、`/hand` 手部标定）。
- `start.py` 会先检测已有 `panel_web.py`，**不会起第二个实例**；只读、不动机器人。
- 需要相机（RealSense D435i）已枚举、`stream_fast` 可打开设备。

---

## 5. 运行按压流程

```bash
cd GuideBot_goal_press_11
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0608retest04b.py
```

流程（终端会打印状态，**在提示处由人工输入 `RUN` 放行**）：

1. 视觉观测确定目标按钮与墙面法向（`[WAIT_VISION]`/`[WAIT_SCENE]` 阶段保持停车）。
2. 底盘用 `build/base_adjust_soft4` 小步对中逼近（速度仅 `.25/.30` m/s，带漂移/急停守卫）。
   retest04b 的接近策略：横向站点 `ty=-6.5cm`（配合手臂 `AIM_LEFT_M=+4cm`，目标 y≈-0.025
   可达），站位带 `tx 0.466~0.486m`；只在近站、有真实法向的可行区才调用手臂规划，
   同一站位失败结果不重复计算；失败原因定向调站位（贴墙→后退，IK/不可达→前移）；
   近站后异常跳变的粗测帧用 `[SANITY]` 丢弃；可重试的预检错误不再直接退出。
3. 到位后举手右臂，用 `arm_residual3/build/target_press_quick_deep7_retest04` 执行
   `press_contact_planner_wiggle7` 的规划：最深按压 **-0.0293 m**；在接触面上以
   **1cm 半径做 3 轮上/下/左/右扫按**，每个方向回最深中心再按一次（共 ≥10 次），
   末尾停在最深中心姿，确保按亮。对准到位后脚本检测到 `[PRESS_READY]` 会
   **自动发 PRESS**（起点 `RUN` 仍人工输入；随时可 `r` 收回 / `Ctrl+C` 取消）。
4. 接触守卫 `contact_guard_quick_r3g`：力矩为手臂自身负载时会“继续按”，真正的
   跟踪误差/堵转才停（阈值经过实跑标定，非贴墙即停）。
5. 运行产物：`~/.local/state/guidebot/auto_wall_press_forward_soft_01/<时间戳>/`
   （`arm_plan.json`、`*.contact.jsonl` 遥测）。

**前置**：先停掉其他会动的程序（`guidebot-nav-guard` docker、`target_press*`、
`base_adjust*`、`right_arm_*`）。脚本 `conflicts()` 会检测并拒绝启动，避免抢占控制权。
重跑前先人工把手臂放下。

### 5.1 冻结版关键 md5（2026-12-14 17:48）

| 文件 | md5 |
| --- | --- |
| `run_forward_soft_r3z0608retest04b.py` | `6c70b0fe4b447204f0a435065b36ec5a` |
| `press_contact_planner_wiggle7.py` | `ffd6e02a39fadefea1d8c6ac64f9ee6f` |
| `approach_scene_avg_nodepth4_lock.py` | `6c13982461ac0870fce3e8e7378158ac` |
| `build/base_adjust_soft4` | `75a717b05befa0165fd52168955d2ca2` |
| `arm_residual3/build/target_press_quick_deep7_retest04` | `b12df2e8daa982d539a3ef3609c6d20d` |

实跑验证：run `20261214_174341_680428` 用 5 步到近站（`scene_4 tx=.478 ty=-.075`），
每一步下发指令与 retest04b 预测逐一吻合，随后成功规划并自动 PRESS。
同机只读快照为 `BASELINE_20261214_1748`（25 文件全部 md5 校验通过）。

---

## 6. 预编译二进制与重建（可选）

已附带 aarch64 预编译（可直接运行）：`base_adjust_soft4`、`leg_speed_probe`、
`target_press_quick_deep7_retest04`、`read_state_pose`、`read_state_pose_safe`、
视觉 `stream_fast`/`stream_rgbd`。

如需在本机重建（脚本内含 `--check` 自检，只编译不运动）：
```bash
bash GuideBot_goal_press_11/build_quick_soft4.sh               # base_adjust_soft4
bash GuideBot_goal_press_11/arm_residual3/build_quick_deep7_retest04.sh  # 手臂控制器
bash GuideBot_arm_geometry_01/build_read_state_pose.sh         # 读状态
bash GuideBot_arm_geometry_01/build_read_state_pose_safe.sh
# 视觉推流二进制: stream_fast.cpp（g++ + RealSense/OpenCV），按现场 SDK 编译
```

---

## 7. 完整性校验

```bash
md5sum -c MANIFEST.md5
```
