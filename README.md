# ELEPRESS2 — G1 电梯按钮自主按压 (retest0605 / 0609 / 视觉 v9 / v8 / v7 / v4 / v3 / 0604 / 0603 / 学习成功轨迹版)

宇树 G1 EDU+ 人形机器人**自主按电梯按钮**的完整可运行包。本仓库包含
`run_forward_soft_r3z0608retest06.py` 与 `run_forward_soft_r3z0608retest0602.py`
这两个“学习历史成功站位/接近轨迹”版本所依赖的全部代码、C++ 源/头文件、
预编译 aarch64 二进制、URDF/网格、视觉服务与配置（同时保留上一版 retest04b
及其依赖作历史参考）。

> **版本说明**：retest06 基于 04b05（04b04 + lock04 视觉 + 放宽偏斜转向阈值），
> 并把 56 个历史成功站位/51 条成功接近序列写入 `learned_approach_r3z0608retest06.py`；
> retest0602 再把 2026-12-14 19:55 两次成功实跑的站位/轨迹加入新文件
> `learned_approach_r3z0608retest0602.py`（共 58 个成功站位），并把偏斜转向阈值
> 学习放宽到 15.5°。**运行 06/0602 时必须使用 `approach_scene_avg_nodepth4_lock04.py`**
> （04b 用的是 `approach_scene_avg_nodepth4_lock.py`，两者都在包内）。
> **retest0603** 是 0602 的候选改进版（新增文件，0602 完全未动）：放宽手臂接近路径
> 离墙间隙 2.5cm→1.5cm（`hover_search_r3b.py` + `press_contact_planner_wiggle8.py`，
> 与 C++ 运行时按压前 1.5cm 守卫一致；按压深度 -29.3mm / 四向反复扫按不变），并把
> 近站微调步幅缩小到 1.2~2.5cm、锁定目标 x=.480，减少最后几厘米前进/后退来回抖；
> 已离线回放验证但尚未实跑验证。运行 0603 同样使用 `lock04` 视觉。
> **retest0604** 是 0603 的候选改进版（全新文件，0603 完全未动）：按压再深 2mm
> （-29.3mm→-31.3mm，`press_contact_planner_wiggle9.py`），同时把手臂规划肩俯仰
> 人工边界 -1.60→-1.85rad 并配套新二进制 `deep8r2`（接触面限位 -33mm，
> `target_press_quick_deep8_retest04`）；其余接近/视觉/底盘/速度/守卫与 0603 相同。
> 运行 0604 同样使用 `lock04` 视觉。
> **retest0605** 是 0604 的候选改进版（全新文件，0604 完全未动）：把 C++ 按压前贴墙
> 守卫 1.5cm→1.0cm（修 hover 阶段 14.95mm 误停；同步 `--verify-plan` 下限 .025→.010），
> 并把手臂对准目标右移 0.3cm（`AIM_LEFT_M .040→.037`）、下移 0.3cm
> （`RAISE_Z_M .005→.002`）；3 轮上下左右扫按（含向下用力扫）沿用 wiggle9 不变。
> 运行 0605 同样使用 `lock04` 视觉。
> **视觉 v2（全新文件，旧视觉代码完全未动）**：新增 `round_button_target_v2.py`、
> `wall_tracking_v2.py`、`wall_target_v2.py`、`panel_web_v2.py`、`start_v2.py`：
> 每帧全帧成对圆检测并做多帧一致确认（稳定圆形），对比度门限 36 拒绝机器人头蓝环反光；
> 当前帧稳定成对按键不再被旧参考位置/外观门限拒绝，行走靠近时的位移与缩放可连续识别。
> 启动方式见第 4 节（端口仍 8765，`lock04` 透明兼容）。
> **视觉 v3（历史参考；全新文件，旧版与 v2 完全未动）**：新增
> `round_button_target_v3.py`、`wall_tracking_v3.py`、`wall_target_v3.py`、
> `panel_web_v3.py`、`start_v3.py`：先在全分辨率定位竖直黑色按键长条（排除边缘截断/
> 非暗色长条），再只在长条 ROI 内用轮廓+Hough 找银色圆按钮（远处小按钮也能同时检出
> 上下两个）；HSV 蓝色高饱和亮区占比过滤蓝光反射；上下按钮互最近配对确定
> upper/lower，锁定角色后不允许切到另一个按钮，跳变超过约 1.8 倍半径直接拒绝，
> 配对丢失时继续单按钮锁定；转弯/移动后重新捕获需连续两帧几何一致才重新锁定。
> 对旧参考的位置/面积/外观硬门限在长条锁定候选中不再生效，因此走进电梯/转向后
> 仍能稳定识别；启动方式见第 4 节。
> **视觉 v4（历史参考；全新文件，v3/v2/旧版完全未动）**：新增
> `round_button_target_v4.py`、`wall_tracking_v4.py`、`wall_target_v4.py`、
> `panel_web_v4.py`、`start_v4.py`：专门抗强反光/眩光/低对比度/模糊/噪声/压缩。
> 仍先定位黑色长条（新增相对暗度回退与容缝，反光把长条切段也能连起来），但只允许
> 在长条框内找圆（候选+外环全部必须在条内）；多方法集成投票（CLAHE 对比度增强、
> 阈值/二值化、顶帽、Otsu、Canny 轮廓、Hough），至少 2 类方法或 3 票一致才通过；
> 严格对比度/边缘/径向支持门控 + 鲜艳 LED 蓝掩膜过滤头环反光；配对投票置信度过滤
> 防止弱误检抢走另一颗按钮；复用长条框需通过暗度验证，丢失时允许 ≤0.25s 预测保持
> 不漂移。离线 12 种退化（眩光/低对比/模糊/伽马/噪声/JPEG/光斑）测试 216/216 命中、
> 空房间 0 误检；启动方式见第 4 节。
> **视觉 v5（已由 v6/v7 取代；全新文件，v4 及旧版完全未动）**：新增
> `round_button_target_v5.py`、`wall_tracking_v5.py`、`wall_target_v5.py`、
> `panel_web_v5.py`、`start_v5.py`：锁定后走局部 ROI 快路径（~7ms/帧，连续帧锁定不丢按钮），
> 预测/跳变门限随速度放大、漏检预测保持 ≤0.45s。
> **视觉 v6（已由 v7 取代；全新文件，v5/v4/旧版完全未动）**：新增
> `round_button_target_v6.py`、`wall_tracking_v6.py`、`wall_target_v6.py`、
> `panel_web_v6.py`、`start_v6.py`：v4 先验定点 + v3 黑色长条跟踪 + 上下行跳变拒绝
> （角色变化/垂直门/水平门/半径比，连续10次拒绝才重新武装）。
> **视觉 v7（已由 v8/v9 取代；全新文件，v6/v5/v4/v3/v2/旧版完全未动）**：新增
> `round_button_target_v7.py`、`wall_tracking_v7.py`、`wall_target_v7.py`、
> `panel_web_v7.py`、`start_v7.py`：**v4 作为导航结束的先验**（稳健定点上下行按钮一次），
> 之后改用 **v2 的银色圆+光流跟踪**（每帧绝对圆测量，不累积条带偏移漂移；约 15-19ms/帧）；
> v7 层跳变拒绝：角色变化直接拒、垂直门 max(8,1.0×半径)px（上下键相距约 4 半径）、
> 水平门 max(28,1.6×半径)+速度项、半径比 0.5~2.0、未配对单点再获取垂直跳拒绝；
> 漏检时预测保持 ≤0.45s，连续 10 次拒绝才重新武装。离线 70 帧测试（正常/快速/噪声/
> 上方遮挡陷阱）：0 次上下行跳变，跟踪误差 mean≈0.09px；启动方式见第 4 节。
> **视觉 v8（全新文件，v7 及更早完全未动）**：新增 `round_button_target_v8.py`、
> `wall_tracking_v8.py`、`wall_target_v8.py`、`panel_web_v8.py`、`start_v8.py`：
> 修 v7 走路偶发漂移——① 弱分支（local_circle_flow / single_reacquire / 未配对）需
> 连续两帧速度补偿后几何一致（残差 ≤max(5,0.35r)，半径比 0.8~1.25，间隔 ≤0.12s）才转为
> `v8_weak_confirmed_*` 测量，未确认帧发 `v8_temporal_hold`（`measurement_valid=False`）；
> ② 成对强结果（`v2_full_pair_stable`/`v2_pair_reacquire`）直接采信并重锚；
> ③ weak-only 持续 >0.8s 触发 v4 re-anchor；④ hold 帧只显示预测位置，不喂 Kalman/
> 稳定度窗口。离线 70 帧测试（正常/快速/噪声/遮挡陷阱/眩光）：0 跳变，
> 非 hold 误差 mean≈0.06px；启动方式见第 4 节。
> **视觉 v9（当前推荐；全新文件，v8 及更早完全未动）**：新增
> `round_button_target_v9.py`（复用 v8 跟踪器）、`wall_tracking_v9.py`（v8 同跟踪，
> `vision_variant=wall_vision_auto_acquire_v9`）、`wall_target_v9.py`、`panel_web_v9.py`、
> `start_v9.py`：**启动即自动识别，无需任何人工冻结/框选/保存/标定**。
> 若已有 `wall_target/current.json` 仍优先使用；没有参考时从实时画面用 v4 黑条+银色圆对
> 检测自动取 `upper` 圆按钮、自动算深度并在内存生成参考（`auto_acquired=True`，
> 只采一次保持 tracker key 稳定），之后走 v8 的 v4 先验 + 一致性校验 v2 跟踪；
> 画面暂无按钮时输出 `search_mode=auto_acquire_search`、`reference_saved=False`，
> 按钮一出现约 2 帧内自动锁定（`round_button_auto_lock`）。`detected`/`reference_saved`/
> `updated_at`/`center_filtered` 等字段与旧驱动完全兼容（`lock04` 透明可用）。
> 离线验证：自动参考 center=[406.7,273.2]、r=18.28、upper、depth=0.564m，与人工保存参考一致；
> 启动方式见第 4 节。
> **retest0609（全新文件，0605 完全未动）**：只把 0605 中“无历史且持续识别不到按钮”
> 的恢复分支从盲退改为盲进（每次 5cm，最多 60cm，到达上限即停车不再后退），其余
> 接近/按压/视觉/底盘/守卫逻辑与 0605 完全一致，配合视觉 v3 使用。
> 另一个仓库 `ELEPRESS` 里的 r3z02/r3z03 是不同版本，两边不要混用。
> retest04 / retest04b 与 wiggle6 仅作历史参考保留。

> ⚠️ **安全**：本包所有运动均为**人工启动**。运行脚本在终端等待人工输入 `RUN` 才会
> 让底盘/手臂运动；不存在自动上电即动。实跑前必须先确认机器人站位、周围无人，
> 且停掉其他导航/控制进程（`guidebot-nav-guard`、`target_press*`、`base_adjust*`、
> `right_arm_*` 等，脚本会自检并拒绝启动）。

---

## 1. 目录结构（必须保持“兄弟目录”布局）

仓库根目录应与运行时 `$HOME` 下的这 6 个 `GuideBot_*` 目录**同级**：

```
ELEPRESS2/                          # = $HOME (或任意工作根)
├── GuideBot_goal_press_11/         # ★ 主流程
│   ├── run_forward_soft_r3z0608retest06.py   # ★ 入口(06): 学习56成功站位/轨迹
│   ├── run_forward_soft_r3z0608retest0602.py # ★ 入口(0602): 再学习19:55两次成功(58站位)
│   ├── run_forward_soft_r3z0608retest0603.py # ★ 候选入口(0603): 近站细步+1.5cm间隙放宽(未实跑)
│   ├── run_forward_soft_r3z0608retest0604.py # ★ 候选入口(0604): 在0603上按压+2mm/肩俯仰-1.85(深按)
│   ├── run_forward_soft_r3z0608retest0605.py # ★ 候选入口(0605): 0604 + 按压前守卫1.0cm + 对准右/下0.3cm
│   ├── run_forward_soft_r3z0609.py           # ★ 推荐入口(0609): 0605 + 找不到按钮时盲进60cm不后退
│   ├── learned_approach_r3z0608retest06.py   # 06学习参考模块
│   ├── learned_approach_r3z0608retest0602.py # 0602学习参考模块(含两次新成功轨迹)
│   ├── run_forward_soft_r3z0608retest04b.py  # 历史参考(冻结版 04b 入口)
│   ├── run_forward_soft_r3z0608retest04.py   # 历史参考 (旧入口, 勿用)
│   ├── run_residual3.py            # 模块路径/工具 (被主流程 import)
│   ├── approach_scene.py           # 墙面观测 (被 run_residual3 import)
│   ├── approach_scene_avg_nodepth4_lock04.py # ★ 06/0602/0603 现用视觉观测 (宽帧RANSAC法向)
│   ├── approach_scene_avg_nodepth4_lock.py   # 04b 视觉观测 (历史参考)
│   ├── stance.py                   # 站位搜索
│   ├── press_contact_planner_wiggle7.py      # ★ 04b/06/0602 按压规划 (1cm半径3轮四向扫, ≥10次深按)
│   ├── press_contact_planner_wiggle8.py      # ★ 0603 按压规划 (wiggle7 + 1.5cm hover间隙)
│   ├── press_contact_planner_wiggle9.py      # ★ 0604 按压规划 (按压目标-31.3mm + 肩俯仰-1.85)
│   ├── press_contact_planner_wiggle6.py      # 历史参考 (旧规划, 勿用)
│   ├── base_adjust_soft4.cpp       # 底盘微调源码
│   ├── base_policy.hpp / goal_policy.hpp
│   ├── leg_speed_probe.cpp
│   ├── arm_residual3/              # 手臂控制器
│   │   ├── target_press_quick_deep7_retest04.cpp
│   │   ├── target_press_quick_deep8_retest04.cpp   # 0604 手臂控制器源码
│   │   ├── target_press_quick_deep9_retest05.cpp   # 0605 手臂控制器源码(按压前守卫1.0cm)
│   │   ├── acquire_settle2.hpp / contact_guard_quick_r3g.hpp /
│   │   │   contact_retreat_policy.hpp / press_guard.hpp / press_guard_r2.hpp /
│   │   │   quick_timing.hpp
│   │   ├── build_quick_deep7_retest04.sh
│   │   ├── build_quick_deep8_retest04.sh
│   │   ├── build_quick_deep9_retest05.sh
│   │   └── build/target_press_quick_deep7_retest04   # 预编译 aarch64
│   │       ├── build/target_press_quick_deep8_retest04 # 0604 预编译 aarch64
│   │       └── build/target_press_quick_deep9_retest05 # 0605 预编译 aarch64
│   └── build/
│       ├── base_adjust_soft4        # 预编译 aarch64
│       └── leg_speed_probe          # 预编译 aarch64
├── GuideBot_arm_geometry_01/       # 运动学 / 可达 / 净空 / 读状态
│   ├── kinematics.py / reach110_50_plan.py / reach_clearance.py
│   ├── floor_reference.py / model_body_bounds.json   # 手臂规划/净空所需模型参数
│   ├── tracking_bias.hpp
│   ├── read_state_pose.cpp / read_state_pose_safe.cpp (+ build 脚本, 预编译)
│   ├── build/read_state_pose, build/read_state_pose_safe
│   └── official_mesh/right_wrist_roll_rubber_hand.STL
├── GuideBot_arm_preset_01/native/  # 手臂原生控制头文件 (7 个 .hpp)
├── GuideBot_wall_target_press_01/  # 按压规划依赖: hover_search_r3 / hover_search_r3b(0603) / gravity_model / press_planner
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
   视觉 v9 不需要人工保存目标参考：无 `wall_target/current.json` 时自动从实时画面
   获取上行圆按钮参考；只有想固定某一按键时才需在 `/wall` 页冻结框选保存（可选）。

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

视觉 v2（推荐；旧 `panel_web.py` 与旧视觉模块保留未改）：

```bash
cd GuideBot_vision_fast_20261213b
pkill -f '[p]anel_web\.py'
pkill -f '[p]anel_web_v2\.py'
sleep 1
/usr/bin/python3 start_v2.py          # 后台拉起 panel_web_v2.py，监听 :8765（preview_v2.log）
```

- v2 新增：`round_button_target_v2.py`（全帧成对圆检测+多帧稳定确认，对比度门限36抗蓝环反光）、
  `wall_tracking_v2.py`（成对按键跳过旧参考位置/外观硬门限，保留尺寸/深度归一化）、
  `wall_target_v2.py`（v2 路由）、`panel_web_v2.py`（模块别名入口）、`start_v2.py`（启动器）。

视觉 v3（历史参考；黑色长条引导 + 全分辨率圆检测 + 抗蓝光 + 防跳变锁定）：

```bash
cd GuideBot_vision_fast_20261213b
pkill -f '[p]anel_web'                # 停掉旧版/v2/v3 任一视觉服务
sleep 1
/usr/bin/python3 start_v3.py          # 后台拉起 panel_web_v3.py，监听 :8765（preview_v3.log）
ps -eo pid,args | grep '[p]anel_web'  # 应看到 panel_web_v3.py
```

- v3 新增（均在 `GuideBot_vision_fast_20261213b/`）：
  - `round_button_target_v3.py`：黑色长条检测 → 长条 ROI 内银色圆按钮检测（轮廓+Hough，
    全分辨率）→ 对比度/暗环/边缘/蓝光占比过滤 → 上下互最近配对 → 角色锁定、
    跳变拒绝（约 1.8 倍半径）、配对丢失时单按钮续航、连续两帧一致才重新捕获。
  - `wall_tracking_v3.py`：带 `strip_box` 的锁定候选跳过旧参考位置/面积/外观硬门限，
    保留卡尔曼平滑与视觉稳定度窗口。
  - `wall_target_v3.py`：v3 路由（全分辨率检测，不再半分辨率缩放），其余保存参考/
    诊断接口兼容旧网页。
  - `panel_web_v3.py`：模块别名入口（复用旧 `panel_web` 网页/HTTP 接口）。
  - `start_v3.py`：启动器（检测到已有 `panel_web*.py` 时拒绝重复启动）。
- 网页/端口不变：`http://<机器人IP>:8765/`、`/wall`；已保存的参考 JSON 可直接继续用，
  重新人工选取保存也自动走 v3（建议选上行按钮保存）。
- 切换回旧版/v2 时先 `pkill -f '[p]anel_web'`，再分别 `start.py` / `start_v2.py`。

视觉 v4（历史参考；抗强反光/低对比度/模糊的黑色长条圆按钮集成检测）：

```bash
cd GuideBot_vision_fast_20261213b
pkill -f '[p]anel_web'                # 停掉旧版/v2/v3/v4 任一视觉服务
sleep 1
/usr/bin/python3 start_v4.py          # 后台拉起 panel_web_v4.py，监听 :8765（preview_v4.log）
ps -eo pid,args | grep '[p]anel_web'  # 应看到 panel_web_v4.py
```

- v4 新增（均在 `GuideBot_vision_fast_20261213b/`）：
  - `round_button_target_v4.py`：黑色长条绝对+相对暗度双路径定位（容缝合并）、
    长条内 CLAHE/阈值/顶帽/Otsu 多方法圆检测 + 多投票融合、严格对比度与边缘支持门控、
    鲜艳蓝 LED 掩膜、长条框内限定的复用验证、上下配对投票置信度过滤。
  - `wall_tracking_v4.py`：同 v3 关联/卡尔曼/稳定度，`vision_variant=wall_vision_black_strip_v4`。
  - `wall_target_v4.py`：v4 路由；`panel_web_v4.py`/`start_v4.py`：入口与启动器。
- 网页/端口/API/`version` 字段不变，0609/0605 驱动透明兼容；离线 12 种退化
  216/216、空房间 0 误检。切换回 v3 先 `pkill -f '[p]anel_web'` 再 `start_v3.py`。

视觉 v7（历史参考；v4 先验定点 + v2 圆检测/光流跟踪 + 上下行跳变拒绝）：

```bash
cd GuideBot_vision_fast_20261213b
pkill -f '[p]anel_web'                # 停掉旧版/v2~v7 任一视觉服务
sleep 1
/usr/bin/python3 start_v7.py          # 后台拉起 panel_web_v7.py，监听 :8765（preview_v7.log）
ps -eo pid,args | grep '[p]anel_web'  # 应看到 panel_web_v7.py
```

- v7 新增（均在 `GuideBot_vision_fast_20261213b/`）：
  - `round_button_target_v7.py`：v4 先验采集（`v4_prior_*`）成功后用 v2 跟踪器逐帧
    跟踪（`v2_full_pair_stable` / `v2_local_circle_flow`，绝对测量不漂移）；
    跳变拒绝：role_changed / 垂直门 max(8,1.0r) / 水平门 max(28,1.6r)+1.5|vx|min(age,.15) /
    半径比 0.5-2.0 / 未配对单点再获取垂直跳；连续 10 次拒绝重新武装；
    漏检时 `v7_temporal_hold` 预测保持 ≤0.45s。
  - `wall_tracking_v7.py`：`vision_variant=wall_vision_v4prior_v2track_v7`，
    `role_locked` 候选跳过旧参考位置/面积/外观硬门限。
  - `wall_target_v7.py`：v7 路由；`panel_web_v7.py`/`start_v7.py`：入口与启动器。
- 历史版本 v5（局部 ROI 快路径 ~7ms/帧）与 v6（v4 先验 + v3 跟踪）文件也保留在
  目录中，分别用 `start_v5.py` / `start_v6.py` 启动。

视觉 v8（历史参考；v7 + 弱分支两帧确认 + hold 不入滤波 + v4 重锚）：

```bash
cd GuideBot_vision_fast_20261213b
pkill -f '[p]anel_web'                # 停掉旧版/v2~v8 任一视觉服务
sleep 1
/usr/bin/python3 start_v8.py          # 后台拉起 panel_web_v8.py，监听 :8765（preview_v8.log）
ps -eo pid,args | grep '[p]anel_web'  # 应看到 panel_web_v8.py
```

- v8 新增（均在 `GuideBot_vision_fast_20261213b/`）：`round_button_target_v8.py`
  （weak 分支两帧一致性确认 `v8_weak_confirmed_*`、未确认帧 `v8_temporal_hold`、
  weak-only >0.8s 触发 v4 re-anchor、强成对结果直接采信重锚）、
  `wall_tracking_v8.py`（`vision_variant=wall_vision_v4prior_v2track_v8`，temporal_hold
  帧不更新 Kalman/稳定度）、`wall_target_v8.py`、`panel_web_v8.py`、`start_v8.py`。

视觉 v9（当前推荐；v8 跟踪 + 启动自动识别，无需人工点击/标定）：

```bash
cd GuideBot_vision_fast_20261213b
pkill -f '[p]anel_web'                # 停掉旧版/v2~v9 任一视觉服务
sleep 1
/usr/bin/python3 start_v9.py          # 后台拉起 panel_web_v9.py，监听 :8765（preview_v9.log）
ps -eo pid,args | grep '[p]anel_web'  # 应看到 panel_web_v9.py
```

- v9 新增（均在 `GuideBot_vision_fast_20261213b/`）：
  - `round_button_target_v9.py`：复用 v8 跟踪器（candidates / RoundButtonTracker）。
  - `wall_tracking_v9.py`：同 v8 关联/卡尔曼/稳定度，
    `vision_variant=wall_vision_auto_acquire_v9`。
  - `wall_target_v9.py`：**自动获取参考**。有 `wall_target/current.json` 时优先用旧参考；
    没有时 `auto_reference()` 用 v4 黑条+银色圆对检测从当前帧自动选 `upper` 圆按钮
    （取离画面中心最近的一对）、自动算深度、在内存生成参考并缓存
    `state.auto_wall_reference`，之后走 v8 的 v4 先验 + v2 跟踪管线。
    暂无按钮时 `search_mode=auto_acquire_search`、`reference_saved=False`；
    锁定后 `round_button_auto_stable/lock/search`、`reference_saved=True`，
    `auto_reference` 字段标明是否自动参考；`/api/wall/status` 其余字段兼容旧驱动。
  - `panel_web_v9.py`/`start_v9.py`：入口与启动器（`panel_web_v9` 同样写死
    `/home/lxy/...` 路径，换机按第 3 节修改）。
- 依赖闭包：v9 的 `round_button_target_v9.py` 导入 `round_button_target_v8.py`，
  `wall_tracking_v9.py` 来自 v8，v8 又依赖 v4/v2（均已在包内）。
- 网页/端口/API 不变：`http://<机器人IP>:8765/`、`/wall`；v9 启动后
  `http://<机器人IP>:8765/wall` 直接显示自动跟踪，无需在页面做任何操作。

---

## 5. 运行按压流程

```bash
cd GuideBot_goal_press_11
# 推荐(0609): 0605 + 识别不到按钮时先盲进最多60cm、不后退（配合视觉 v3）
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0609.py
# 候选改进版(0605): 0604 + 按压前守卫1.0cm + 对准右移/下移0.3cm
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0608retest0605.py
# 0604: 在0603基础上按压再深2mm+肩俯仰规划范围-1.85rad（深按）
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0608retest0604.py
# 0603: 近站细步(1.2~2.5cm)+接近路径离墙限1.5cm，减少最后来回微调
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0608retest0603.py
# 0602: 已学习 58 个成功站位/两次新成功轨迹
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0608retest0602.py
# 或 06: 学习 56 个成功站位
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0608retest06.py
# 历史参考: 04b 冻结版
# OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z0608retest04b.py
```

流程（终端会打印状态，**在提示处由人工输入 `RUN` 放行**）：

1. 视觉观测确定目标按钮与墙面法向（`[WAIT_VISION]`/`[WAIT_SCENE]` 阶段保持停车）。
   retest06/0602 使用 `approach_scene_avg_nodepth4_lock04.py`（全帧深度 RANSAC
   墙面法向 + 近距高度锁定），启动会打印 `[LEARN]` 学习参考摘要。
2. 底盘用 `build/base_adjust_soft4` 小步对中逼近（速度仅 `.25/.30` m/s，带漂移/急停守卫）。
   retest04b 的接近策略：横向站点 `ty=-6.5cm`（配合手臂 `AIM_LEFT_M=+4cm`，目标 y≈-0.025
   可达），站位带 `tx 0.466~0.486m`；只在近站、有真实法向的可行区才调用手臂规划，
   同一站位失败结果不重复计算；失败原因定向调站位（贴墙→后退，IK/不可达→前移）；
   近站后异常跳变的粗测帧用 `[SANITY]` 丢弃；可重试的预检错误不再直接退出。
   retest06/0602 的接近策略按学习日志调整：目标站位 **x=48.5cm**、停站带
   **x 47.1~50.3cm / ty -13.0~-1.5cm**、规划带 x 44.0~51.2cm / y -13.5~+2.5cm；
   远段(≥0.85m)先 planned 走到 **x≈55cm** 再小步进站；06 在偏斜 >13.8° 时小角度
   摆正，0602 按两次成功实跑放宽到 **>15.5°**（投影视野守卫保留，看不清按钮 >17.2°）。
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

### 5.2 retest06 / retest0602 关键 md5（2026-12-14 20:07）

| 文件 | md5 |
| --- | --- |
| `run_forward_soft_r3z0608retest06.py` | `62e4570bd8a8842b96404d261bb01bf8` |
| `learned_approach_r3z0608retest06.py` | `e31d3c78fd7671cbc67265d12f23f453` |
| `run_forward_soft_r3z0608retest0602.py` | `bb7289441e4ebb9d6921c19729527d09` |
| `learned_approach_r3z0608retest0602.py` | `b3bee2f75339cf0af3c873a3a952dd5e` |
| `approach_scene_avg_nodepth4_lock04.py` | `1c8d09973f1fdc86b3d9a35c1db15904` |
| `press_contact_planner_wiggle7.py` | `ffd6e02a39fadefea1d8c6ac64f9ee6f` |
| `build/base_adjust_soft4` | `75a717b05befa0165fd52168955d2ca2` |
| `arm_residual3/build/target_press_quick_deep7_retest04` | `b12df2e8daa982d539a3ef3609c6d20d` |

实跑记录：retest06 于 2026-12-14 19:55 成功两次
（`20261214_195518_764716` 4 步到站、`20261214_195753_613949` 3 步到站），
成功原始站位为 (.4826,-.0935,.3897) 与 (.4928,-.0907,.3900)，
已写入 `learned_approach_r3z0608retest0602.py`（58 个成功站位 + 两次完整轨迹）。

### 5.3 retest0603 候选版（近站细步 + 1.5cm 间隙放宽）

0602 实跑 `20261214_202152_555598` 中最后 12 步在 x .447~.568 间反复前进/后退：
离线回放显示当前站位高度下手臂可规划窗口仅约 1cm 宽（x<.480 被 hover 路径
离墙 2.5cm 守卫拒绝；x≥.492 在到达 -27mm 深按前 IK 不可达/跳变），而底盘把
2.5~3cm 指令执行成 3~9cm 的带噪声步幅，于是反复跳过窗口。0603 改动（全部为新文件）：
1. `hover_search_r3b.py`：接近路径最小手墙间隙 `.025 → .015`（与 C++
   `deep7_retest04` 运行时按压前 1.5cm 守卫一致），`press_contact_planner_wiggle8.py`
   仅改 import，按压深度 -29.3mm / 3 轮四向扫 / 守卫全部不变；离线回放中
   x=.473/.477 等原本过近失败的场景现在可规划（最小路径间隙 .0185/.0225），
   合成扫描可行窗口扩为 x≈.470~.486。
2. `run_forward_soft_r3z0608retest0603.py`：`AIM_X` .485→.480（放宽窗口中心）；
   过近后退钳位 1.2~2.5cm（原固定 3cm），过远/IK 前移钳位 1.2~2.0cm（原 ≥2.5cm
   最多 15cm），tx≤.56 普通前进封顶 2cm，后退横移限幅，blocked/ALIGN 阈值
   .02→.01 让 1.2cm 细步能真正执行；其余（锁 04 视觉、soft4 底盘、
   deep7_retest04、自动 PRESS、偏斜/异常/恢复）与 0602 相同。

| 文件 | md5 |
| --- | --- |
| `run_forward_soft_r3z0608retest0603.py` | `0ff93c9f946e1dd57e5331d0d97058af` |
| `press_contact_planner_wiggle8.py` | `09623771bd6280cbf6f46a16a3a5c88a` |
| `hover_search_r3b.py` | `2c26bd3378d7a998a8eda95c707fe3e4` |
| `GuideBot_arm_geometry_01/model_body_bounds.json` | `7d30a3628ea8517f89329afad0ccc81a` |
| `GuideBot_arm_geometry_01/floor_reference.py` | `62178ef6156b4821f05c63552af4a68f` |

> 本表末尾两个文件是 06/0602/0603 的手臂规划必需依赖（`hover_search_r3` →
> `reach_clearance` / `reach110_50_plan` 会读取），首版打包时遗漏，现已补齐。

### 5.4 retest0604 候选版（按压 +2mm + 肩俯仰规划范围 -1.85）

retest0603 实跑 `20261214_210916_917096` 对准准确且完整执行 391 路点（含 3 轮
上下左右扫按），但 `接触信号=0`、`surface_limit=0`，最大 raw 力矩仅 2.44Nm；
离线回放发现该场景肩俯仰关节被 wiggle8 的人工规划边界 `-1.60` 顶死，最深接触点
落在瞄准点下方约 48mm。故新建 0604（0603 全部文件未动）：
1. `press_contact_planner_wiggle9.py`：按压再深 2mm（`DEEP_TARGET`
   -0.0293→-0.0313、`DEEP_ACCEPT` -0.0270→-0.0290、`DEEP_FLOOR`
   -0.0298→-0.0318、接触守卫间隙 -0.031→-0.033），肩俯仰规划下界
   `-1.60 → -1.85 rad`（URDF 硬件限位 -3.0892），其余扫按/IK/速度不变。
   同一离线场景新规划端点 -31.43mm、路线最低 -31.59mm、最深接触点距瞄准约 4mm。
2. `target_press_quick_deep8_retest04.cpp` + `build_quick_deep8_retest04.sh` +
   预编译 `build/target_press_quick_deep8_retest04`：接触面限位 -31→-33mm，
   `--verify-contact-plan` 下限 -31.99/-28.99mm，按压路由允许肩俯仰 ≥-1.85；
   其余速度/守卫/阶段与 deep7_retest04 一致。
3. `run_forward_soft_r3z0608retest0604.py`：只替换 import 为 wiggle9 与交接二进制
   为 deep8_retest04，接近/视觉（lock04）/底盘（soft4）/速度/自动 PRESS 与 0603 相同。

| 文件 | md5 |
| --- | --- |
| `run_forward_soft_r3z0608retest0604.py` | `b1b951890dad1db409e6e0a4dad5902d` |
| `press_contact_planner_wiggle9.py` | `1f510ef57a1f0773bb86fcb1503e34da` |
| `arm_residual3/target_press_quick_deep8_retest04.cpp` | `41ecd94dcac44844da4df48c4fd19da0` |
| `arm_residual3/build_quick_deep8_retest04.sh` | `3a6b72c263a71ec6c99aef82c77d6b82` |
| `arm_residual3/build/target_press_quick_deep8_retest04` | `f4ffdeb165fea4313e5ca386836ae8f1` |

> 已知现象（2026-12-14 21:49 实跑 `20261214_214954_185028`）：接近停靠阶段
> C++ 运行时在 `[TARGET_HOVER_BEGIN]` 后报
> `STOP: measured model hand-wall gap below 1.5cm`（手部包络盒最小间隙 14.95mm，
> 阈值 15mm；规划路径该点仅 15.23mm，手臂跟随误差 0.08rad 使其略低于阈值），
> 并非真实撞墙（接触支撑模型间隙仍约 5cm）。如需继续跑可换站位让规划 hover
> 间隙略大，或待后续新版本放宽此按压前守卫/增大 hover 间隙。

### 5.5 retest0605 候选版（按压前守卫 1.0cm + 对准右/下 0.3cm）

在 0604 基础上（全部为新文件，0604 及更早文件未动）：
1. `arm_residual3/target_press_quick_deep9_retest05.cpp`（+ build 脚本/预编译二进制）：
   仅把运行时按压前贴墙守卫 `measured_gap < .015 → .010`（提示改为 `below 1.0cm`），
   `--verify-plan` 下限 `lowest>=.025 → .010` 同步；按压深度/扫按/肩俯仰 -1.85/
   触面限位 -33mm/接触守卫/速度全部同 deep8r2。用 21:49 场景 plan 验证：
   `--verify-plan` rc=0（min_waypoint_gap_m=0.015226）、`--verify-contact-plan` rc=0。
2. `run_forward_soft_r3z0608retest0605.py`：
   - `AIM_LEFT_M .040 → .037`（手臂对准目标右移 0.3cm，-y）；
   - `RAISE_Z_M .005 → .002`（手臂对准目标下移 0.3cm，-z）；
   - 其余代码字节同 0604（wiggle9 按压 +2mm/-1.85、锁定 04 视觉、soft4 底盘、
     自动 PRESS 等均不变）。
3. 扫按方向：wiggle9 原本就是 3 轮 `up / down / right / left` 四向扫按，每个方向
   先离墙侧移、再在偏移处向墙内按到最深深度、最后回最深中心再按（含向下用力扫），
   无需再改；0605 沿用。

| 文件 | md5 |
| --- | --- |
| `run_forward_soft_r3z0608retest0605.py` | `d088823b90bc892d8a1d7f7593e1907f` |
| `arm_residual3/target_press_quick_deep9_retest05.cpp` | `3614407fff3342d05913aaa1c938354b` |
| `arm_residual3/build_quick_deep9_retest05.sh` | `42c9b3d3748d530d3b5be5e7f1500eab` |
| `arm_residual3/build/target_press_quick_deep9_retest05` | `8e24e920ffe1f485389ccf11aa24b1b0` |

### 5.6 视觉 v3 + retest0609（黑色长条引导 / 抗蓝光 / 防跳变 + 找不到先盲进）

视觉 v3（全部为新文件，旧视觉与 v2 完全未动）：
1. `round_button_target_v3.py`：
   - 全分辨率定位竖直黑色长条：逐列暗像素占比找暗列、要求竖直连续高度
     ≥`max(60, .45*h)` 且 ≥`2.5*宽`、比两侧墙面中位灰度暗 ≥12，排除贴画面边缘
     （x≤2 / x≥w-3）和过宽/过窄长条。
   - 只在长条 ROI 内找银色圆按钮：CLAHE + Canny 轮廓圆度/椭圆率过滤 + Hough
     （半径范围 .10~.48 倍条宽），远处小按钮也能同时检出上下两个。
   - 质量门控：按钮中心-外环对比度 ≥36、外环不亮于自适应阈值+10、48 点圆形边缘
     支持 ≥.55、HSV 蓝光高饱和亮区占比（按钮内/外环）≤.20、圆心在长条内部。
   - 上下按钮互最近配对（半径比 .6~1.66、水平差 < .55 倍直径、垂直间距
     1.05~4.8 倍直径），确定 `pair_position=upper/lower`；随后按参考角色锁定。
   - 防跳变：已锁定时仅在上次长条附近搜索，预测位置门限
     `max(24, 1.8*半径)` 且半径比 .5~2.0；超限记 `jump_rejected` 并拒绝换键；
     上下配对断裂时仍可单按钮续锁（`strip_single_lock`，门限 `max(12, 1.5*半径)`）。
   - 转弯/大幅移动导致旧长条超出近邻门时，回退全局搜索；重新锁定需连续两帧
     几何一致（`strip_pair_stable`），避免单帧反光误锁。
2. `wall_tracking_v3.py`：带 `on_black_strip/strip_box` 的锁定候选直接通过旧参考
   位置/面积/外观硬门限（身份由长条+角色锁定保证），其余方形目标与稳定度窗口、
   卡尔曼滤波保持不变；画面叠加 `WALL V03`。
3. `wall_target_v3.py`：`round_button` 路径改为全分辨率直接调用 v3 tracker
   （不再半分辨率缩放），`search_roi` 返回长条框；保存参考/诊断 API 与旧网页兼容。
4. `panel_web_v3.py` + `start_v3.py`：模块别名入口与启动器，端口 8765/数据目录不变。

retest0609（新文件，0605 完全未动；仅一处分支差异）：
- 在“无可用历史/历史过期且连续 ≥4 次看不到按钮”时，由盲退 `-5cm` 改为
  **盲进 `+5cm`**，每次重新测量；累计盲进上限 `BLIND_FORWARD_MAX_M=0.60m`，
  到达上限仍未识别则 `[STOP]` 停车交人工，不再后退。
- 其余近站 `[HOLD]`、`blind/close` 后退找回、SEEK、接近、按压（wiggle9+deep9
  触面限位 -33mm+自动 PRESS）、底盘 soft4、守卫与 0605 逐字节一致。

| 文件 | md5 |
| --- | --- |
| `GuideBot_vision_fast_20261213b/round_button_target_v3.py` | `b38bbe4c3bf2207bd7167d7fe383a3dc` |
| `GuideBot_vision_fast_20261213b/wall_tracking_v3.py` | `f4041e431ac304d9d27f33e265a8e70f` |
| `GuideBot_vision_fast_20261213b/wall_target_v3.py` | `767f8e181dd3a06c6dd03c2e3562d5ec` |
| `GuideBot_vision_fast_20261213b/panel_web_v3.py` | `4cdfecbd6f3c4ec45766d9c62ebe1fb6` |
| `GuideBot_vision_fast_20261213b/start_v3.py` | `12ed3b729c59c03dbc7af145a1a3e1cc` |
| `run_forward_soft_r3z0609.py` | `77c9c1fea62944f18fef78db386063cd` |

### 5.7 视觉 v4（抗强反光集成检测；全部为新文件，v3 及更早完全未动）

1. `round_button_target_v4.py`：
   - 黑色长条：绝对阈值多档 + 逐列占比找暗列（宽度 8~190、排除贴边/无边缘），
     竖直连续允许反光切断的缝隙（`max(24, .16*h)`）；相对路径用列中值对形态学闭运算
     比较找较暗长条，与绝对路径按重叠合并优先更高者。
   - 只在长条框内找银色圆按钮（候选圆及外环采样点全部必须在条内 ±1.5px）：
     CLAHE2 增强图 + 原图的 Canny 轮廓/闭运算、Hough、灰度多档阈值/ Otsu、
     顶帽、CLAHE 阈值多方法原始检测；按位置+半径比聚类并多票投票，至少 2 类方法
     或 ≥3 票且强对比度/支持度才成立。
   - 质量门：按钮-外环原图对比度与 CLAHE 对比度双门、外环不亮于自适应上限、
     多尺度圆边缘支持与径向梯度支持、鲜艳蓝 LED 掩膜占比 ≤0.22。
   - 上下配对增加投票置信度过滤（弱误检不能抢走配对对象）；角色锁定/跳变拒绝/
     单按钮续航/连续两帧再捕获与 v3 一致。
   - 复用上帧长条框先验证仍足够暗（反光/场景变化不沿用旧框）；丢失时 ≤0.25s
     仅当预测圆心仍在长条内才做短期预测保持（`strip_temporal_hold`，
     `measurement_valid=False`）。
   - 离线基准 `/tmp/bench_v4.py`（12 种退化 × 9 帧 18 按钮 + 空房间帧）：
     全部 216/216 命中，空房间全 0 误检。
2. `wall_tracking_v4.py`、`wall_target_v4.py`、`panel_web_v4.py`、`start_v4.py`：
   同 v3 结构的路由/入口/启动器，`vision_variant='wall_vision_black_strip_v4'`、
   `version='wall_vision_continuous_01'` 不变，驱动兼容。

| 文件 | md5 |
| --- | --- |
| `GuideBot_vision_fast_20261213b/round_button_target_v4.py` | `efca0f2182cded633cee4bc033bed6c6` |
| `GuideBot_vision_fast_20261213b/wall_tracking_v4.py` | `3f68ce5ce446712d92e8bf3ed7dbe697` |
| `GuideBot_vision_fast_20261213b/wall_target_v4.py` | `8bc989c2f1272183e0fa79b1f268c359` |
| `GuideBot_vision_fast_20261213b/panel_web_v4.py` | `59d92ca1f01e26d9d14377d5b48fc65c` |
| `GuideBot_vision_fast_20261213b/start_v4.py` | `9207a44b0b7c19efbec570a7814c06a3` |

---

## 6. 预编译二进制与重建（可选）

已附带 aarch64 预编译（可直接运行）：`base_adjust_soft4`、`leg_speed_probe`、
`target_press_quick_deep7_retest04`、`target_press_quick_deep8_retest04`、
`target_press_quick_deep9_retest05`、`read_state_pose`、`read_state_pose_safe`、
视觉 `stream_fast`/`stream_rgbd`。

如需在本机重建（脚本内含 `--check` 自检，只编译不运动）：
```bash
bash GuideBot_goal_press_11/build_quick_soft4.sh               # base_adjust_soft4
bash GuideBot_goal_press_11/arm_residual3/build_quick_deep7_retest04.sh  # 手臂控制器(0603)
bash GuideBot_goal_press_11/arm_residual3/build_quick_deep8_retest04.sh  # 手臂控制器(0604)
bash GuideBot_goal_press_11/arm_residual3/build_quick_deep9_retest05.sh  # 手臂控制器(0605)
bash GuideBot_arm_geometry_01/build_read_state_pose.sh         # 读状态
bash GuideBot_arm_geometry_01/build_read_state_pose_safe.sh
# 视觉推流二进制: stream_fast.cpp（g++ + RealSense/OpenCV），按现场 SDK 编译
```

---

## 7. 完整性校验

```bash
md5sum -c MANIFEST.md5
```
