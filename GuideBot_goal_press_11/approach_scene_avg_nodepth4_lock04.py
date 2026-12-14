# retest04b04 (new file; lock03 and all earlier files untouched): add a WIDE-ROI
# wall-plane normal (global_wall_ransac) computed over the whole depth frame filtered to
# torso height, so body-vs-wall skew is available even when the button is not detected
# or the near-button plane fit fails / is skipped at far range. Offline check on the
# 181118/184509 captures: wide fit is well-conditioned at oblique angles (~55-60deg,
# matching the strongly rotated view), while the old near-button patch restricted to
# |z-z0|<4cm becomes line-like and biased (~35deg). It also agrees with the near fit
# within ~2.5deg on frontal frames. New key 'skew_rad' / 'skew_normal_torso' on every
# returned scene (normal_torso semantics unchanged: still None for coarse scenes so arm
# planning is unchanged). Also exposes wall_normal_now(calibration) to measure wall skew
# from a fresh depth freeze WITHOUT needing button detection.
# retest04b03 (new file; lock02/lock and all other files untouched): same as lock02
# except FAR_COARSE_X_MIN .67 -> 1.05 so the wall-plane normal is available earlier
# in the approach (offline replay of run 180743 scene_1 at x=0.793: plane fit succeeds,
# inlier 0.968). The driver needs a real normal to straighten the base heading toward
# the wall before the final standoff; plane-fit failure still falls back to the coarse
# 2D+depth scene (lock02 behavior).
# retest04b02 (new file; approach_scene_avg_nodepth4_lock untouched): fix the field failure
# where the button was clearly detected but the robot never got a scene and only blind-retreated.
# Root cause measured on run 20261214_180328: (1) the button-center 7x7 patch HAS valid depth
# (~1.155m) but it disagreed with the wall reference (~1.19m) by ~3.5cm, so the old 2cm
# consistency check discarded it and printed the misleading "按钮中心无深度"; (2) with the button
# at the far-left image edge the fallback point is ~0.46-0.54m laterally off-axis in torso frame,
# and the coarse 2D+depth scene was gated to |body_y|<=0.30 so it was refused; (3) the strict
# wall-plane RANSAC over the reflective door near the button then failed (inlier 0.386<0.65)
# -> raised "贴纸附近不符合单一平面" -> driver had no scene and blind-retreated, drifting the
# button out of frame. Changes here ONLY: prefer a valid measured button depth even when it
# differs from the wall reference; widen the coarse lateral gate so an off-axis button still
# yields a target the base can strafe/approach; if the plane fit fails near the button, fall
# back to the 2D+depth coarse scene instead of raising (the driver will not arm-plan without a
# real normal, but it can keep approaching/aligning). Height lock, sync tolerance, retries,
# ranges and the real-normal scene are unchanged from nodepth4_lock.
# r3z0608retest03: copy of approach_scene_avg_nodepth4 that LOCKs the aim to ONE button.
# Field run 15:53 (retest02): as the base closed in, the target height jumped from ~0.39m to
# ~0.31m (scenes 14-17) -> the fingertip went to the LOWER button of the pair and the upper one
# never got pressed. Cause: at close range the saved reference gate widens and latches the
# identical neighbour button. Fix (consumer side, no service change): once torso-forward
# distance x<=_LOCK_ARM_X, arm a height lock on torso z; reject z jumps larger than _LOCK_Z_TOL
# (~4.5cm; the partner is ~7.5cm away) and HOLD the locked (upper) height, while still using
# the current x,y (stacked buttons share x,y). A persistent change (>=_LOCK_REARM rejects)
# re-arms so a genuinely new target is not blocked forever. Only torso z of the aiming target is
# touched; normals, depth fallback, sync handling, retries are byte-identical to nodepth4.
"""r3w vision: fix the persistent '贴纸与深度图不同步' that made the robot blind-walk into
the wall.

approach_scene_avg.observe() checks the freeze-vs-wall SEQUENCE sync with a strict `>2`
(line 60) and RAISES whenever the wall/target pipeline trails the camera by >2 frames.
Measured live 2026-12-14: snap.sequence == camera sequence EXACTLY (d=0) but wall.sequence
LAGS by 1-3 frames (d alternated 1,3,1,3,3,3) -> ~2/3 of observations raised. nodepth3 then
fell back to a synthetic blind-forward scene with a CONSTANT target x=0.57m; because that
target never shrinks with real distance, the base kept stepping 8cm and overshot into the
wall until the 300cm cap ("挨得太近").

This is the SAME 1-3 frame wall-pipeline lag StableVisionWatch already relaxed for vision.json
(r3t). This module reproduces approach_scene_avg.observe VERBATIM and relaxes ONLY that sync
tolerance (2 -> SYNC_TOL=6): a genuinely stalled wall pipeline keeps growing the gap without
bound and is still caught, and the updated_at / target_result_stale checks are unchanged. The
real RANSAC wall-plane normal (DEPTH_FALLBACK still uses the wall reference depth) is preserved
so prepare() can plan the arm -- a depth-only or fabricated normal cannot (verified: prepare
needs a real normal_torso). No synthetic blind-forward fallback: if a real measurement cannot
be obtained, raise so the driver HOLDs / re-measures instead of walking blindly into the wall.
New file; approach_scene_avg / *_nodepth / *_nodepth2 / *_nodepth3 untouched."""
from pathlib import Path
from urllib.request import build_opener, ProxyHandler, Request
import json, time, numpy as np, cv2
_LOCK = {'armed': False, 'z': None}
_LOCK_ARM_X = 0.85     # arm the height lock once torso-forward distance x <= this (m)
_LOCK_Z_TOL = 0.045    # reject a torso-z jump bigger than this (partner button ~7.5cm away)
_LOCK_REARM = 10       # consecutive rejects -> assume lock was wrong, re-arm to current
_lock_rej = 0
def _apply_lock_body(body):
    global _lock_rej
    b = np.asarray(body, float).copy()
    x = float(b[0]); z = float(b[2])
    if not np.isfinite(x) or x > _LOCK_ARM_X:
        return b   # far: track freely, do not lock yet
    if not _LOCK['armed']:
        _LOCK['armed'] = True; _LOCK['z'] = z; _lock_rej = 0
        return b
    if abs(z - _LOCK['z']) <= _LOCK_Z_TOL:
        _LOCK['z'] = 0.9 * _LOCK['z'] + 0.1 * z; _lock_rej = 0
        return b
    _lock_rej += 1
    if _lock_rej >= _LOCK_REARM:
        _LOCK['z'] = z; _lock_rej = 0   # persistent -> accept new height
        return b
    print('[TARGET_LOCK] 目标高度跳变 z=%.3f vs 锁定上行键 %.3f（差%.0fmm），判定顶到邻键，保持锁定高度'
          % (z, _LOCK['z'], abs(z-_LOCK['z'])*1000), flush=True)
    b[2] = _LOCK['z']
    return b
BASE = 'http://100.101.36.77:8765'
SYNC_TOL = 12         # wall pipeline trails camera by 1-3 frames; raised 2->12. Over this we DON'T fail on
                      # sync alone: if the detection is still fresh we proceed (warn). A truly frozen wall
                      # pipeline is caught by the updated_at/stale check, not by this frame-count heuristic.
RETRIES = 3           # re-freeze a few times on a transient miss before giving up
RETRY_DT = .12
FAR_COARSE_X_MIN = 1.05  # beyond this the 2D+depth coarse scene is returned before any plane fit
COARSE_X_MIN = .12      # near limit for the coarse/plane-fallback scene (driver stops at tx<.12)
COARSE_X_MAX = 2.0
COARSE_Y_MAX = 1.20     # retest04b02: was .30; buttons at the image edge are ~0.5m off-axis
WALL_SKEW_MIN_INLIERS = 300
WALL_SKEW_MIN_FRAC = .12
WALL_SKEW_MAX_RES_M = .012


def _ransac_wall_normal(depth, camera, calibration):
    """retest04b04: robust wall-plane normal from the WHOLE depth frame (4px grid),
    restricted to torso front/height so floor/ceiling are excluded. Unlike the near-button
    fit it does not slice depth around z0, so its normal stays well-conditioned at oblique
    angles. Returns dict with normal_torso and skew_rad (same sign convention as
    wall_skew_rad: atan2(-n_y, -n_x), positive => rotate CCW/left to square)."""
    T = np.asarray(calibration['T_torso_from_camera'], float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('相机变换需要重新验证标定')
    fx, fy, cx, cy = camera['fx'], camera['fy'], camera['cx'], camera['cy']
    du = camera['depth_units_m']
    h, w = depth.shape[:2]
    ys, xs = np.mgrid[0:h:4, 0:w:4]
    z = depth[ys, xs] * du
    mask = (z > .25) & (z < 2.3)
    xs = xs[mask]; ys = ys[mask]; z = z[mask]
    if z.size < WALL_SKEW_MIN_INLIERS:
        raise ValueError('深度有效点不足')
    pts_cam = np.column_stack(((xs - cx) / fx * z, (ys - cy) / fy * z, z))
    pts = pts_cam @ T[:3, :3].T + T[:3, 3]
    keep = (pts[:, 0] > .20) & (pts[:, 0] < 2.5) & (pts[:, 2] > -.05) & (pts[:, 2] < 1.30)
    pts = pts[keep]
    if pts.shape[0] < WALL_SKEW_MIN_INLIERS:
        raise ValueError('墙面候选深度点不足(%d)' % pts.shape[0])
    if pts.shape[0] > 8000:
        pts = pts[np.random.default_rng(1).choice(pts.shape[0], 8000, replace=False)]
    rng = np.random.default_rng(17); best = np.zeros(len(pts), bool); found = False
    for _ in range(220):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c - a); norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        if n @ a > 0:
            n = -n
        if n[0] > -.5 or abs(n[2]) > .4:
            continue
        m = np.abs((pts - a) @ n) < .008
        if m.sum() > best.sum():
            best = m; found = True
    if (not found or best.sum() < WALL_SKEW_MIN_INLIERS
            or best.mean() < WALL_SKEW_MIN_FRAC):
        raise ValueError('深度中未找到足够大的墙面(内点%d/%d)' % (int(best.sum()), len(pts)))
    mean = pts[best].mean(0)
    n = np.linalg.svd(pts[best] - mean, full_matrices=False)[2][-1]
    if n @ mean > 0:
        n = -n
    res = float(np.percentile(np.abs((pts[best] - mean) @ n), 90))
    if not np.isfinite(res) or res > WALL_SKEW_MAX_RES_M:
        raise ValueError('宽视野墙面平面拟合不稳定(%.1fmm)' % (res * 1000))
    if n[0] >= -.5:
        raise ValueError('墙面法向不朝向机身')
    skew = float(np.arctan2(-n[1], -n[0]))
    return dict(normal_torso=n.tolist(), skew_rad=skew, skew_method='global_wall_ransac',
                skew_plane_support=int(best.sum()), skew_depth_points=int(len(pts)),
                skew_inlier_ratio=float(best.mean()), skew_plane_p90_m=res)


def _add_skew_fields(scene, skew_info):
    if skew_info:
        for k in ('skew_rad', 'skew_method', 'skew_plane_support',
                  'skew_depth_points', 'skew_inlier_ratio', 'skew_plane_p90_m'):
            if k in skew_info:
                scene[k] = skew_info[k]
        scene['skew_normal_torso'] = skew_info.get('normal_torso')
    return scene


def wall_normal_now(calibration, scene='lab'):
    """retest04b04: freeze a fresh depth frame regardless of button detection and fit
    the wide wall plane. Raises ValueError if the camera/depth is unavailable or no
    reliable wall plane is found."""
    op = build_opener(ProxyHandler({}))
    status = json.load(op.open(BASE + '/api/status', timeout=.8))
    if not status.get('ready') or status.get('age_s', 10) > .25:
        raise ValueError('相机图像已过期')
    if not calibration.get('usable_for_conversion'):
        raise ValueError('相机到机身转换需要重新验证标定')
    req = Request(BASE + '/api/freeze', data=json.dumps({'scene': scene}).encode(),
                  headers={'Content-Type': 'application/json'})
    snap = json.load(op.open(req, timeout=2)); folder = Path(snap['capture'])
    camera = json.loads((folder / 'camera.json').read_text())
    depth = cv2.imread(str(folder / 'depth_aligned_u16.png'), -1)
    if depth is None:
        raise ValueError('深度图缺失')
    for k in ['width', 'height', 'fx', 'fy', 'cx', 'cy']:
        if abs(camera[k] - calibration['camera'][k]) > .05:
            raise ValueError('相机内参已改变，需要重新验证标定')
    if any(abs(x) > 1e-10 for x in camera.get('distortion_coeffs', [])):
        raise ValueError('当前畸变模型未适配')
    info = _ransac_wall_normal(depth, camera, calibration)
    info.update(capture=str(folder), sequence=snap['sequence'],
                measured_monotonic=time.monotonic())
    return info


def _coarse_scene(point, body, good, span, u, v, depth, snap, folder, wall, nsamp, reason=None,
                  skew_info=None):
    d = dict(target_camera_m=point.tolist(), target_torso_m=_apply_lock_body(body).tolist(), normal_torso=None,
             coarse_depth_only=True, depth_support=int(good.size), depth_span_m=span,
             target_pixel=[u, v], frame_wh=[depth.shape[1], depth.shape[0]], sequence=snap['sequence'],
             capture=str(folder), measured_monotonic=time.monotonic(), wall_reference_id=wall.get('target'),
             aim_source='red_cross_avg', aim_samples=nsamp)
    if reason:
        d['plane_fallback_reason'] = reason
    return _add_skew_fields(d, skew_info)


def _red_cross_center(w):
    t = w.get('target') or {}
    c = w.get('center_filtered')
    if c is None:
        c = t.get('center')
    if c is None:
        return None
    c = np.asarray(c, float).reshape(-1)
    return c[:2] if c.size >= 2 and np.isfinite(c[:2]).all() else None


def _collect_center(get, wall0, n=8, dt=.05):
    pts = []; last = wall0
    for i in range(n):
        w = last if i == 0 else None
        if w is None:
            try:
                w = get('/api/wall/status')
            except Exception:
                continue
        if w.get('detected'):
            c = _red_cross_center(w)
            if c is not None:
                pts.append(c.copy())
            last = w
        time.sleep(dt)
    if not pts:
        return None, last, 0
    return np.asarray(pts).mean(0), last, len(pts)


def _observe_once(calibration):
    op = build_opener(ProxyHandler({}))
    def get(p):
        return json.load(op.open(BASE + p, timeout=.8))
    wall = get('/api/wall/status'); status = get('/api/status')
    if (not status.get('ready') or status.get('age_s', 10) > .25
            or not wall.get('detected') or not wall.get('reference_saved')):
        raise ValueError('当前帧未识别到已确认方块，或相机图像已过期')
    if not 0 <= time.monotonic() - float(wall.get('updated_at', 0)) < .35:
        raise ValueError('方块结果已过期')
    if not calibration.get('usable_for_conversion'):
        raise ValueError('相机到机身转换需要重新验证标定')
    center, wall, nsamp = _collect_center(get, wall)
    if center is None:
        raise ValueError('红十字与按钮中心持续无效，未取到可用坐标')
    u, v = float(center[0]), float(center[1])
    if not wall.get('stable'):
        print('[AVG_TARGET] 二维未锁定(lock=%s jitter=%s speed=%s)，直接用红十字均值坐标 u=%.1f v=%.1f (n=%d) 伸手/前进'
              % (wall.get('lock_reason'), wall.get('jitter_px'), wall.get('speed_px_s'), u, v, nsamp), flush=True)
    req = Request(BASE + '/api/freeze', data=b'{"scene":"lab"}', headers={'Content-Type': 'application/json'})
    snap = json.load(op.open(req, timeout=2)); folder = Path(snap['capture'])
    camera = json.loads((folder / 'camera.json').read_text())
    depth = cv2.imread(str(folder / 'depth_aligned_u16.png'), -1)
    if depth is None:
        raise ValueError('墙面深度图缺失')
    # r3w: relax the freeze-vs-wall seq gate so it never, by itself, blocks reaching. Over
    # SYNC_TOL we only fail if the wall result is ALSO stale; otherwise warn and pair anyway.
    gap = abs(int(snap['sequence']) - int(wall['sequence']))
    if gap > SYNC_TOL:
        fresh = 0 <= time.monotonic() - float(wall.get('updated_at', 0)) < .5
        if not fresh:
            raise ValueError('贴纸与深度图长时间不同步(seq差%d)且结果已过期' % gap)
        print('[SYNC_WARN] 贴纸/深度序列差%d帧但检测仍新鲜，继续配对（不因同步判故放弃）。' % gap, flush=True)
    for k in ['width', 'height', 'fx', 'fy', 'cx', 'cy']:
        if abs(camera[k] - calibration['camera'][k]) > .05:
            raise ValueError('相机内参已改变，需要重新验证标定')
    if any(abs(x) > 1e-10 for x in camera.get('distortion_coeffs', [])):
        raise ValueError('当前畸变模型未适配')
    skew_info = None
    try:
        skew_info = _ransac_wall_normal(depth, camera, calibration)
    except ValueError as se:
        print('[SKEW_DEPTH] 宽视野深度墙面拟合法向不可用：%s' % se, flush=True)
    if not np.isfinite([u, v]).all() or not 3 <= u < depth.shape[1] - 3 or not 3 <= v < depth.shape[0] - 3:
        raise ValueError('方块中心超出有效图像范围')
    x, y = int(round(u)), int(round(v))
    patch = depth[y - 3:y + 4, x - 3:x + 4] * camera['depth_units_m']
    nonzero = patch[patch > 0]
    if nonzero.size and not .15 < float(np.median(nonzero)) < 1.8:
        raise ValueError('实测方块深度%.3f米，超出本粗接近入口0.15～1.80米范围' % float(np.median(nonzero)))
    good = patch[(patch > .15) & (patch < 1.8)]
    z0 = wall.get('depth_m'); fallback = False
    if good.size >= patch.size * .6:
        z = float(np.median(good)); span = float(np.percentile(good, 90) - np.percentile(good, 10))
        if span <= .02:
            # retest04b02: a tight, consistent patch depth is trustworthy USE IT even
            # when it differs from the wall reference (the button protrudes ~3.5cm and
            # z0 is measured on the door; the old <=2cm gate discarded real depth).
            if z0 is not None and abs(z - float(z0)) > .02:
                print('[DEPTH_MEASURED] 按钮中心实测深度%.3f米，与墙面参考%.3f米差%.0fmm（按钮凸出/参考面偏差），按实测深度继续'
                      % (z, float(z0), abs(z - float(z0))*1000), flush=True)
        else:
            fallback = True
    else:
        fallback = True
    if fallback:
        if z0 is None or not .15 < float(z0) < 1.8:
            raise ValueError('按钮中心无有效深度，且墙面参考深度无效')
        z = float(z0); span = 0.
        print('[DEPTH_FALLBACK] 按钮中心无有效深度，改用墙面参考深度%.3f米（红十字二维对准+参考深度）' % z, flush=True)
    T = np.asarray(calibration['T_torso_from_camera'], float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('相机变换需要重新验证标定')
    ray = np.array([(u - camera['cx']) / camera['fx'], (v - camera['cy']) / camera['fy'], 1.]); point = ray * z
    body = (T @ np.r_[point, 1])[:3]
    in_coarse_box = COARSE_X_MIN < body[0] <= COARSE_X_MAX and abs(body[1]) <= COARSE_Y_MAX
    if FAR_COARSE_X_MIN < body[0] <= COARSE_X_MAX and abs(body[1]) <= COARSE_Y_MAX:
        return _coarse_scene(point, body, good, span, u, v, depth, snap, folder, wall, nsamp,
                             skew_info=skew_info)
    try:
        x = int(round(u)); y = int(round(v))
        ys, xs = np.mgrid[max(0, y - 45):min(depth.shape[0], y + 46):2, max(0, x - 45):min(depth.shape[1], x + 46):2]
        fit_z = depth[ys, xs] * camera['depth_units_m']; valid = (fit_z > .15) & (fit_z < 2.)
        if z0 is None:
            raise ValueError('贴纸当前墙面距离无效')
        valid &= abs(fit_z - float(z0)) < .04
        points = np.column_stack(((xs[valid] - camera['cx']) / camera['fx'] * fit_z[valid],
                                  (ys[valid] - camera['cy']) / camera['fy'] * fit_z[valid], fit_z[valid]))
        if len(points) < 150:
            raise ValueError('墙面有效深度不足')
        rng = np.random.default_rng(17); best = np.zeros(len(points), bool)
        for _ in range(80):
            a, b, c = points[rng.choice(len(points), 3, replace=False)]; n = np.cross(b - a, c - a); norm = np.linalg.norm(n)
            if norm < 1e-9:
                continue
            n /= norm; mask = abs((points - a) @ n) < .004
            if mask.sum() > best.sum():
                best = mask
        if best.mean() < .65:
            raise ValueError('贴纸附近不符合单一平面')
        mean = points[best].mean(0); normal = np.linalg.svd(points[best] - mean, full_matrices=False)[2][-1]
        if normal @ mean > 0:
            normal = -normal
        residual = float(np.percentile(abs((points[best] - mean) @ normal), 90))
        if residual > .004:
            raise ValueError('墙面平面拟合不稳定')
        fit_ray = np.array([(u - camera['cx']) / camera['fx'], (v - camera['cy']) / camera['fy'], 1.])
        scale = float(normal @ mean / (normal @ fit_ray)); fit_point = fit_ray * scale
        if not .15 < scale < 2. or abs(scale - z0) > .02:
            raise ValueError('目标深度与墙面不一致')
        T2 = np.array(calibration['T_torso_from_camera']); fit_body = (T2 @ np.r_[fit_point, 1])[:3]; nbody = T2[:3, :3] @ normal
        return _add_skew_fields(dict(
                    target_camera_m=fit_point.tolist(), target_torso_m=_apply_lock_body(fit_body).tolist(), normal_camera=normal.tolist(),
                    normal_torso=nbody.tolist(), plane_p90_m=residual, plane_support=int(best.sum()),
                    target_pixel=[u, v], frame_wh=[depth.shape[1], depth.shape[0]], sequence=snap['sequence'],
                    capture=str(folder), measured_monotonic=time.monotonic(), wall_reference_id=wall.get('target'),
                    aim_source='red_cross_avg', aim_samples=nsamp), skew_info)
    except ValueError as e:
        # retest04b02: near-range plane fit failed around the button (reflective door /
        # protruding button). Still return the 2D+depth coarse scene (normal_torso=None,
        # so the driver will NOT arm-plan from it) so the base can keep approaching/
        # aligning instead of raising into the no-scene blind-retreat loop.
        if in_coarse_box:
            print('[PLANE_FALLBACK] 平面拟合失败(%s)，改用红十字二维坐标+深度继续接近（前方%.1fcm 横向%.1fcm）'
                  % (str(e), body[0]*100, body[1]*100), flush=True)
            return _coarse_scene(point, body, good, span, u, v, depth, snap, folder, wall, nsamp, reason=str(e),
                                 skew_info=skew_info)
        raise


def observe(calibration):
    last = None
    for i in range(RETRIES):
        try:
            return _observe_once(calibration)
        except Exception as e:
            last = e
            if any(k in str(e) for k in ('未识别到', '过期', '内参', '畸变', '标定',
                                         '超出有效图像范围', '持续无效', '中心持续无效')) and i + 1 >= 2:
                raise                     # detection/calibration loss persists -> driver recovery
            time.sleep(RETRY_DT)
    raise last
