"""Black-strip guided silver elevator button vision (v3, new file).
Old vision modules untouched. Locates the vertical black button panel first,
then finds silver circular buttons on that panel, rejects blue LED glare,
locks the selected upper/lower button and rejects large per-frame jumps.
"""
import time
import cv2
import numpy as np

MIN_CONTRAST = 36.0
MIN_EDGE_SUPPORT = 0.55
MAX_BLUE_FRACTION = 0.20
STRIP_DARK_FRACTION = 0.45


def _target(cx, cy, radius, method, contrast=0., support=0., strip=None):
    item = dict(center=[float(cx), float(cy)], radius_px=float(radius),
        polygon=[[float(cx-radius),float(cy-radius)],[float(cx+radius),float(cy-radius)],
                 [float(cx+radius),float(cy+radius)],[float(cx-radius),float(cy+radius)]],
        area_px=float(4*radius*radius), method='round_button', circle_method=method,
        contrast=float(contrast), edge_support=float(support), on_black_strip=True)
    if strip is not None:
        item['strip_box'] = [int(v) for v in strip['box']]
    return item


def _longest_run(flags):
    best = (0, 0, 0); start = None
    for i, v in enumerate(flags):
        if v and start is None:
            start = i
        elif not v and start is not None:
            if i - start > best[0]:
                best = (i - start, start, i - 1)
            start = None
    if start is not None and len(flags) - start > best[0]:
        best = (len(flags) - start, start, len(flags) - 1)
    return best


def _prepare(color):
    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    blue = ((hsv[:, :, 0] >= 80) & (hsv[:, :, 0] <= 120) &
            (hsv[:, :, 1] > 140) & (hsv[:, :, 2] > 140))
    median = float(np.median(gray))
    threshold = float(np.clip(.62 * median, 45., 85.))
    enhanced = cv2.createCLAHE(clipLimit=2., tileGridSize=(8, 8)).apply(gray)
    blur = cv2.GaussianBlur(enhanced, (3, 3), 0)
    edges = cv2.Canny(blur, 20, 70)
    dilated = cv2.dilate(edges, np.ones((3, 3), np.uint8))
    return dict(color=color, gray=gray, hsv=hsv, blue=blue, threshold=threshold,
                blur=blur, edges=edges, edge_dilated=dilated)


def _find_strips(prep):
    gray = prep['gray']; threshold = prep['threshold']; h, w = gray.shape
    dark = gray < threshold
    frac = dark.mean(axis=0)
    runs = []; start = None
    for x, v in enumerate(frac):
        if v > STRIP_DARK_FRACTION and start is None:
            start = x
        elif v <= STRIP_DARK_FRACTION and start is not None:
            runs.append((start, x - 1)); start = None
    if start is not None:
        runs.append((start, w - 1))
    strips = []
    for x0, x1 in runs:
        width = x1 - x0 + 1
        if width < 8 or width > 190 or x0 <= 2 or x1 >= w - 3:
            continue
        rowfrac = dark[:, x0:x1 + 1].mean(axis=1)
        height, y0, y1 = _longest_run(rowfrac > .30)
        if height < max(60, int(.45 * h)) or height < 2.5 * width:
            continue
        flank = []
        if x0 - width >= 0:
            flank.append(float(np.median(gray[y0:y1 + 1, x0 - width:x0])))
        if x1 + 1 + width < w:
            flank.append(float(np.median(gray[y0:y1 + 1, x1 + 1:x1 + 1 + width])))
        strip_med = float(np.median(gray[y0:y1 + 1, x0:x1 + 1]))
        if not flank or strip_med > min(flank) - 12:
            continue
        score = float(height) * min(width, 120)
        strips.append(dict(box=[int(x0), int(y0), int(x1), int(y1)], width=int(width),
                           height=int(height), center_x=float((x0 + x1) / 2.),
                           median=strip_med, score=score))
    strips.sort(key=lambda s: s['score'], reverse=True)
    return strips


def _quality(prep, cx, cy, r, strip):
    gray = prep['gray']; edge_dilated = prep['edge_dilated']; blue = prep['blue']
    h, w = gray.shape; m = 1.30
    if cx + r < 0 or cy + r < 0 or cx - r >= w or cy - r >= h:
        return None
    x0 = max(0, int(cx - r * m)); x1 = min(w, int(cx + r * m) + 1)
    y0 = max(0, int(cy - r * m)); y1 = min(h, int(cy + r * m) + 1)
    if x1 - x0 < 3 or y1 - y0 < 3:
        return None
    yy, xx = np.ogrid[y0:y1, x0:x1]
    dist = ((xx - cx) ** 2 + (yy - cy) ** 2) / (r * r)
    patch = gray[y0:y1, x0:x1]
    inner = patch[dist < .72 ** 2]
    outer = patch[(dist > 1.12 ** 2) & (dist < 1.30 ** 2)]
    if inner.size < 6 or outer.size < 6:
        return None
    inner_med = float(np.median(inner)); outer_med = float(np.median(outer))
    contrast = inner_med - outer_med
    if contrast < MIN_CONTRAST:
        return None
    if outer_med > prep['threshold'] + 10:
        return None
    angles = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    ex = np.rint(cx + np.cos(angles) * r).astype(int)
    ey = np.rint(cy + np.sin(angles) * r).astype(int)
    inside = (ex >= 0) & (ex < w) & (ey >= 0) & (ey < h)
    if inside.mean() < .5:
        return None
    support = float(np.mean(edge_dilated[ey[inside], ex[inside]] > 0))
    if support < MIN_EDGE_SUPPORT:
        return None
    blue_patch = blue[y0:y1, x0:x1]
    bluefrac = float(max(blue_patch[dist < .72 ** 2].mean(),
                         blue_patch[(dist > 1.12 ** 2) & (dist < 1.30 ** 2)].mean()))
    if bluefrac > MAX_BLUE_FRACTION:
        return None
    bx0, by0, bx1, by1 = strip['box']; sw = strip['width']
    if not (bx0 + .06 * sw <= cx <= bx1 - .06 * sw and by0 <= cy <= by1):
        return None
    return contrast, support, outer_med


def _detect_on_strip(prep, strip):
    bx0, by0, bx1, by1 = strip['box']; sw = strip['width']
    lo = max(2.5, .10 * sw); hi = max(lo + 1.5, .48 * sw)
    edges_roi = prep['edges'][by0:by1 + 1, bx0:bx1 + 1]
    blur_roi = prep['blur'][by0:by1 + 1, bx0:bx1 + 1]
    found = []
    def add(cx, cy, r, method):
        cx += bx0; cy += by0
        if not lo <= r <= hi:
            return
        q = _quality(prep, cx, cy, r, strip)
        if q is None:
            return
        contrast, support, outer_med = q
        item = _target(cx, cy, r, method, contrast, support, strip)
        duplicate = next((i for i, v in enumerate(found)
                          if np.linalg.norm(np.asarray(v['center']) - item['center']) < max(3., r * .45)), None)
        if duplicate is None:
            found.append(item)
        elif r > found[duplicate]['radius_px'] and support >= .65:
            found[duplicate] = item
    for name, mask in [('strip_edges', edges_roi),
                       ('strip_closed_edges', cv2.morphologyEx(edges_roi, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)))]:
        for contour in cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2]:
            if len(contour) < 8:
                continue
            area = cv2.contourArea(contour); perimeter = cv2.arcLength(contour, True)
            if area < 18 or perimeter <= 0 or 4 * np.pi * area / perimeter ** 2 < .5:
                continue
            (cx, cy), (ew, eh), _ = cv2.fitEllipse(contour)
            if min(ew, eh) <= 0 or min(ew, eh) / max(ew, eh) < .58:
                continue
            if not .55 < area / (np.pi * ew * eh / 4) < 1.45:
                continue
            add(cx, cy, (ew + eh) / 4, name)
    detected = cv2.HoughCircles(blur_roi, cv2.HOUGH_GRADIENT, 1., max(5, int(lo * 1.2)),
                                param1=70, param2=10, minRadius=max(2, int(lo)),
                                maxRadius=max(3, int(np.ceil(hi))))
    if detected is not None:
        for cx, cy, r in detected[0]:
            add(float(cx), float(cy), float(r), 'strip_hough')
    return found


def _assign_pairs(found):
    if len(found) < 2:
        return []
    partners = {}
    for i, a in enumerate(found):
        cx, cy = a['center']; r = a['radius_px']; cands = []
        for j, b in enumerate(found):
            if i == j:
                continue
            bx, by = b['center']; br = b['radius_px']; diameter = r + br
            if .6 < r / br < 1.66 and abs(cx - bx) < diameter * .55:
                ratio = abs(cy - by) / diameter
                if 1.05 < ratio < 4.8:
                    cands.append((abs(cy - by), j))
        if cands:
            partners[i] = min(cands)[1]
    pairs = []
    for i, j in partners.items():
        if partners.get(j) != i:
            continue
        a = dict(found[i]); b = found[j]
        a['pair_position'] = 'upper' if a['center'][1] < b['center'][1] else 'lower'
        a['paired'] = True
        pairs.append(a)
    return sorted(pairs, key=lambda v: (v['center'][0], v['center'][1]))


def candidates(color):
    prep = _prepare(color); strips = _find_strips(prep)
    best = None
    for strip in strips[:4]:
        found = _detect_on_strip(prep, strip)
        pairs = _assign_pairs(found)
        if not pairs:
            continue
        score = (len(pairs), strip['score'])
        if best is None or score > best[0]:
            best = (score, pairs)
    return best[1] if best else []


class RoundButtonTracker:
    def __init__(self):
        self.key = None; self.last = None; self.last_time = 0.
        self.velocity = np.zeros(2); self.diagnostics = {}
        self.pair_history = []

    def accept(self, color, result, reference):
        if not result.get('detected'):
            return
        target = result['target']; now = result['updated_at']
        point = np.asarray(target['center'], float)
        if self.last is not None and 0 < now - self.last_time < .5:
            measured = (point - np.asarray(self.last['center'], float)) / (now - self.last_time)
            self.velocity = .5 * self.velocity + .5 * measured
        else:
            self.velocity = np.zeros(2)
        self.last = dict(target); self.last_time = now

    def _near_strip(self, strips, now):
        if self.last is None or not self.last.get('strip_box') or not 0 <= now - self.last_time < 1.0:
            return None, False
        box = self.last['strip_box']; pc = (box[0] + box[2]) / 2.; pw = box[2] - box[0] + 1
        age = now - self.last_time
        gate = max(32., .85 * pw) + 260. * min(age, .15)
        near = [s for s in strips if abs(s['center_x'] - pc) <= gate]
        if near:
            return min(near, key=lambda s: abs(s['center_x'] - pc)), False
        if age < .10:
            return dict(box=list(box), width=int(pw), height=int(box[3] - box[1] + 1),
                        center_x=float(pc), median=0., score=0., reused=True), True
        return None, False

    def find(self, color, reference, now=None):
        now = time.monotonic() if now is None else now
        key = (reference.get('image_sha256'), tuple(reference['target']['center']))
        if key != self.key:
            self.__init__(); self.key = key
        role = reference['target'].get('pair_position')
        if role not in ('upper', 'lower'):
            role = 'upper'
        age = now - self.last_time
        self.diagnostics = dict(strip_found=False, strip=None, strip_candidates=0,
                                circle_candidates=0, pair_found=False, stable_frames=0,
                                measurement_valid=False, jump_rejected=False,
                                prediction_used=False, flow_points=0,
                                tracking_source='', source='')
        prep = _prepare(color)
        strips = _find_strips(prep)
        self.diagnostics['strip_candidates'] = len(strips)
        tight = self.last is not None and 0 <= age < .35
        found = []; pairs = []; strip = None
        if tight:
            strip, reused = self._near_strip(strips, now)
            if strip is not None:
                found = _detect_on_strip(prep, strip)
                pairs = _assign_pairs(found)
        if strip is None:
            best = None
            for s in strips[:4]:
                f = _detect_on_strip(prep, s); p = _assign_pairs(f)
                role_count = sum(1 for c in p if c['pair_position'] == role)
                score = (role_count, len(p), s['score'])
                if best is None or score > best[0]:
                    best = (score, s, f, p)
                if role_count >= 1:
                    break
            if best is not None and best[0][0] >= 1:
                strip, found, pairs = best[1], best[2], best[3]
            elif strips:
                strip = strips[0]
        if strip is not None:
            self.diagnostics['strip_found'] = True
            self.diagnostics['strip'] = [int(v) for v in strip['box']]
        self.diagnostics['circle_candidates'] = len(found)
        role_candidates = [c for c in pairs if c['pair_position'] == role]
        self.diagnostics['pair_found'] = bool(role_candidates)
        chosen = None
        if tight:
            center = np.asarray(self.last['center'], float)
            radius = float(self.last['radius_px'])
            predicted = center + np.clip(self.velocity * age, -radius * 1.5, radius * 1.5)
            self.diagnostics.update(prediction_used=True, predicted_center=predicted.tolist(),
                                    predicted_radius_px=radius, prediction_age_s=float(age))
            if role_candidates:
                gate = max(24., 1.8 * radius)
                eligible = [c for c in role_candidates
                            if np.linalg.norm(np.asarray(c['center']) - predicted) <= gate
                            and .5 < c['radius_px'] / radius < 2.0]
                if eligible:
                    chosen = min(eligible, key=lambda c: np.linalg.norm(np.asarray(c['center']) - predicted) / max(1., radius)
                                 + abs(np.log(c['radius_px'] / radius)))
                    chosen = dict(chosen)
                    chosen['tracking_source'] = 'strip_pair_stable'
                    chosen['paired'] = True
                else:
                    self.diagnostics['jump_rejected'] = True
            elif found:
                tight_gate = max(12., 1.5 * radius)
                singles = [c for c in found
                           if np.linalg.norm(np.asarray(c['center']) - predicted) <= tight_gate
                           and .55 < c['radius_px'] / radius < 1.8]
                if singles:
                    chosen = min(singles, key=lambda c: np.linalg.norm(np.asarray(c['center']) - predicted) / max(1., radius)
                                 + abs(np.log(c['radius_px'] / radius)))
                    chosen = dict(chosen)
                    chosen['pair_position'] = role; chosen['paired'] = False
                    chosen['tracking_source'] = 'strip_single_lock'
            self.diagnostics['stable_frames'] = 1 if chosen else 0
        elif role_candidates:
            self.pair_history = [v for v in self.pair_history if 0 <= now - v[0] <= .3]
            stable = []
            for c in role_candidates:
                hits = sum(1 for t, p, p_radius in self.pair_history
                           if np.linalg.norm(np.asarray(c['center']) - np.asarray(p)) < max(20., 1.35 * max(c['radius_px'], p_radius))
                           and .45 < c['radius_px'] / max(1e-3, p_radius) < 2.2)
                if hits >= 1:
                    item = dict(c); item['paired'] = True
                    item['tracking_source'] = 'strip_pair_stable'
                    item['stable_frames'] = hits + 1
                    stable.append(item)
            for c in role_candidates:
                self.pair_history.append((now, np.asarray(c['center'], float), float(c['radius_px'])))
            self.diagnostics['stable_frames'] = max([c.get('stable_frames', 1) for c in stable] or [0])
            if stable:
                anchor = None
                if self.last is not None and 0 <= age < 2.0:
                    anchor = np.asarray(self.last['center'], float)
                elif reference is not None:
                    anchor = np.asarray(reference['target']['center'], float)
                chosen = min(stable, key=lambda c: np.linalg.norm(np.asarray(c['center']) - anchor) / max(1., c['radius_px'])) if anchor is not None else stable[0]
        else:
            self.pair_history = []
        if chosen is not None:
            chosen.setdefault('pair_position', role)
            if chosen.get('strip_box') is None and strip is not None:
                chosen['strip_box'] = [int(v) for v in strip['box']]
            self.diagnostics.update(measurement_valid=True,
                                    source=chosen.get('tracking_source', ''),
                                    tracking_source=chosen.get('tracking_source', ''),
                                    search_roi=[int(v) for v in strip['box']] if strip is not None else None,
                                    locked=True, locked_role=role)
            return [chosen]
        self.diagnostics.update(measurement_valid=False, source='strip_lost')
        return []
