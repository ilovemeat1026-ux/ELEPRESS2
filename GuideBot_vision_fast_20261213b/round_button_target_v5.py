"""Black-strip guided silver elevator button vision (v5, new file).
Old/v2/v3/v4 modules untouched. v5 adds the locked fast-local ROI path (no full-frame
prep/strips/Hough) to keep ~33fps continuous lock while walking, and speed-scaled
prediction/jump gates. v4 hardens the v3 detector against glare/reflection:
- Strip segmentation tolerates bright horizontal reflection bands (gap-tolerant
  vertical run) and tries several dark thresholds.
- Only regions inside the black strip are ever searched or accepted.
- Silver circles are gathered by an ensemble: bright-blob binarization /
  top-hat inside the strip, contour/ellipse fitting on multiple edge maps,
  and Hough sweeps on contrast-enhanced strip ROIs. Nearby detections from
  independent method families are clustered into one candidate with votes.
- Verification uses CLAHE contrast, multi-edge/radial gradient support and a
  relaxed threshold while a button is already locked.
- Locked tracking reuses the last strip briefly when glare breaks strip
  detection and holds the locked button for a very short gap.
"""
import time
import cv2
import numpy as np

MIN_CONTRAST = 24.0
MIN_CONTRAST_CLAHE = 40.0
MIN_EDGE_SUPPORT = 0.42
RELAXED_CONTRAST = 12.0
RELAXED_EDGE_SUPPORT = 0.30
MAX_BLUE_FRACTION = 0.22
STRIP_DARK_FRACTION = 0.40
STRIP_ROW_FRACTION = 0.22
FAMILY_PRIORITY = {'contour': 3, 'hough': 2, 'blob': 1, 'tophat': 1}


def _family(method):
    if method.startswith('hough'):
        return 'hough'
    if method.startswith('blob') or method.startswith('darkblob'):
        return 'blob'
    if method.startswith('tophat'):
        return 'tophat'
    return 'contour'


def _target(cx, cy, radius, method, strip=None):
    item = dict(center=[float(cx), float(cy)], radius_px=float(radius),
        polygon=[[float(cx-radius),float(cy-radius)],[float(cx+radius),float(cy-radius)],
                 [float(cx+radius),float(cy+radius)],[float(cx-radius),float(cy+radius)]],
        area_px=float(4*radius*radius), method='round_button', circle_method=method,
        on_black_strip=True, detect_family=_family(method))
    if strip is not None:
        item['strip_box'] = [int(v) for v in strip['box']]
    return item


def _tolerant_run(flags, gap):
    """Longest run of True allowing short False gaps (glare bands / buttons)."""
    best = (0, 0, 0); start = None; last = None
    for i, v in enumerate(flags):
        if v:
            if start is None:
                start = i
            last = i
        elif start is not None and last is not None and i - last > gap:
            if last - start + 1 > best[0]:
                best = (last - start + 1, start, last)
            start = None; last = None
    if start is not None and last is not None and last - start + 1 > best[0]:
        best = (last - start + 1, start, last)
    return best


def _prepare(color):
    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    # Only vivid LED blue: bright, highly saturated and strongly blue-dominant.
    # The matte dark-blue panel turns bluish gray under glare and must not be
    # mistaken for the robot light ring.
    b = color[:, :, 0].astype(np.int16)
    g = color[:, :, 1].astype(np.int16)
    r = color[:, :, 2].astype(np.int16)
    blue = ((hsv[:, :, 0] >= 80) & (hsv[:, :, 0] <= 120) &
            (hsv[:, :, 1] > 150) & (hsv[:, :, 2] > 170) &
            (b * 10 > g * 17) & (b * 10 > r * 25))
    median = float(np.median(gray))
    threshold = float(np.clip(.62 * median, 45., 85.))
    threshold_low = float(np.clip(.52 * median, 38., 72.))
    clahe2 = cv2.createCLAHE(clipLimit=2., tileGridSize=(8, 8)).apply(gray)
    blur_enh = cv2.GaussianBlur(clahe2, (3, 3), 0)
    blur_raw = cv2.GaussianBlur(gray, (3, 3), 0)
    edge_maps = []
    for img, low, high in ((blur_enh, 20, 70), (blur_raw, 15, 45)):
        edges = cv2.Canny(img, low, high)
        edge_maps.append((edges, cv2.dilate(edges, np.ones((3, 3), np.uint8))))
    gx = cv2.Sobel(blur_raw, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(blur_raw, cv2.CV_32F, 0, 1, ksize=3)
    return dict(color=color, gray=gray, hsv=hsv, blue=blue, median=median,
                threshold=threshold, threshold_low=threshold_low,
                clahe2=clahe2, blur=blur_enh, blur_raw=blur_raw,
                edges=edge_maps[0][0], edge_dilated=edge_maps[0][1],
                edge_maps=edge_maps, gx=gx, gy=gy)


def _column_runs(dark, w):
    frac = dark.mean(axis=0)
    runs = []; start = None
    for x, v in enumerate(frac):
        if v > STRIP_DARK_FRACTION and start is None:
            start = x
        elif v <= STRIP_DARK_FRACTION and start is not None:
            runs.append((start, x - 1)); start = None
    if start is not None:
        runs.append((start, w - 1))
    return runs


def _strips_for_threshold(prep, threshold):
    gray = prep['gray']; h, w = gray.shape
    dark = gray < threshold
    strips = []
    for x0, x1 in _column_runs(dark, w):
        width = x1 - x0 + 1
        if width < 8 or width > 190 or x0 <= 2 or x1 >= w - 3:
            continue
        rowfrac = dark[:, x0:x1 + 1].mean(axis=1)
        gap = max(24, int(.16 * h))
        height, y0, y1 = _tolerant_run(rowfrac > STRIP_ROW_FRACTION, gap)
        if height < max(60, int(.40 * h)) or height < 2.2 * width:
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
                           median=strip_med, score=score, threshold=float(threshold)))
    return strips


def _merge_strips(found):
    merged = []
    for strip in sorted(found, key=lambda s: s['score'], reverse=True):
        x0, y0, x1, y1 = strip['box']
        duplicate = None
        for i, old in enumerate(merged):
            ox0, oy0, ox1, oy1 = old['box']
            inter = max(0, min(x1, ox1) - max(x0, ox0) + 1)
            union = max(x1, ox1) - min(x0, ox0) + 1
            if inter / max(1, union) > .5:
                duplicate = i; break
        if duplicate is None:
            merged.append(strip)
        elif strip['height'] > merged[duplicate]['height']:
            merged[duplicate] = strip
    merged.sort(key=lambda s: s['score'], reverse=True)
    return merged


def _refine_columns(col, x0, x1, w):
    if x1 - x0 < 6:
        return x0, x1
    core = col[x0:x1 + 1]
    s_med = float(np.median(core))
    flanks = []
    for lo, hi in ((max(0, x0 - 60), x0), (x1 + 1, min(w, x1 + 1 + 60))):
        if hi - lo >= 5:
            flanks.append(float(np.median(col[lo:hi])))
    if not flanks:
        return x0, x1
    f = min(flanks)
    if f - s_med < 6:
        return x0, x1
    t = .5 * (s_med + f)
    xc = x0 + int(np.argmin(core))
    nx0 = xc; nx1 = xc
    while nx0 - 1 >= 0 and col[nx0 - 1] < t and (x1 - nx0 + 1) < 220:
        nx0 -= 1
    while nx1 + 1 < w and col[nx1 + 1] < t and (nx1 - x0 + 1) < 220:
        nx1 += 1
    return nx0, nx1


def _relative_strips(prep):
    """Glare/veiling-robust strip finder: columns darker than their neighbours."""
    gray = prep['gray']; h, w = gray.shape
    col = np.median(gray, axis=0).astype(np.float32)
    closed = cv2.morphologyEx(col.reshape(1, w), cv2.MORPH_CLOSE,
                              np.ones((1, 241), np.uint8)).ravel()
    dip = (closed - col) > np.maximum(6., .12 * closed)
    runs = []; start = None
    for x, v in enumerate(dip):
        if v and start is None:
            start = x
        elif not v and start is not None:
            runs.append((start, x - 1)); start = None
    if start is not None:
        runs.append((start, w - 1))
    strips = []
    for rx0, rx1 in runs:
        if rx0 <= 2 or rx1 >= w - 3:
            continue
        x0, x1 = _refine_columns(col, rx0, rx1, w)
        width = x1 - x0 + 1
        if width < 8 or width > 190 or x0 <= 2 or x1 >= w - 3:
            continue
        strip_cols = gray[:, x0:x1 + 1].astype(np.float32)
        row_s = np.median(strip_cols, axis=1)
        flank_arrays = []
        if x0 - width >= 0:
            flank_arrays.append(gray[:, x0 - width:x0].astype(np.float32))
        if x1 + 1 + width < w:
            flank_arrays.append(gray[:, x1 + 1:x1 + 1 + width].astype(np.float32))
        if not flank_arrays:
            continue
        row_f = np.median(np.concatenate(flank_arrays, axis=1), axis=1)
        dark_row = (row_f - row_s) > np.maximum(8., .12 * row_f)
        gap = max(24, int(.16 * h))
        height, y0, y1 = _tolerant_run(dark_row, gap)
        if height < max(60, int(.40 * h)) or height < 2.2 * width:
            continue
        flank = [float(np.median(arr[y0:y1 + 1])) for arr in flank_arrays]
        sm = float(np.median(strip_cols[y0:y1 + 1]))
        if not flank or sm > min(flank) - 8:
            continue
        # Relative strips not covering an existing absolute strip are only trusted
        # when the strip/flank contrast is strong (avoids wall shading false positives).
        edge_strength = min(abs(float(col[x0 - 1]) - float(col[x0])),
                            abs(float(col[x1 + 1]) - float(col[x1])))
        strips.append(dict(box=[int(x0), int(y0), int(x1), int(y1)], width=int(width),
                           height=int(height), center_x=float((x0 + x1) / 2.),
                           median=sm, score=float(height) * min(width, 120),
                           threshold=0., relative=True,
                           edge_strength=edge_strength,
                           contrast_ratio=float(min(flank) - sm)))
    return strips


def _find_strips(prep):
    found = []
    seen = set()
    for threshold in (prep['threshold'], prep['threshold_low'], 60.0):
        key = round(float(threshold), 1)
        if key in seen:
            continue
        seen.add(key)
        found.extend(_strips_for_threshold(prep, float(threshold)))
    absolute = _merge_strips(found)
    need_relative = (not absolute) or any(s['height'] < .90 * prep['gray'].shape[0] for s in absolute)
    if not need_relative:
        return absolute
    relative = _relative_strips(prep)
    if not relative:
        return absolute
    combined = list(absolute)
    for strip in relative:
        x0, y0, x1, y1 = strip['box']
        overlaps = False
        for old in absolute:
            ox0, oy0, ox1, oy1 = old['box']
            inter = max(0, min(x1, ox1) - max(x0, ox0) + 1)
            union = max(x1, ox1) - min(x0, ox0) + 1
            if inter / max(1, union) > .35:
                overlaps = True; break
        if overlaps or strip['contrast_ratio'] >= 12.:
            combined.append(strip)
    return _merge_strips(combined)


SAMPLES = 48
ANGLES = np.linspace(0, 2 * np.pi, SAMPLES, endpoint=False)
COS = np.cos(ANGLES); SIN = np.sin(ANGLES)


def _ring_points(cx, cy, r, radii, h, w):
    xs = cx + np.asarray(radii)[:, None] * r * COS[None, :]
    ys = cy + np.asarray(radii)[:, None] * r * SIN[None, :]
    xi = np.rint(xs).astype(int); yi = np.rint(ys).astype(int)
    inside = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
    return xi, yi, inside


def _radial_support(prep, cx, cy, r):
    gx = prep['gx']; gy = prep['gy']; h, w = gx.shape
    best = 0.
    for scale in (.88, 1.08):
        ex = cx + COS * r * scale; ey = cy + SIN * r * scale
        xi = np.rint(ex).astype(int); yi = np.rint(ey).astype(int)
        inside = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
        if inside.sum() < 8:
            continue
        # Outward radial derivative is negative for a bright circle on a dark strip.
        outward = -(gx[yi[inside], xi[inside]] * COS[inside] + gy[yi[inside], xi[inside]] * SIN[inside])
        best = max(best, float(np.mean(outward > 16.)))
    return best


def _blue_fraction(blue, cx, cy, r, h, w):
    xi, yi, inside = _ring_points(cx, cy, r, (.30, .52, .68, 1.16, 1.30, 1.42), h, w)
    if not inside.any():
        return 1.0
    vals = blue[yi[inside], xi[inside]]
    return float(vals.mean())


def _contrast(img, cx, cy, r, h, w, strip):
    bx0, by0, bx1, by1 = strip['box']
    xi, yi, inside = _ring_points(cx, cy, r, (.30, .50, .66, 1.16, 1.28, 1.40), h, w)
    if not inside.any():
        return None
    rows = np.arange(xi.shape[0])[:, None]
    strip_ok = inside & (xi >= bx0) & (xi <= bx1) & (yi >= by0) & (yi <= by1)
    inner_mask = np.isin(rows, (0, 1, 2)) & inside
    outer_mask = np.isin(rows, (3, 4, 5)) & strip_ok
    if outer_mask.sum() < 6:
        outer_mask = np.isin(rows, (3, 4, 5)) & inside
    if inner_mask.sum() < 6 or outer_mask.sum() < 6:
        return None
    inner_vals = img[yi[inner_mask], xi[inner_mask]]
    outer_vals = img[yi[outer_mask], xi[outer_mask]]
    inner_med = float(np.median(inner_vals)); outer_med = float(np.median(outer_vals))
    return dict(inner_med=inner_med, outer_med=outer_med, contrast=inner_med - outer_med)


def _quality(prep, cx, cy, r, strip, relaxed=False):
    gray = prep['gray']; h, w = gray.shape
    if cx - r < 0 or cy - r < 0 or cx + r >= w or cy + r >= h:
        return None
    bx0, by0, bx1, by1 = strip['box']; sw = strip['width']
    margin = max(1.5, .06 * sw)
    if not (bx0 + margin <= cx <= bx1 - margin and by0 <= cy <= by1):
        return None
    # Every candidate and its ring must live inside the black strip; never search
    # or accept the wall / door frame / robot light ring beside the strip.
    if cx - r < bx0 - 1.5 or cx + r > bx1 + 1.5:
        return None
    if cy - r < by0 - 1.5 or cy + r > by1 + 1.5:
        return None
    xi, yi, inside = _ring_points(cx, cy, r, (.30, .50, .66, 1.16, 1.28, 1.40), h, w)
    if inside.sum() < 12:
        return None
    strip_ok = inside & (xi >= bx0) & (xi <= bx1) & (yi >= by0) & (yi <= by1)
    inner_mask = inside[:3]
    outer_mask = strip_ok[3:]
    if outer_mask.sum() < 6:
        outer_mask = inside[3:]
    if inner_mask.sum() < 6 or outer_mask.sum() < 6:
        return None
    iy = yi[:3][inner_mask]; ix = xi[:3][inner_mask]
    oy = yi[3:][outer_mask]; ox = xi[3:][outer_mask]
    inner_raw = float(np.median(gray[iy, ix])); outer_raw = float(np.median(gray[oy, ox]))
    inner_enh = float(np.median(prep['clahe2'][iy, ix])); outer_enh = float(np.median(prep['clahe2'][oy, ox]))
    contrast_raw = inner_raw - outer_raw
    contrast_enh = inner_enh - outer_enh
    if outer_raw > max(prep['threshold'] + 40., strip['median'] + 65.):
        return None
    blue_inner = prep['blue'][iy, ix]; blue_outer = prep['blue'][oy, ox]
    bluefrac = max(float(blue_inner.mean()), float(blue_outer.mean()))
    if bluefrac > MAX_BLUE_FRACTION:
        return None
    if relaxed:
        contrast_ok = (contrast_raw >= RELAXED_CONTRAST and
                       (contrast_enh >= RELAXED_CONTRAST + 8. or contrast_raw >= 18.))
    else:
        contrast_ok = contrast_raw >= MIN_CONTRAST and contrast_enh >= MIN_CONTRAST_CLAHE
    if not contrast_ok:
        return None
    edge_best = 0.
    for scale in (.88, 1.0, 1.12):
        ex = np.rint(cx + COS * r * scale).astype(int)
        ey = np.rint(cy + SIN * r * scale).astype(int)
        inside_e = (ex >= 0) & (ex < w) & (ey >= 0) & (ey < h)
        if inside_e.mean() < .5:
            return None
        for _, dilated in prep['edge_maps']:
            edge_best = max(edge_best, float(np.mean(dilated[ey[inside_e], ex[inside_e]] > 0)))
    radial = _radial_support(prep, cx, cy, r)
    support = max(edge_best, radial)
    if relaxed:
        support_ok = support >= RELAXED_EDGE_SUPPORT or (contrast_raw >= 26. and support >= .20)
    else:
        support_ok = support >= MIN_EDGE_SUPPORT or (contrast_enh >= 55. and support >= .32)
    if not support_ok:
        return None
    return dict(contrast_raw=float(contrast_raw), contrast_enh=float(contrast_enh),
                edge_support=float(edge_best), radial_support=float(radial),
                support=float(support), blue_fraction=float(bluefrac),
                outer_med=float(outer_raw))


def _contour_raw(prep, strip, raw):
    bx0, by0, bx1, by1 = strip['box']; sw = strip['width']
    lo = max(2.5, .10 * sw); hi = max(lo + 1.5, .48 * sw)
    for index, (edges, _) in enumerate(prep['edge_maps']):
        edges_roi = edges[by0:by1 + 1, bx0:bx1 + 1]
        masks = [('edges%d' % index, edges_roi),
                 ('closed%d' % index, cv2.morphologyEx(edges_roi, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)))]
        for name, mask in masks:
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
                r = (ew + eh) / 4
                if not lo <= r <= hi:
                    continue
                raw.append(_target(cx + bx0, cy + by0, r, name, strip))


def _hough_raw(prep, strip, raw):
    bx0, by0, bx1, by1 = strip['box']; sw = strip['width']
    lo = max(2.5, .10 * sw); hi = max(lo + 1.5, .48 * sw)
    rmin = max(2, int(lo)); rmax = max(3, int(np.ceil(hi)))
    min_dist = max(5, int(lo * 1.2))
    roi = prep['blur'][by0:by1 + 1, bx0:bx1 + 1]
    detected = cv2.HoughCircles(roi, cv2.HOUGH_GRADIENT, 1., min_dist,
                                param1=70, param2=12, minRadius=rmin, maxRadius=rmax)
    if detected is None:
        return
    rh, rw = roi.shape
    margin = max(1.5, .06 * sw)
    for cx, cy, r in detected[0]:
        if not lo <= r <= hi:
            continue
        if cx - r < -1.5 or cx + r > rw + 1.5 or cy - r < -1.5 or cy + r > rh + 1.5:
            continue
        if not (margin <= cx <= rw - margin):
            continue
        gx, gy = cx + bx0, cy + by0
        duplicate = False
        for old in raw:
            if np.linalg.norm(np.asarray(old['center']) - (gx, gy)) < max(3., .40 * max(old['radius_px'], r)):
                duplicate = True; break
        if duplicate:
            continue
        raw.append(_target(gx, gy, r, 'hough_enh', strip))


def _blob_components(binary, bx0, by0, sw, lo, hi, strip, method, raw):
    bh, bw = binary.shape
    if not binary.any():
        return
    min_area = max(4., np.pi * (lo * .72) ** 2)
    max_area = np.pi * (hi * 1.18) ** 2
    margin = max(1.5, .06 * sw)
    contours = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area or area > max_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if w < 2 or h < 2 or w > 2 * hi * 1.6 or h > 2 * hi * 1.6:
            continue
        if min(w, h) / max(w, h) < .55:
            continue
        fill = area / float(w * h)
        if not .42 < fill < .95:
            continue
        m = cv2.moments(contour)
        if m['m00'] <= 0:
            continue
        cx = m['m10'] / m['m00']; cy = m['m01'] / m['m00']
        if not (margin <= cx <= bw - margin):
            continue
        r_area = float(np.sqrt(area / np.pi))
        r_box = (w + h) / 4.
        r = .5 * (r_area + r_box)
        if not lo <= r <= hi:
            continue
        raw.append(_target(cx + bx0, cy + by0, r, method, strip))


def _blob_raw(prep, strip, raw):
    bx0, by0, bx1, by1 = strip['box']; sw = strip['width']
    lo = max(2.5, .10 * sw); hi = max(lo + 1.5, .48 * sw)
    roi_gray = prep['gray'][by0:by1 + 1, bx0:bx1 + 1]
    blue_roi = prep['blue'][by0:by1 + 1, bx0:bx1 + 1]
    med = float(np.median(roi_gray))
    otsu_thr, _ = cv2.threshold(roi_gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    for thr in sorted(set(round(t, 1) for t in (med + 12., med + 20., med + 30., med + 42., float(otsu_thr)))):
        binary = ((roi_gray > thr) & (~blue_roi)).astype(np.uint8)
        _blob_components(binary, bx0, by0, sw, lo, hi, strip, 'blob_gray', raw)
    # Top-hat on the gray strip detects silver disks against the dark panel
    # even when the whole panel is washed out by reflection. Rect kernel is
    # ~10x cheaper than an ellipse kernel of the same size.
    k = max(7, int(round(sw * .60)) | 1)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
    tophat = cv2.morphologyEx(roi_gray, cv2.MORPH_TOPHAT, kernel)
    top_med = float(np.median(tophat)); top_std = float(tophat.std())
    for thr in (max(10., top_med + 1.6 * top_std), max(16., top_med + 2.4 * top_std)):
        binary = ((tophat > thr) & (~blue_roi)).astype(np.uint8)
        _blob_components(binary, bx0, by0, sw, lo, hi, strip, 'tophat_gray', raw)
    # Contrast-enhanced variant catches faded buttons under bright glare.
    roi_enh = prep['clahe2'][by0:by1 + 1, bx0:bx1 + 1]
    med_enh = float(np.median(roi_enh))
    for thr in sorted(set(round(t, 1) for t in (med_enh + 16., med_enh + 32., med_enh + 48.))):
        binary = ((roi_enh > thr) & (~blue_roi)).astype(np.uint8)
        _blob_components(binary, bx0, by0, sw, lo, hi, strip, 'blob_enh', raw)


def _detect_on_strip(prep, strip, relaxed=False):
    raw = []
    _contour_raw(prep, strip, raw)
    _hough_raw(prep, strip, raw)
    _blob_raw(prep, strip, raw)
    return _verify_and_cluster(prep, strip, raw, relaxed)


def _detect_fast(prep, strip, relaxed=True):
    """Locked local-ROI detection: skips Hough on a small crop."""
    raw = []
    _contour_raw(prep, strip, raw)
    _blob_raw(prep, strip, raw)
    return _verify_and_cluster(prep, strip, raw, relaxed)


def _pre_merge_raw(raw):
    """Collapse duplicate raw hits (same circle from several thresholds/maps) before
    the expensive _quality check, keeping the best geometry per group."""
    ordered = sorted(raw, key=lambda c: FAMILY_PRIORITY.get(c.get('detect_family', 'contour'), 0), reverse=True)
    groups = []
    for item in ordered:
        cx, cy = item['center']; r = item['radius_px']
        placed = None
        for group in groups:
            ref = group[0]; rx, ry = ref['center']; rr = ref['radius_px']
            tol = max(2.5, .35 * max(r, rr))
            if (abs(cx - rx) <= tol and abs(cy - ry) <= tol
                    and .65 < r / max(1e-3, rr) < 1.55):
                placed = group; break
        if placed is None:
            groups.append([item])
        else:
            placed.append(item)
    return groups


def _verify_and_cluster(prep, strip, raw, relaxed=False):
    verified = []
    for group in _pre_merge_raw(raw):
        item = dict(group[0])
        cx, cy = item['center']; r = item['radius_px']
        q = _quality(prep, cx, cy, r, strip, relaxed)
        if q is None:
            continue
        item.update(contrast=q['contrast_enh'], contrast_raw=q['contrast_raw'],
                    contrast_enh=q['contrast_enh'], edge_support=q['support'],
                    radial_support=q['radial_support'], support=q['support'],
                    blue_fraction=q['blue_fraction'])
        item['_raw_members'] = group
        verified.append(item)
    # Cluster nearby verified hits from independent methods into one button.
    verified.sort(key=lambda c: c['contrast_raw'] + 30 * c['support'], reverse=True)
    clusters = []
    for item in verified:
        target_cluster = None
        for cluster in clusters:
            ref = cluster[0]
            tol = max(4., .55 * max(ref['radius_px'], item['radius_px']))
            ratio = item['radius_px'] / max(1e-3, ref['radius_px'])
            if (np.linalg.norm(np.asarray(ref['center']) - item['center']) <= tol
                    and .60 < ratio < 1.70):
                target_cluster = cluster; break
        if target_cluster is None:
            clusters.append([item])
        else:
            target_cluster.append(item)
    out = []
    for members in clusters:
        all_members = [m for v in members for m in v.get('_raw_members', [v])]
        families = sorted(set(m['detect_family'] for m in all_members))
        methods = sorted(set(m['circle_method'] for m in all_members))
        # Prefer geometry from full-circle fits (contour/Hough) over blob boxes.
        best = max(members, key=lambda m: (FAMILY_PRIORITY.get(m['detect_family'], 0),
                                           m['contrast_raw'] + 30 * m['support']))
        item = dict(best)
        item.pop('_raw_members', None)
        item['detect_sources'] = methods
        item['detect_families'] = families
        item['votes'] = len(all_members)
        if not relaxed:
            evidence = len(families) >= 2 or (len(all_members) >= 3 and item['contrast_raw'] >= 32. and item['support'] >= .60)
            if not evidence:
                continue
        out.append(item)
    out.sort(key=lambda c: (len(c['detect_families']), c['votes'], c['contrast_raw'] + 30 * c['edge_support']), reverse=True)
    return out


def _assign_pairs(found):
    if len(found) < 2:
        return []
    # In relaxed tracking Hough can return many single-vote false circles that
    # steal pair partners from the strong multi-method button detections.
    max_votes = max(int(c.get('votes', 1)) for c in found)
    if max_votes >= 2:
        min_votes = max(2, int(round(max_votes * .35)))
        strong = [c for c in found if int(c.get('votes', 1)) >= min_votes]
        if len(strong) >= 2:
            found = strong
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
    for strip in strips[:3]:
        found = _detect_on_strip(prep, strip)
        pairs = _assign_pairs(found)
        if not pairs:
            continue
        score = (len(pairs), strip['score'])
        if best is None or score > best[0]:
            best = (score, pairs)
        if len(pairs) >= 2:
            break
    return best[1] if best else []


class RoundButtonTracker:
    def __init__(self):
        self.key = None; self.last = None; self.last_time = 0.
        self.velocity = np.zeros(2); self.diagnostics = {}
        self.pair_history = []
        self.last_strip = None; self.last_strip_time = 0.
        self.strip_velocity = 0.

    def accept(self, color, result, reference):
        if not result.get('detected'):
            return
        target = result['target']; now = result['updated_at']
        if target.get('temporal_hold'):
            return
        point = np.asarray(target['center'], float)
        if self.last is not None and 0 < now - self.last_time < .5:
            measured = (point - np.asarray(self.last['center'], float)) / (now - self.last_time)
            self.velocity = .5 * self.velocity + .5 * measured
        else:
            self.velocity = np.zeros(2)
        if target.get('strip_box') and (not self.diagnostics.get('strip_reused') or self.diagnostics.get('fast_local')):
            box = target['strip_box']
            if self.last_strip is not None and 0 < now - self.last_strip_time < .5:
                delta = (box[0] + box[2]) / 2. - self.last_strip['center_x']
                measured_v = delta / (now - self.last_strip_time)
                self.strip_velocity = .5 * self.strip_velocity + .5 * measured_v
            self.last_strip = dict(box=box, width=int(box[2] - box[0] + 1),
                                   height=int(box[3] - box[1] + 1),
                                   center_x=float((box[0] + box[2]) / 2.),
                                   median=0., score=0.)
            self.last_strip_time = now
        self.last = dict(target); self.last_time = now

    def _near_strip(self, strips, now):
        if self.last_strip is None or not self.last_strip.get('box'):
            return None, False
        age = now - self.last_strip_time
        if not 0 <= age < 1.0:
            return None, False
        box = self.last_strip['box']; pw = self.last_strip['width']
        shift = float(np.clip(self.strip_velocity * age, -max(40., 1.2 * pw), max(40., 1.2 * pw)))
        pc = (box[0] + box[2]) / 2. + shift
        gate = max(32., .85 * pw) + 260. * min(age, .15)
        near = [s for s in strips if abs(s['center_x'] - pc) <= gate]
        if near:
            return min(near, key=lambda s: abs(s['center_x'] - pc)), False
        if age < .35:
            # Glare washed out the strip: reuse the last strip box (shifted by
            # measured strip motion, slightly padded) so locked tracking survives.
            pad = int(min(16., 4 + 45 * age))
            x0 = int(round(box[0] + shift)) - pad; x1 = int(round(box[2] + shift)) + pad
            x0 = max(0, x0); x1 = max(x0 + 7, x1)
            h = None
            if x0 > 2 and x1 < 638:
                reused = dict(box=[x0, int(box[1]), x1, int(box[3])], width=int(pw),
                              height=int(box[3] - box[1] + 1), center_x=float((x0 + x1) / 2.),
                              median=float(self.last_strip.get('median', 0.)), score=0., reused=True)
                return reused, True
        return None, False

    def _fast_local(self, color, role, age):
        """High-fps locked path: small ROI + no Hough, skips full-frame prep/strips."""
        center = np.asarray(self.last['center'], float)
        radius = float(self.last['radius_px'])
        max_disp = max(3. * radius, 90.)
        disp = np.clip(self.velocity * age, -max_disp, max_disp)
        predicted = center + disp
        gate = max(26., 1.8 * radius, 1.5 * float(np.linalg.norm(disp)) + 12.)
        half = int(round(max(2.4 * radius + 12., gate + radius + 10.)))
        h, w = color.shape[:2]
        px, py = int(round(predicted[0])), int(round(predicted[1]))
        x0 = max(0, px - half); x1 = min(w, px + half + 1)
        y0 = max(0, py - half); y1 = min(h, py + half + 1)
        if x1 - x0 < 12 or y1 - y0 < 12:
            return None
        last_box = [int(v) for v in self.last_strip['box']]
        lx0, ly0, lx1, ly1 = last_box
        bx0 = max(0, lx0 - x0); bx1 = min(x1 - x0 - 1, lx1 - x0)
        by0 = max(0, ly0 - y0); by1 = min(y1 - y0 - 1, ly1 - y0)
        if bx1 - bx0 < 6 or by1 - by0 < 6:
            return None
        cprep = _prepare(color[y0:y1, x0:x1])
        # Local crop median differs from the full-frame median; use the bright-scene
        # threshold so glare does not trip the outer_raw guard in _quality.
        cprep['threshold'] = 85.0
        patch = cprep['gray'][by0:by1 + 1, bx0:bx1 + 1]
        strip = dict(box=[int(bx0), int(by0), int(bx1), int(by1)],
                     width=int(self.last_strip.get('width', bx1 - bx0 + 1)),
                     height=int(by1 - by0 + 1),
                     center_x=float((bx0 + bx1) / 2.),
                     median=float(np.median(patch)), score=0., reused=True, local=True)
        self.diagnostics.update(strip_found=True, strip=last_box, circle_candidates=0,
                                pair_found=False, strip_reused=True, relaxed_search=True,
                                fast_local=True)
        found = _detect_fast(cprep, strip, relaxed=True)
        self.diagnostics['circle_candidates'] = len(found)
        for item in found:
            item['center'] = [float(item['center'][0] + x0), float(item['center'][1] + y0)]
            item['polygon'] = [[float(v[0] + x0), float(v[1] + y0)] for v in item['polygon']]
        eligible = [c for c in found
                    if np.linalg.norm(np.asarray(c['center']) - predicted) <= gate
                    and .5 < c['radius_px'] / radius < 2.0]
        chosen = None
        if eligible:
            eligible.sort(key=lambda c: (-int(c.get('votes', 1)), len(c.get('detect_families', [])),
                                         np.linalg.norm(np.asarray(c['center']) - predicted) / max(1., radius)
                                         + abs(np.log(c['radius_px'] / radius))))
            best = eligible[0]
            dist = float(np.linalg.norm(np.asarray(best['center']) - predicted))
            if int(best.get('votes', 1)) >= 2 or dist <= max(radius * .9, 10.):
                chosen = dict(best)
                chosen['pair_position'] = role
                chosen['paired'] = False
                chosen['tracking_source'] = 'fast_local_lock'
        if chosen is None and 0 <= age <= .45:
            if lx0 <= predicted[0] <= lx1 and ly0 <= predicted[1] <= ly1:
                chosen = dict(self.last)
                chosen['center'] = predicted.tolist()
                chosen['polygon'] = [[float(predicted[0] - radius), float(predicted[1] - radius)],
                                     [float(predicted[0] + radius), float(predicted[1] - radius)],
                                     [float(predicted[0] + radius), float(predicted[1] + radius)],
                                     [float(predicted[0] - radius), float(predicted[1] + radius)]]
                chosen['tracking_source'] = 'strip_temporal_hold'
                chosen['temporal_hold'] = True
                chosen['paired'] = bool(self.last.get('paired'))
                chosen.setdefault('pair_position', role)
        if chosen is None:
            return None
        if chosen.get('temporal_hold'):
            new_box = last_box
            shift = disp
        else:
            shift = np.asarray(chosen['center'], float) - center
            new_box = [int(round(lx0 + shift[0])), int(round(ly0 + shift[1])),
                       int(round(lx1 + shift[0])), int(round(ly1 + shift[1]))]
        new_box = [max(0, min(w - 1, new_box[0])), max(0, min(h - 1, new_box[1])),
                   max(0, min(w - 1, new_box[2])), max(0, min(h - 1, new_box[3]))]
        chosen['strip_box'] = new_box
        self.diagnostics.update(prediction_used=True, predicted_center=predicted.tolist(),
                                predicted_radius_px=radius, prediction_age_s=float(age),
                                strip=new_box, search_roi=new_box,
                                stable_frames=1 if not chosen.get('temporal_hold') else 0,
                                pair_found=not chosen.get('temporal_hold', False),
                                measurement_valid=not chosen.get('temporal_hold', False),
                                source=chosen.get('tracking_source', ''),
                                tracking_source=chosen.get('tracking_source', ''),
                                votes=int(chosen.get('votes', 0)),
                                locked=True, locked_role=role)
        return [chosen]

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
                                tracking_source='', source='', strip_reused=False,
                                relaxed_search=False, votes=0, fast_local=False)
        tight = self.last is not None and 0 <= age < .45
        if tight and self.last_strip is not None and self.last_strip.get('box'):
            fast = self._fast_local(color, role, age)
            if fast is not None:
                return fast
        prep = _prepare(color)
        strips = _find_strips(prep)
        self.diagnostics['strip_candidates'] = len(strips)
        found = []; pairs = []; role_candidates = []; strip = None
        if tight:
            strip, reused = self._near_strip(strips, now)
            if strip is not None and reused:
                # Only reuse the last strip box when the pixels there are still
                # dark; otherwise the robot/scene moved and reuse would invent
                # circles on the wall.
                rbx0, rby0, rbx1, rby1 = strip['box']
                patch = prep['gray'][rby0:rby1 + 1, rbx0:rbx1 + 1]
                if patch.size == 0 or float(np.median(patch)) > prep['threshold'] + 10.:
                    strip = None; reused = False
            if strip is not None:
                self.diagnostics['strip_reused'] = bool(reused or strip.get('reused'))
                found = _detect_on_strip(prep, strip, relaxed=True)
                pairs = _assign_pairs(found)
                role_candidates = [c for c in pairs if c['pair_position'] == role]
                self.diagnostics['relaxed_search'] = True
        if strip is None:
            best = None
            for s in strips[:3]:
                f = _detect_on_strip(prep, s); p = _assign_pairs(f)
                role_count = sum(1 for c in p if c['pair_position'] == role)
                score = (role_count, len(p), s['score'])
                if best is None or score > best[0]:
                    best = (score, s, f, p)
                if role_count >= 1:
                    break
            if best is not None and best[0][0] >= 1:
                strip, found, pairs = best[1], best[2], best[3]
                role_candidates = [c for c in pairs if c['pair_position'] == role]
                self.diagnostics['circle_candidates'] = len(found)
                self.diagnostics['relaxed_search'] = False
            elif strips:
                strip = strips[0]
        if strip is not None:
            self.diagnostics['strip_found'] = True
            self.diagnostics['strip'] = [int(v) for v in strip['box']]
        self.diagnostics['circle_candidates'] = max(self.diagnostics['circle_candidates'], len(found))
        self.diagnostics['pair_found'] = bool(role_candidates)
        chosen = None
        if tight:
            center = np.asarray(self.last['center'], float)
            radius = float(self.last['radius_px'])
            max_disp = max(3. * radius, 90.)
            disp = np.clip(self.velocity * age, -max_disp, max_disp)
            predicted = center + disp
            self.diagnostics.update(prediction_used=True, predicted_center=predicted.tolist(),
                                    predicted_radius_px=radius, prediction_age_s=float(age))
            if role_candidates:
                gate = max(26., 1.8 * radius, 1.5 * float(np.linalg.norm(disp)) + 12.)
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
                tight_gate = max(14., 1.5 * radius, 1.2 * float(np.linalg.norm(disp)) + 10.)
                singles = [c for c in found
                           if np.linalg.norm(np.asarray(c['center']) - predicted) <= tight_gate
                           and .55 < c['radius_px'] / radius < 1.8
                           and int(c.get('votes', 1)) >= 2]
                if singles:
                    chosen = min(singles, key=lambda c: np.linalg.norm(np.asarray(c['center']) - predicted) / max(1., radius)
                                 + abs(np.log(c['radius_px'] / radius)))
                    chosen = dict(chosen)
                    chosen['pair_position'] = role; chosen['paired'] = False
                    chosen['tracking_source'] = 'strip_single_lock'
            if chosen is None and strip is not None and 0 <= age <= .45:
                # Very short hold through a glare frame, only while the strip is
                # visible and the predicted locked button still sits inside it.
                bx0, by0, bx1, by1 = strip['box']
                if bx0 <= predicted[0] <= bx1 and by0 <= predicted[1] <= by1:
                    chosen = dict(self.last)
                    chosen['center'] = predicted.tolist()
                    chosen['polygon'] = [[float(predicted[0] - radius), float(predicted[1] - radius)],
                                         [float(predicted[0] + radius), float(predicted[1] - radius)],
                                         [float(predicted[0] + radius), float(predicted[1] + radius)],
                                         [float(predicted[0] - radius), float(predicted[1] + radius)]]
                    chosen['strip_box'] = [int(v) for v in strip['box']]
                    chosen['tracking_source'] = 'strip_temporal_hold'
                    chosen['temporal_hold'] = True
                    chosen['paired'] = bool(self.last.get('paired'))
                    chosen.setdefault('pair_position', role)
            self.diagnostics['stable_frames'] = 1 if chosen else 0
        elif role_candidates:
            self.pair_history = [v for v in self.pair_history if 0 <= now - v[0] <= .4]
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
            if chosen.get('tracking_source') == 'strip_temporal_hold':
                self.diagnostics['tracking_source'] = 'strip_temporal_hold'
            self.diagnostics.update(measurement_valid=not chosen.get('temporal_hold', False),
                                    source=chosen.get('tracking_source', ''),
                                    tracking_source=chosen.get('tracking_source', ''),
                                    votes=int(chosen.get('votes', 0)),
                                    search_roi=[int(v) for v in strip['box']] if strip is not None else None,
                                    locked=True, locked_role=role)
            return [chosen]
        self.diagnostics.update(measurement_valid=False, source='strip_lost')
        return []
