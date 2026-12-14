"""Round-button vision v8 (new file; v7/v6/v5/v4/v3/v2/old untouched).

v4 remains the navigation-end acquisition prior.  Tracking still uses the v2
silver-circle + optical-flow tracker, but with drift control:
  * pair-verified absolute detections (paired=True) are accepted directly and
    re-anchor the tracker whenever available;
  * weak branches (local_circle_flow / single_reacquire / unpaired) require
    two consecutive velocity-compensated, geometrically consistent frames
    before they count as a measurement; until then the predicted position is
    emitted as a hold frame (temporal_hold=True, measurement_valid=False);
  * relying on weak confirmations for too long triggers a v4 re-anchor;
  * the same v7-level upper<->lower jump rejection and 0.45s hold deadline apply.
"""
import time
import cv2
import numpy as np
import round_button_target_v4 as _v4
import round_button_target_v2 as _v2

HOLD_MAX = .45              # hold predicted lock through short detection gaps
PRIOR_MAX_AGE = .45         # track without fresh detection longer than this -> re-acquire via v4
REARM_AFTER_REJECTS = 10    # persistent rejects -> treat as genuine re-acquisition
JUMP_Y_FACTOR = 1.0         # vertical jump gate in radii (partner button is ~4 radii away)
JUMP_X_MIN = 28.0
WEAK_CONFIRM_AGE = .12      # max time between two consistent weak frames
WEAK_POS_TOL = .35          # residual gate in radii after velocity compensation
WEAK_POS_MIN = 5.0
WEAK_RADIUS_LO, WEAK_RADIUS_HI = .8, 1.25
REANCHOR_AFTER = .8         # weak-only tracking longer than this -> v4 re-anchor attempt


def candidates(color):
    return _v4.candidates(color)


class RoundButtonTracker:
    def __init__(self):
        self.key = None
        self.role = 'upper'
        self.last = None
        self.last_time = 0.
        self.velocity = np.zeros(2)
        self.rejects = 0
        self.misses = 0
        self.v4 = _v4.RoundButtonTracker()
        self.v2 = None
        self.weak_pending = None
        self.weak_since = None
        self.last_absolute_time = 0.
        self.diagnostics = {}

    def _base_diag(self):
        return dict(strip_found=False, strip=None, strip_candidates=0,
                    circle_candidates=0, pair_found=False, stable_frames=0,
                    measurement_valid=False, jump_rejected=False,
                    prediction_used=False, flow_points=0,
                    tracking_source='', source='', strip_reused=False,
                    relaxed_search=False, votes=0, fast_local=False,
                    locked=False, locked_role=self.role, mode='',
                    prior_age_s=None, search_roi=None,
                    weak_pending=False, weak_confirmed=False, reanchor=False,
                    v4={}, v2={})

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
        self.last = dict(target); self.last_time = now
        self.rejects = 0; self.misses = 0
        source = str(target.get('tracking_source', ''))
        if target.get('prior_acquired') or source.startswith('v4_'):
            self.v4.accept(color, result, reference)
            v2 = _v2.RoundButtonTracker()
            v2.key = self.key
            v2.last = dict(target)
            v2.last_time = now
            v2.velocity = self.velocity.copy()
            v2.gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
            v2.full_history = [(now, [dict(target)])]
            self.v2 = v2
            self.weak_pending = None
            self.weak_since = None
            self.last_absolute_time = now
        else:
            if self.v2 is not None:
                self.v2.accept(color, dict(result), reference)
            if source.startswith('v8_weak_confirmed_'):
                if self.weak_since is None:
                    self.weak_since = now
            else:
                # pair-verified absolute measurement re-anchors and clears weak mode
                self.last_absolute_time = now
                self.weak_since = None
                self.weak_pending = None

    def _hold(self, age):
        center = np.asarray(self.last['center'], float)
        radius = float(self.last['radius_px'])
        limit = max(2.5 * radius, 70.)
        predicted = center + np.clip(self.velocity * age, -limit, limit)
        chosen = dict(self.last)
        chosen['center'] = predicted.tolist()
        chosen['polygon'] = [[float(predicted[0] - radius), float(predicted[1] - radius)],
                             [float(predicted[0] + radius), float(predicted[1] - radius)],
                             [float(predicted[0] + radius), float(predicted[1] + radius)],
                             [float(predicted[0] - radius), float(predicted[1] + radius)]]
        chosen['tracking_source'] = 'v8_temporal_hold'
        chosen['temporal_hold'] = True
        chosen['paired'] = bool(self.last.get('paired'))
        chosen['pair_position'] = self.role
        chosen['role_locked'] = True
        return chosen

    def _jump_ok(self, cand, age):
        center = np.asarray(self.last['center'], float)
        radius = float(self.last['radius_px'])
        predicted = center + np.clip(self.velocity * age, -radius * 2.0, radius * 2.0)
        if cand.get('pair_position') not in (None, self.role):
            return False, 'role_changed'
        dy = float(cand['center'][1] - predicted[1])
        dx = float(cand['center'][0] - predicted[0])
        y_gate = max(8., JUMP_Y_FACTOR * radius)
        x_gate = max(JUMP_X_MIN, 1.6 * radius) + 1.5 * abs(float(self.velocity[0])) * min(age, .15)
        if abs(dy) > y_gate:
            return False, 'vertical_jump_%.1fpx' % abs(dy)
        if abs(dx) > x_gate:
            return False, 'horizontal_jump_%.1fpx' % abs(dx)
        ratio = float(cand['radius_px']) / max(1e-3, radius)
        if not .5 < ratio < 2.0:
            return False, 'radius_jump_%.2f' % ratio
        return True, ''

    def _weak_confirm(self, cand, now):
        center = np.asarray(cand['center'], float)
        radius = float(cand['radius_px'])
        confirmed = False
        pending = self.weak_pending
        if pending is not None:
            gap = now - pending['time']
            if 0 <= gap <= WEAK_CONFIRM_AGE:
                expected = pending['center'] + self.velocity * gap
                ratio = radius / max(1e-3, pending['radius'])
                if (np.linalg.norm(center - expected) <= max(WEAK_POS_MIN, WEAK_POS_TOL * radius)
                        and WEAK_RADIUS_LO < ratio < WEAK_RADIUS_HI):
                    confirmed = True
        self.weak_pending = dict(time=now, center=center, radius=radius)
        if self.weak_since is None:
            self.weak_since = now
        return confirmed

    def _acquire(self, color, reference, now):
        cands = self.v4.find(color, reference, now=now)
        v4d = dict(getattr(self.v4, 'diagnostics', {}) or {})
        if not cands:
            self.diagnostics.update(mode='search', v4=v4d)
            return []
        cand = cands[0]
        if cand.get('pair_position') not in (None, self.role):
            self.diagnostics.update(mode='search', jump_rejected=True,
                                    jump_reason='role_changed', v4=v4d)
            return []
        if cand.get('temporal_hold'):
            self.diagnostics.update(mode='search', v4=v4d)
            return []
        if not cand.get('paired') and self.last is not None:
            age = now - self.last_time
            if 0 <= age < 1.0:
                center = np.asarray(self.last['center'], float)
                radius = float(self.last['radius_px'])
                pred_y = center[1] + float(self.velocity[1]) * age
                if abs(float(cand['center'][1]) - pred_y) > max(2.0 * radius, 30.):
                    self.rejects += 1
                    if self.rejects < REARM_AFTER_REJECTS:
                        self.diagnostics.update(mode='search', jump_rejected=True,
                                                jump_reason='reacquire_vertical_jump', v4=v4d)
                        return []
        chosen = dict(cand)
        chosen['pair_position'] = self.role
        chosen['prior_acquired'] = True
        chosen['role_locked'] = True
        chosen['tracking_source'] = 'v4_prior_' + str(cand.get('tracking_source', 'acquire'))
        self.diagnostics.update(
            mode='acquire_prior', tracking_source=chosen['tracking_source'],
            source=chosen['tracking_source'], measurement_valid=True,
            locked=True, stable_frames=1, pair_found=True,
            votes=int(chosen.get('votes', 0)), v4=v4d,
            strip_found=bool(chosen.get('strip_box')),
            strip=chosen.get('strip_box'), search_roi=chosen.get('strip_box'),
            prediction_used=bool(v4d.get('prediction_used')),
            circle_candidates=int(v4d.get('circle_candidates', 0)))
        return [chosen]

    def _reanchor(self, color, reference, role, age, now):
        cands = self.v4.find(color, reference, now=now)
        v4d = dict(getattr(self.v4, 'diagnostics', {}) or {})
        self.diagnostics['v4'] = v4d
        if not cands:
            return None
        cand = cands[0]
        if cand.get('temporal_hold') or not cand.get('paired'):
            return None
        if cand.get('pair_position') not in (None, role):
            return None
        ok, why = self._jump_ok(cand, age)
        if not ok:
            self.diagnostics.update(jump_rejected=True, jump_reason='reanchor_' + why)
            return None
        chosen = dict(cand)
        chosen['pair_position'] = role
        chosen['prior_acquired'] = True
        chosen['role_locked'] = True
        chosen['tracking_source'] = 'v4_reanchor_' + str(cand.get('tracking_source', 'acquire'))
        self.diagnostics.update(
            mode='reanchor', tracking_source=chosen['tracking_source'],
            source=chosen['tracking_source'], measurement_valid=True,
            locked=True, stable_frames=1, pair_found=True, reanchor=True, v4=v4d,
            strip_found=bool(chosen.get('strip_box')), strip=chosen.get('strip_box'),
            search_roi=chosen.get('strip_box'), prior_age_s=float(age))
        return chosen

    def _track_v2(self, color, reference, role, age, now):
        if self.v2 is None:
            return None, {}
        ref = dict(reference)
        ref['target'] = dict(reference['target'])
        ref['target']['pair_position'] = role
        res = self.v2.find(color, ref, now=now)
        v2d = dict(getattr(self.v2, 'diagnostics', {}) or {})
        if not res:
            return None, v2d
        cand = res[0]
        if len(res) > 1:
            center = np.asarray(self.last['center'], float)
            radius = float(self.last['radius_px'])
            predicted = center + np.clip(self.velocity * age, -radius * 2.0, radius * 2.0)
            cand = min(res, key=lambda c: np.linalg.norm(np.asarray(c['center']) - predicted) / max(1., radius))
        return cand, v2d

    def find(self, color, reference, now=None):
        now = time.monotonic() if now is None else now
        key = (reference.get('image_sha256'), tuple(reference['target']['center']))
        if key != self.key:
            self.__init__(); self.key = key
        role = reference['target'].get('pair_position')
        if role not in ('upper', 'lower'):
            role = 'upper'
        self.role = role
        self.diagnostics = self._base_diag()
        if self.last is None:
            return self._acquire(color, reference, now)
        age = now - self.last_time
        if 0 <= age <= PRIOR_MAX_AGE and self.v2 is not None:
            if self.weak_since is not None and now - self.weak_since > REANCHOR_AFTER:
                anchored = self._reanchor(color, reference, role, age, now)
                if anchored is not None:
                    self.weak_pending = None
                    return [anchored]
            cand, v2d = self._track_v2(color, reference, role, age, now)
            self.diagnostics['v2'] = v2d
            if cand is not None:
                ok, why = self._jump_ok(cand, age)
                if ok:
                    src = str(cand.get('tracking_source', 'pair_reacquire'))
                    strong = bool(cand.get('paired')) and src in ('full_pair_stable', 'pair_reacquire')
                    if strong or self._weak_confirm(cand, now):
                        chosen = dict(cand)
                        chosen['pair_position'] = role
                        chosen['role_locked'] = True
                        chosen['tracking_source'] = ('v2_' + src) if strong else ('v8_weak_confirmed_' + src)
                        self.weak_pending = None
                        self.diagnostics.update(
                            mode='track', tracking_source=chosen['tracking_source'],
                            source=chosen['tracking_source'], measurement_valid=True,
                            locked=True, stable_frames=int(chosen.get('stable_frames', 1)),
                            pair_found=bool(chosen.get('paired')),
                            strip_found=bool(v2d.get('search_roi')),
                            strip=v2d.get('search_roi'), search_roi=v2d.get('search_roi'),
                            circle_candidates=int(v2d.get('full_candidates', 0)),
                            flow_points=int(v2d.get('flow_points', 0)),
                            prediction_used=bool(v2d.get('prediction_used')),
                            weak_confirmed=not strong, weak_pending=False,
                            prior_age_s=float(age))
                        self.misses = 0
                        return [chosen]
                    self.diagnostics.update(mode='weak_pending', weak_pending=True)
                else:
                    self.diagnostics.update(jump_rejected=True, jump_reason=why)
                    self.rejects += 1
                    self.weak_pending = None
            else:
                self.misses += 1
                if self.weak_pending is not None and now - self.weak_pending['time'] > WEAK_CONFIRM_AGE:
                    self.weak_pending = None
            if 0 <= age <= HOLD_MAX:
                held = self._hold(age)
                self.diagnostics.update(
                    mode='hold', tracking_source='v8_temporal_hold', source='v8_temporal_hold',
                    measurement_valid=False, locked=True, prediction_used=True,
                    weak_pending=bool(self.weak_pending),
                    predicted_center=held['center'], predicted_radius_px=float(self.last['radius_px']),
                    prediction_age_s=float(age), prior_age_s=float(age),
                    strip=held.get('strip_box') or self.diagnostics.get('strip'),
                    search_roi=held.get('strip_box') or self.diagnostics.get('search_roi'))
                return [held]
            if self.rejects >= REARM_AFTER_REJECTS:
                self.last = None; self.last_time = 0.; self.rejects = 0; self.misses = 0
                self.velocity = np.zeros(2); self.weak_pending = None; self.weak_since = None
            return self._acquire(color, reference, now)
        return self._acquire(color, reference, now)
