"""Vision-servo diagonal approach for the G1 elevator press.

r3z0608retest04b (new file, based on run_forward_soft_r3z0608retest04a.py): ONLY the
base approach / recovery changes; the wiggle7 press planner and retest04 binary are
unchanged. The 17:18 retest04a run never got to press: it ground around tx~0.48-0.51
for 30 steps (tiny 1-3cm requests each become one 4-8cm G1 stride, so it oscillated)
because the arm aim is shifted +4cm left while the base was centring raw ty to 0,
putting the arm target at torso y~+0.04 (outside IK); offline replay shows the real
feasible standoff is raw tx~0.465-0.485 at raw ty~-0.065 (arm y~-0.025). Also a
spurious coarse re-acquisition at 1.43m bypassed the close-range height lock, and the
following SEEK step was killed by a transient base_not_stationary precheck. Changes:
(1) base lateral aim now tracks TY_AIM=-.065 (4cm offset becomes workable -0.025);
(2) target standoff AIM_X .482->.475 with an acceptance band + hysteresis; arm planning
is only attempted in the plausible near real-normal window (saves 5-14s/loop on far or
coarse frames) and identical failed poses are not re-planned; a failed plan's own
reason directs the stance correction (hover-clearance error -> back off, IK/关节 error
-> step closer) instead of waiting 2 ALIGN turns; (3) implausible close-range jumps
(coarse re-acquisition to >1m or >5.5cm height/large tx jump) are rejected as
[SANITY] without updating last_good; (4) SEEK retryable precheck retries instead of
[STOP] and does not consume the seek budget. Vision module, soft4 controller, press
binary, wiggle7, speeds, guards and auto-press are untouched.

r3z0608retest04a (new file, based on run_forward_soft_r3z0608retest04.py): ONLY the
press sweep changes. The retest04 runs aligned and pressed to the deepest point but
the button never lit / contact was never confirmed. Press planner now uses
press_contact_planner_wiggle7: at the deepest contact it sweeps up/down/left/right
inside a 1cm radius for 3 rounds, pressing deepest at the centre after every
direction and inward at each 1cm offset (12+ repeated presses, 24/21/15 on the last
three scenes), ending at the deepest centre pose. Press depth, guards, IK, floors,
approach/vision/base, speeds, binary (target_press_quick_deep7_retest04) and
auto-press are all unchanged; retest04 and older files are not modified.

r3z0608 (on top of r3z0607): the r3z0607 run ALIGNED correctly but the button did not light -
the finger reached the -23mm surface limit and stopped short of real button travel. This build
presses DEEPER and firmer: press planner wiggle5 (DEEP_TARGET -.0263 / ACCEPT -.0240 / FLOOR
-.0268, guard mesh_min_gap -.028, and a full up/down/left/right SWEEP of the fingertip) and the
deep7 binary (surface limit -28mm, verify floors -.02699/-.02399) with contact_guard_quick_r3f
(raw 3->4 Nm, residual 3->4.5 Nm/120ms, following .060/.095 -> .080/.120 rad). Walking/aim
(nodepth4), base soft4, stance retry, AIM_X .482, speeds and auto-press are all unchanged.

r3z0607 (on top of r3z0606): restores r3z03's PROVEN walking/aim by switching the
vision module back from approach_scene_avg_nodepth5 (the external r3z08 variant, which
mis-aimed and made the robot walk past the button) to approach_scene_avg_nodepth4, the
exact module r3z03 uses. Only the import changes; deep6 press speed, soft4 drift fix,
stance retry, wiggle4, AIM_X .482, speeds, guards and auto-press are all unchanged.
(Both modules expose observe(calibration); nodepth4 adds no depth_free key, which the
runner treats as 'not blind' - same as r3z03.)

r3z0606 (on top of r3z0605): fixes the base stop-verify false abort 'drift while
zero velocity' that killed run 20261214_134828 (8.06cm measured vs the 8cm limit while
the base was still coasting at 4.1cm/s and had never been quiet for 0.6s). Only the
base controller changes -> build/base_adjust_soft4: drift is armed and counted ONLY
while the base is actually near-still (speed<.05, gyro<.15) for a sustained 0.25s;
any speed/gyro excursion resets the origin, so a braking glide or body rock can no
longer accumulate into a false drift. Press (deep6), stance retry, wiggle4, vision,
speeds, guards and auto-press are all unchanged.

r3z0605 (on top of r3z0604): ONLY the press-phase forward extension is faster. deep6
changes the [PRESS_STEP] duration from max(.15s, d/0.05) to max(.12s, d/0.08), i.e.
~1.5-2x faster hand extension into the wall, with a 120ms floor so the contact guard
keeps its detection window. Press depth (-21.3mm plan / -23mm surface), hover 5mm
closer, hand +5mm, RAISE/approach/return speeds, stance retry, vision, base guards
and auto-press are all unchanged.

r3z0604 (on top of r3z0603): when the arm cannot plan a path at the current standoff,
the base now CHANGES STANCE by itself and retries until a plan exists (then auto-press),
instead of printing [ALIGN]/[STOP] at the same spot. Root cause of the 12:33 stop:
scene tx=50.56cm, y=-0.94cm, real plane normal, but wiggle3/wiggle4 prepare() raised
('试按路径在当前关节范围内不可达' / '试按逆解变化过大') because deep5 needs tx<=~48.6cm
at that standoff; the runner only backed off when tx<47cm, so at 50.5cm it just ALIGNed
8 times and stopped. Two changes: (1) AIM_X .49 -> .482 so it keeps stepping closer
into the planning-feasible band; (2) when a step would be <2cm (blocked), after 2
blocked turns it takes a stance-correction step -- forward 2cm with up to 3cm lateral
centring when tx>=47cm, back 3cm when tx<47cm -- re-measures and replans. Retries stay
unlimited (BACKOFF_MAX=1e9); MAX_TRAVEL 10m is the only finite backstop. Offline on
scene_5 (tx .5056): plans at tx<=.4856 and at .482; scene_4 (y -6.4cm) plans at
tx<=.4973. Everything else (wiggle4/deep5 press, nodepth5, soft3, auto-press) unchanged.

r3z0603 (on top of r3z0602): (1) retry budgets are effectively unlimited:
BACKOFF_MAX / REACQUIRE_MAX / BLIND_BACKOFF_MAX = 1e9, so after any number of
back-offs it keeps re-detecting and retrying instead of stopping (MAX_TRAVEL
3.0 -> 10.0m only as a finite runaway backstop). (2) arm press is another 0.5cm
DEEPER: wiggle4 aims at -21.3mm (was -16.3mm; DEEP_ACCEPT -19mm, floor -21.8mm)
and plans the alignment hover 5mm closer to the wall; deep5 runtime surface limit
is -23mm (was -18mm) with verify floors -21.99/-18.99. Offline replay of run
20261214_122330 scene_9 reached a true -21.39mm plan (old -16.61mm). (3) the hand
aims 0.5cm HIGHER: RAISE_Z_M .005 -> .010. Everything else (vision nodepth5,
base_adjust_soft3, AIM_LEFT_M .035, speeds, guards, auto-press) is unchanged.

r3z0602 (on top of r3z06): (1) vision = approach_scene_avg_nodepth5: when the sticker
region cannot be fitted to a single plane (or the wall fit is unstable), do NOT raise
and let the runner blind-retreat; fall back to the red-cross 2D coordinate + wall
reference depth so the base keeps approaching/centring the button in view. Arm planning
still requires a real plane normal, so observe() keeps retrying until one is available.
(2) base = build/base_adjust_soft4: the 'drift while zero velocity' check is armed only
AFTER the base has first been observed quiet (speed<.025, gyro<.10). The normal braking
glide after a lateral/forward step no longer counts as drift (this aborted the 11:41,
12:04 and latest runs). Movement >8cm or yaw >.10rad AFTER the base was quiet is still
a hard fault; the 15s settle timeout is unchanged. The deeper press (wiggle3/deep4,
AIM_LEFT_M .035), speeds and every other guard are unchanged.

r3z06 (on top of r3z05): the arm press is 0.6cm DEEPER. wiggle3 aims at -16.3mm
(was -10.3mm), must reach >=14mm and keeps every waypoint above -16.8mm; the handoff
runs target_press_quick_deep4, whose surface runtime limit is -18mm (was -12mm) and
whose verify floors are -16.99/-13.99. Offline replay of the 11:41 plan measured
~-16.9mm reach at that standoff; deep4 accepted the -16.37mm plan (deep3 rejected it).
Everything else (base steps, vision, AIM_LEFT_M .035, speeds, guards, auto-press) is
unchanged.

r3z05 (on top of r3z04): base steps now run through build/base_adjust_soft2, whose
stop verification debounces the instantaneous gyro hard fault (single-frame >=.65 no
longer aborts; it must stay >=.65 for .20s, or hit .95). This fixes the two r3z03
exits where a backward correction/retreat step ended in "stop verification state
fault" from a one-frame gyro spike. AIM_LEFT_M stays .035 (r3z04) and every other
guard/step logic is unchanged.

r3z03 (on top of the frozen r3z02): the arm's FORWARD extension (举手姿势向前伸,
[FORWARD_STEP]) is faster. deep3 binary raises only that reach speed .28 -> .40 rad/s;
RAISE steps, the >0.20rad follow check, settle, and the low-speed press are unchanged.
Auto-press (r3z02) and everything else are identical to the frozen r3z02
(BASELINE_20261214_1120).

r3z02 (on top of the frozen r3z): the arm handoff now AUTO-confirms the press.
The deep2 binary prints [PRESS_READY] when the hand has reached the aligned
pre-press pose; arm_handoff_deep auto-sends 'PRESS' the moment that appears, so
it presses right after alignment with NO human PRESS input. The start RUN gate is
still manual; 'r' (retract) / Ctrl+C (cancel) remain available via stdin passthrough.
Everything else (far/fine two-phase approach, deep2 ACQUIRE relax, wiggle2 deep+up-right
sweep, nodepth4 vision, guards) is identical to the frozen r3z (BASELINE_20261214_1102).

r3z (on top of r3y): the far approach is now faster/more continuous. Default-mode
steps are hard-capped at 0.30m, so the old .22 forward cap lurched a remote approach
through many small settle-per-step moves. Now, while the button is far (tx>FAR_THRESH),
a single planned_translation step (same base_adjust_soft controller/guards, larger
envelope up to FAR_STEP_MAX=.60m) walks straight toward AIM_X; near the standoff the
proven small default steps finish and centre. Inter-step pause trimmed .2->.1s. No new
control mode is introduced: planned_translation only loosens the per-step envelope.
Arm press (deep2 + wiggle2), vision (nodepth4) and all stop/guard logic are unchanged.
NOTE (r3y, unchanged): ACQUIRE leg-speed abort is relaxed (deep2: pre-wait still stand,
6s ramp, hold-not-abort to .45); strict .25 stays for reach/press.

G1 cannot execute a pure small in-place turn: one step also translates the body
and overshoots yaw, which trips base_adjust's measured-step-displacement guard.
This driver therefore never turns. Instead each bounded step is a straight-line
DIAGONAL in the robot frame: forward toward AIM_X plus a small lateral component
that steers the torso back under the measured button, re-measuring with the
camera after every step. base_adjust_soft executes the (dx,dy) line and its guard
envelope grows with hypot(dx,dy), so a diagonal step is tolerated where a pure
yaw turn is not. Hands off to the existing arm press once a full arm plan is
feasible; the arm's own visual servo takes the last few cm.

r3u additions over r3t (operator feedback: "走太近不后退 / 用墙面深度伸手 / 一帧就能伸手别傻等"):
 - Losing the button below ~1m is treated as "too close / out of the fixed 43deg VFOV" and
   actively BACKS OFF instead of seeking forward: REACQUIRE_CLOSE_M .55->1.0m.
 - STABLE_TIMEOUT 6->3s so a lost button triggers recovery fast and last_good stays fresh
   (SEEK_MAX_AGE 10->20s). If there is NO usable history at all, it blind-creeps back
   (~5cm, capped) to widen the view so the button can re-enter frame.
 - New vision layer approach_scene_avg_nodepth2: when the button is 2-D detected but its own
   depth/close-plane is unstable, build the target from the WALL reference depth and return it
   as a REAL scene (coarse_depth_only=False) so try_plan()->HANDOFF is allowed. One detected
   frame is enough to attempt a press; no more standing still waiting for a stable depth.
 - Arm planning is attempted for any real scene (coarse included); only the fake blind-forward
   (depth_free) scene is excluded.

r3t additions over r3s:
 - Fixes the [WAIT_VISION] "won't move though the button is visible" stall: r3s's
   vision.json flipped valid True/False on 'image_target_unsynchronized' because the
   wall pipeline (~34 fps) trails the camera (~59 fps) by 2-4 frames at sample time,
   and wait_visual_ready needs 0.4s of unbroken valid. A StableVisionWatch with a
   wider sync tolerance (SYNC_TOL=8) keeps valid steady; real stalls are still caught.
 - Base SPEED stays .30 m/s: base_adjust_soft only accepts 0.25/0.30 (a .40 try was
   rejected non-retryably). Step sizes unchanged (near-target tx-AIM_X ~8cm by design,
   distant steps cap at .22m); the stall fix is what actually restores movement.

r3e additions over r3d:
 - While the button is DETECTED, lateral centring is slightly stronger (MAX_DY
   .06->.08) so a side offset is closed before we get close; this stops the
   button from sitting at the image edge, where template matching fails (TARGET
   LOST) and the button can no longer be measured at all.
 - When the button is LOST (detection/depth drops) but a recent good measurement
   exists, take a few BOUNDED blind steps derived from the last target/pixel to
   swing the button back toward image centre, re-measuring after each; if still
   lost after SEEK_MAX_STEPS, stop and ask the operator to re-centre by hand. If
   the button was never seen this run, stop instead of looping forever.

r3f addition over r3e:
 - Hands off to target_press_quick_r3e, whose following-error guard is relaxed
   (.060rad/200ms soft, .095rad hard) so the finger reaches the button instead
   of stopping ~3cm short on normal gravity droop / motion lag. Real contact
   guards (raw>=3Nm, residual>=3Nm/120ms, surface -5mm) are unchanged.

r3g addition over r3f:
 - Raise the ARM press target by RAISE_Z_M (.03) in torso +z because the hand
   was landing ~3cm low (calibration bias) and missing the button. Arm-plan
   only; base approach/centering unchanged; same r3e press binary.

r3h addition over r3g:
 - Use approach_scene_wd2, which no longer waits for the vision stability lock
   when the ONLY reason it is unlocked is 'depth_unavailable'/'depth_changing'
   (silver button has no button-patch depth). It drives from the wall reference
   depth instead. 2D jitter/motion still block; all plane-fit checks unchanged.

r3i addition over r3h:
 - Hands off to target_press_quick_r3f, which raises the ABSOLUTE following gates
   (fault() 0.15->0.25 rad; pre-press SETTLE 0.10->0.20 rad) so the +3cm-raised
   shoulder's static gravity droop (~0.10 rad) no longer aborts the forward
   extension before the press. Relative contact guard and raw/residual/surface
   contact guards are unchanged.

r3j addition over r3i:
 - Lower the arm aim 1.5cm (RAISE_Z_M .03->.015). With +3cm the press reached the
   model contact endpoint but logged 0 contact signal (max load ~1.25Nm), i.e. the
   hand was slightly high / not on the real button. Hand-only change; same r3f binary.

r3o addition over r3n:
 - Hand 1cm further toward robot-left (AIM_LEFT_M .035->.045) and press FIRMER + wiggle.
   Uses press_contact_planner_wiggle: same ~8mm deep stroke, but at the deep contact it
   presses UP/DOWN/LEFT/RIGHT (8mm in-plane sweep, +1.5mm firmer at each) to catch the
   button even if slightly off-centre, then returns to centre. Reuses the existing
   target_press_quick_deep binary (its -12mm surface limit accommodates the sweep; torque/
   following guards unchanged). If the wiggle can't be generated it falls back to the
   plain deep press, so it never regresses below the known-good version.

r3p addition over r3o (new file; r3o is untouched):
 - AUTONOMOUS BACK-OFF + RE-ACQUIRE instead of dumb waiting when it gets too close.
   (a) At standoff the arm plan can be infeasible (e.g. tx~0.475m, just inside the
       too-close IK zone), which used to spin forever on '[ALIGN] 已到目标站位'. Now,
       after a short settle, it takes a small BOUNDED BACKWARD step while the button is
       still detected (so base_adjust_soft is allowed to move) and re-measures; typically
       one ~3cm back-off restores a feasible plan. Capped at BACKOFF_MAX steps, then it
       stops and asks the operator rather than looping.
   (b) If the target is lost at close range (last good front < REACQUIRE_CLOSE_M), it
       prefers a backward re-acquire step over a forward/seek step, so a near-range
       loss recovers by easing back into a better view. Bounded by REACQUIRE_MAX and by
       the base's own vision gate (it only steps while a detection is valid).
   Motion is still 100% operator-initiated (RUN) and PRESS stays operator-only.

r3q addition over r3p (new file; r3p/r3o are untouched):
 - NO-DEPTH -> STEP FORWARD instead of standing still. At the very start the button
   often has no usable depth at all (silver/reflective) and also no wall-reference
   depth, so observe() raised and the base looped on '[WAIT_SCENE] 按钮中心无深度...'.
   r3q uses approach_scene_avg_nodepth, which on a genuine no-depth failure (button
   still detected in 2-D) returns a COARSE FORWARD scene aimed at the RED-CROSS pixel
   with a FIXED ~8cm forward step (no guessed absolute range). The driver then just
   steps forward+steer and re-measures; once real depth returns it resumes normal
   fine control. The number of consecutive blind forward steps is capped
   (NODEPTH_MAX); on hitting the cap it stops and asks the operator. The base still
   moves only while the button is detected (vision gate), so this never walks blind
   with no target at all.

r3r addition over r3q (new file; r3q/r3p/r3o are untouched):
 - REMOVE the blind-forward step cap. The operator reports 'after ~12 steps it can
   already see depth; do not set a step limit, if there is no depth just keep walking'.
   So the consecutive no-depth forward count no longer stops the run; it keeps stepping
   forward+steer while no depth and switches to normal control the moment real depth
   returns. MAX_TRAVEL raised 1.5m -> 3.0m so that cap does not trip first (was ~1.44m).
   It is still not unbounded motion: the base's own wall no-progress stall stop (3 bad
   steps in a row -> STOP), the MAX_ATTEMPTS=40 motion-step cap, the base vision gate
   (only steps while the button is detected) and base faults all still apply.

r3s addition over r3r (new file; r3r/r3q/r3p/r3o are untouched):
 - Actually BACK UP when we overshoot and lose the button. Two reasons the r3p back-off
   never fired in the field:
   (1) base_adjust_soft refuses to move unless vision.json valid==True, and valid went
       False whenever the button was not detected (target_lost) -- so a blind retreat
       could never execute. r3s ALSO drops 'target_lost'/'reference_missing' from the
       vision-failure list, so the base may step while the button is out of view. This
       only enables a RETREAT: every forward step still needs a real detection (observe
       and the depth-free scene both require detected), so it never drives forward blind.
   (2) the coarse no-depth scene reported a fake front=0.57m, so the 'front<0.55m' too-
       close test never matched. r3s now also retreats when the last measurement was a
       depth-free (blind) forward step ('blind'), i.e. right after walking too close.
   Retreat is a bounded backward step (REACQ_BACK_STEP ~5cm, up to REACQUIRE_MAX) that
   pulls the button back into view, then normal control resumes; the blind seek no longer
   fires in that state (it would otherwise step forward again). stable_scene timeout is
   shortened (6s) so a lost button leads to a retreat promptly instead of standing 20s.

r3n addition over r3m:
 - Do NOT wait for the 2-D stability lock. When the red cross keeps jittering
   (lock_reason 'center_jitter'/'target_moving'/'warming_up') the r3h/wd2 gate looped
   forever on '二维目标仍未稳定', so the robot stood still. r3n uses approach_scene_avg,
   which averages the RED CROSS position (the tracker's Kalman-filtered centre,
   'center_filtered') over a short burst and aims there immediately -- no stability
   wait, so it keeps going. Camera/freeze-sync/plane-fit/consistency checks unchanged.

r3m addition over r3l:
 - Let the BASE move when the button has no depth. VisionWatch writes vision.json
   valid=False with reason 'depth_missing' whenever the button surface has no depth
   (silver/reflective), even though the 2D target is detected and stable. Both the
   driver's wait_visual_ready and base_adjust_soft's vision()/watchdog key off that
   valid flag, so the base waited forever and never stepped. r3m monkeypatches
   R.vision_failures to DROP only the button-depth failures (depth_missing /
   depth_invalid / depth_out_of_range); every other check (camera ready/fresh,
   sequence alive, jpeg changing, target detected, reference saved, result fresh,
   image/target sync, service version) is untouched. The step distance already comes
   from the wall-reference depth, so this just makes the gate consistent with it.

r3l addition over r3k:
 - Fine position tweak: lower the hand 1cm (RAISE_Z_M .015->.005) and shift it 1.5cm
   further toward robot-left (AIM_LEFT_M .02->.035). Deep press (planner -8mm, surface
   -12mm) and all torque/following guards unchanged; height/aim are arm-plan only.

r3k addition over r3j:
 - Press DEEPER. Even after the height fix the press ended at the modelled wall with
   0 contact signal, so the modelled stroke was too shallow. Uses press_contact_planner_deep
   (penetration target -2mm -> -8mm, internal mesh hard guard -3mm -> -9.5mm) and hands
   off to target_press_quick_deep (surface limit -5mm -> -12mm so the deeper planned
   path is not blocked at the old limit). Height/aim (RAISE_Z_M .015) unchanged; real
   contact guards (raw>=3Nm, residual 3Nm/120ms, following-error) unchanged.

New file: does not modify any existing controller.
"""
import json, math, time, subprocess, fcntl, sys, signal, os, pty, select
from pathlib import Path
from datetime import datetime
sys.path.insert(0, '/home/lxy/GuideBot_goal_press_11')
import run_residual3 as R          # establishes correct module paths / helpers
import approach_scene_avg_nodepth4_lock as _vision   # r3z0607: nodepth4 proven vision; retest03: height-locked so the aim cannot jump from the upper to the lower button
R.observe = _vision.observe   # run_residual3.stable_scene calls module-global observe(c)
# r3m: stop treating "button has no depth" as a vision failure so vision.json goes
# valid:True and the base (base_adjust_soft.vision()/visual watchdog) is allowed to
# step using the wall-reference depth. All non-depth checks are preserved verbatim.
# r3s: also drop target_lost/reference_missing so the base MAY move while the button is
# out of view -- needed for a blind BACKWARD retreat after overshoot. Forward motion
# still requires a real detection (observe/depth-free scene both check detected), so
# this only ever enables retreating.
_BUTTON_DEPTH_REASONS = ('depth_missing', 'depth_invalid', 'depth_out_of_range',
                         'target_lost', 'reference_missing')
_orig_vision_failures = R.vision_failures
def _vision_failures_no_button_depth(s, w, now, lastchange, hashchange):
    return [r for r in _orig_vision_failures(s, w, now, lastchange, hashchange)
            if r not in _BUTTON_DEPTH_REASONS]
R.vision_failures = _vision_failures_no_button_depth   # VisionWatch.run resolves this as a module global

# r3t FIX: r3s still flapped vision.json valid True/False on 'image_target_unsynchronized':
# the wall/target pipeline (~34 fps) trails the camera sequence (~59 fps) by 2-4 frames at
# the instant VisionWatch samples the two endpoints, so |status.seq - wall.seq|>2 tripped on
# roughly every other poll. wait_visual_ready needs 0.4s of UNBROKEN valid, which never
# accumulated -> the base printed [WAIT_VISION] forever while the button was plainly detected
# (detected:true, depth 0.57m, tracking stable). Re-run the SAME watch with a wider sync
# tolerance; a genuine wall stall still trips it because the gap grows without bound (and
# target_result_stale covers a frozen wall regardless). Everything else identical to r3s.
import hashlib as _hashlib
from urllib.request import build_opener as _build_opener, ProxyHandler as _ProxyHandler
from concurrent.futures import ThreadPoolExecutor as _ThreadPool
SYNC_TOL = 8
class StableVisionWatch(R.VisionWatch):
    def run(self):
        op = _build_opener(_ProxyHandler({}))
        jpeg_pool = _ThreadPool(max_workers=1); jpeg_future = None
        lastseq = None; lastchange = 0.; last_hash = None; hashchange = 0.; last_jpeg = 0.; previous_valid = None
        while not self.stop.is_set():
            valid = False; reason = ''; w = {}; s = {}; now = time.monotonic()
            try:
                w = R.get(op, '/api/wall/status', .15); s = R.get(op, '/api/status', .15); now = time.monotonic()
                if s.get('sequence') != lastseq: lastseq = s.get('sequence'); lastchange = now
                if jpeg_future is not None and jpeg_future.done():
                    try:
                        h = _hashlib.sha256(jpeg_future.result()).hexdigest()
                        if h != last_hash: last_hash = h; hashchange = now
                    except Exception: pass
                    jpeg_future = None
                if jpeg_future is None and now - last_jpeg > .4:
                    jpeg_future = jpeg_pool.submit(lambda: _build_opener(_ProxyHandler({})).open(R.BASE + '/snapshot.jpg', timeout=.15).read()); last_jpeg = now
                failures = R.vision_failures(s, w, now, lastchange, hashchange)
                if w.get('version') != 'wall_vision_continuous_01': failures.append('start_new_vision_service_required')
                if abs(int(s['sequence']) - int(w['sequence'])) > SYNC_TOL: failures.append('image_target_unsynchronized')
                valid = not failures; reason = ','.join(failures)
            except Exception as e:
                reason = str(e)
            value = dict(time=time.monotonic(), valid=valid, reason=reason, sequence=lastseq,
                         detected=w.get('detected'), depth_m=w.get('depth_m'), depth_present=w.get('depth_m') is not None,
                         tracking_status=w.get('status'), camera_age_s=s.get('age_s'), search_mode=w.get('search_mode'))
            R.atomic(self.path, value)
            if previous_valid != valid:
                with self.path.with_suffix('.history.jsonl').open('a') as history: history.write(json.dumps(value) + '\n')
                previous_valid = valid
            self.stop.wait(.05)
        jpeg_pool.shutdown(wait=False)
R.VisionWatch = StableVisionWatch
from press_contact_planner_wiggle7 import prepare   # retest04a: 1cm-radius repeated 4-way sweep/press

ROOT = R.ROOT; G = R.G; URDF = R.URDF
MAX_TRAVEL = 10.0   # r3z0603: 3.0 -> 10.0 so unlimited retries have headroom; finite runaway backstop
SPEED = .30       # base_adjust_soft accepts ONLY 0.25 or 0.30 m/s (a .40 attempt got
                  # [BASE_REJECT] "translation speed must be 0.25 or 0.30m/s", non-retryable).
                  # .30 is the hard max. Perceived slowness was the [WAIT_VISION] stall
                  # (fixed by StableVisionWatch), not the speed value.
# retest04b: offline replay of the failed 17:18 scenes with wiggle7 shows the feasible
# standoff at raw ty~-0.065 is tx~0.465..0.485 (below -> hover box <2.5cm; above -> IK
# unreachable/jump). Aim the base at the centre of that band and keep raw ty negative
# (the arm plan still adds AIM_LEFT_M +.040, which lands at torso y~-0.025, reachable;
# at raw ty~0 it landed at +.04 and never planned).
AIM_X = .475      # feasible standoff centre for the +4cm arm aim (was .482)
X_BAND_LO = .466  # hysteresis: inside both bands, plan succeeds or error directs a stance step
X_BAND_HI = .486
TY_AIM = -.065    # base lateral target: raw ty kept ~-6.5cm right so arm aim y~-0.025
TY_BAND_LO = -.086
TY_BAND_HI = -.044
PLAN_MIN_X = .448  # retest04b: only try the expensive arm prepare in the plausible near band
PLAN_MAX_X = .492
PLAN_MIN_Y = -.115
PLAN_MAX_Y = -.005
BACK_STEP = .03   # max backward correction (m) if an overshoot lands inside the too-close zone
# r3z: two-phase approach. Default-mode steps are hard-capped at 0.30m by
# base_policy::validate, so the old .22 forward cap wasted ~27% of each stride and
# paid a fixed settle per step -> a far approach lurched through many small steps.
# FAR: while the button is still far, walk straight to the standoff in ONE
# planned_translation step (same controller/guards, just a larger envelope).
# NEAR: the proven small default steps that centre onto AIM_X.
FAR_THRESH = .85    # tx above this (m) -> use one big planned walk toward AIM_X
FAR_STEP_MAX = .60  # cap a single planned far-walk (m); planned_translation allows <=.90
NEAR_STEP = .29     # near default-mode per-step cap (m); base hard limit is .30
MAX_DY = .08      # per-step lateral correction cap (m); r3e raised .06->.08 to centre
                  # a side offset before close range (still hypot(dx,dy) < 0.30)
LATERAL_GAIN = .7 # fraction of measured lateral error to close per step
AIM_LEFT_M = .040 # r3z0608retest: .035->.040 = aim 0.5cm further LEFT; shift the ARM plan this many metres toward robot-left (+y).
                  # Was .02; add 1.5cm more left so the hand lands on the button (it was
                  # still landing right of it). Affects only the arm press target (HANDOFF),
                  # NOT the base centering, which still tracks the real button.
                  # Robot-left = image-left = +y (verified).
RAISE_Z_M = .005  # r3z0608retest: .010->.005 = aim 0.5cm further DOWN; aim the ARM press target up in torso +z.
                  # Was .015; lower 1cm more so the hand sits on the button. Arm-plan only,
                  # on top of prepare()'s own raise_m.
# r3e bounded reacquisition (blind seek) when the button drops off the frame.
SEEK_MAX_STEPS = 6     # consecutive blind steps allowed before giving up
SEEK_MAX_AGE = 20.0    # r3u: 10->20s so a few fast failed measurements keep last_good usable for back-off
SEEK_FWD = .05         # per-step forward component (m): forward-dominant diagonal
SEEK_BACK = .04        # per-step backward component (m) when the button sits at the top edge
SEEK_LAT = .05         # per-step lateral component (m) toward image centre
SEEK_HYPOT = .08       # hard cap on one seek step (m), well inside the base envelope
NEVER_SEEN_STOP = 20   # consecutive failed measurements with no history -> stop for human
# r3p: autonomous back-off / re-acquire when too close to plan, or target lost at range.
BACKOFF_STEP = .03       # one backward step (m); ~3cm brings tx~0.475m back into the 0.48-0.50 feasible band
BACKOFF_LAT = .02        # max lateral component during a back-off (m); keeps the step gentle
STANCE_STEP = .025       # retest04b: forward nudge when the plan says too far / IK (m)
STANCE_LAT = .03         # r3z0604: max lateral component during a stance nudge (m)
SANITY_MISS_MAX = 10     # retest04b: consecutive implausible measurements -> stop safely
SANITY_MAX_AGE = 60.0    # how long a near last_good keeps guarding against bogus jumps
BACKOFF_MAX = 10**9      # r3z0603: unlimited (was 4); keep retrying at standoff
ALIGN_BLOCKED_STOP = 8   # consecutive ALIGN turns with no back-off budget left -> stop for human
REACQUIRE_MAX = 10**9    # r3z0603: unlimited (was 8); keep re-detecting after back-offs
REACQUIRE_CLOSE_M = 1.00  # r3u: .55->1.0m — losing the button below ~1m almost always means too close /
                          # out of frame (fixed 43deg VFOV), so BACK OFF rather than seek forward into the wall.
REACQ_BACK_STEP = .05    # r3s: per-step backward distance (m) when retreating to re-acquire a lost button
STABLE_TIMEOUT = 3        # r3u: 6->3s so a lost button triggers recovery fast and last_good stays fresh
BLIND_BACKOFF_AFTER = 4   # r3u: after this many consecutive no-history misses, creep back blindly to widen view
BLIND_BACKOFF_MAX = 10**9  # r3z0603: unlimited (was 6); blind retreat may continue until re-detected
NODEPTH_MAX = None       # r3r: no step limit on no-depth blind forward (keep walking until depth); bounded by MAX_TRAVEL/stall/attempts


def arm_state(tries=6):
    """Read arm joint state via the safe helper, which prints the snapshot then
    std::_Exit()s before any DDS teardown (the original read_state_pose could
    intermittently SIGABRT in CloseChannel/destructors and kill this driver).
    Retries to ride out transient DDS init failures."""
    exe = str(G / 'build/read_state_pose_safe')
    last = None
    for _ in range(tries):
        p = subprocess.run([exe], capture_output=True, text=True)
        out = (p.stdout or '').strip()
        try:
            return json.loads(out)
        except Exception:
            last = 'rc=%s out=%r err=%r' % (p.returncode, out[-160:], (p.stderr or '')[-160:])
            time.sleep(.4)
    raise RuntimeError('read_state_pose_safe failed after %d tries: %s' % (tries, last))


_last_plan_err = ''


def try_plan(state, c, scene):
    global _last_plan_err
    _last_plan_err = ''
    try:
        # r3c: aim the arm AIM_LEFT_M to robot-left of the measured button so the
        # hand lands on it instead of ~2cm right. Base approach is untouched.
        aim = dict(scene)
        t = list(scene['target_torso_m'])
        t[1] += AIM_LEFT_M
        t[2] += RAISE_Z_M   # r3g: raise the aim ~3cm so the hand reaches the button height
        aim['target_torso_m'] = t
        p = prepare(state, c, aim, URDF, raise_m=.02)
        if p.get('command_path_rad') and p.get('press_path_rad'):
            return p
        _last_plan_err = 'prepare 未返回完整手臂路径'
    except Exception as e:
        _last_plan_err = str(e)
        return None
    return None


def in_plan_zone(scene):
    """retest04b: only run the expensive arm prepare at a plausible near standoff
    with a real plane normal. Far/coarse frames just walk/centre; this removes a
    5-14s failed prepare from every approach loop."""
    t = scene.get('target_torso_m')
    if not t or len(t) < 3:
        return False
    if scene.get('coarse_depth_only') or scene.get('normal_torso') is None:
        return False
    tx, ty = float(t[0]), float(t[1])
    return PLAN_MIN_X <= tx <= PLAN_MAX_X and PLAN_MIN_Y <= ty <= PLAN_MAX_Y


def pose_key(scene):
    t = scene.get('target_torso_m') or [0, 0, 0]
    n = scene.get('normal_torso') or [0, 0, 0]
    return tuple([round(float(v), 2) for v in list(t)[:3]] +
                 [round(float(v), 1) for v in list(n)[:3]])


def scene_implausible(scene, last_good):
    """retest04b: reject a close-range measurement that jumps to a bogus far/other
    height target (the 17:18 run's coarse 1.43m / z=.252 re-acquisition after a
    valid 0.52m / z=.388 frame, which bypassed the vision height lock at x>.85)."""
    if last_good is None:
        return False, ''
    lt = (last_good.get('scene') or {}).get('target_torso_m')
    t = scene.get('target_torso_m')
    if not lt or not t or len(lt) < 3 or len(t) < 3:
        return False, ''
    px, pz = float(lt[0]), float(lt[2])
    tx, tz = float(t[0]), float(t[2])
    if px >= .95 or time.monotonic() - last_good['t'] > SANITY_MAX_AGE:
        return False, ''
    coarse = bool(scene.get('coarse_depth_only')) or scene.get('normal_torso') is None
    dz = abs(tz - pz)
    if coarse and tx > 1.0:
        return True, '近站后粗测前方跳到%.0fcm(高%.0fcm)' % (tx*100, tz*100)
    if coarse and tx - px > .15:
        return True, '粗测前方突增%.0fcm' % ((tx - px)*100)
    if dz > .055 and (coarse or tx - px > .10 or abs(tx - px) > .15):
        return True, '位置/高度突跳 dx=%.0fcm dz=%.0fmm' % ((tx - px)*100, dz*1000)
    return False, ''


def base_forward(dx, dy, folder, round_id, vt=20, planned=False):
    # r3z: planned_translation uses the same base_adjust_soft controller/guards but a
    # larger envelope (hypot<=.90, no yaw). Default mode is hard-capped at .30m, so a
    # far walk uses planned to cover more ground in one continuous move.
    lim = FAR_STEP_MAX if planned else .29
    if math.hypot(dx, dy) > lim + 1e-6 or math.hypot(dx, dy) < 1e-6:
        raise ValueError('step outside base envelope: dx=%.3f dy=%.3f planned=%s' % (dx, dy, planned))
    R.conflicts()
    R.wait_visual_ready(folder / 'vision.json', timeout=vt)
    R.atomic(folder / 'operator.json', dict(operator_run=True, confirmed_at=time.monotonic()))
    step_file = folder / ('step_%d.json' % round_id)
    R.atomic(step_file, dict(dx_m=float(dx), dy_m=float(dy), yaw_rad=0.0,
                             speed_m_s=SPEED, continuous_approach=False,
                             planned_translation=bool(planned)))
    R.conflicts()
    end = None; reject = None
    with (folder / 'base.log').open('a') as log:
        p = subprocess.Popen(
            [str(ROOT / 'build/base_adjust_soft4'), str(step_file),
             str(folder / 'vision.json'), str(folder / 'operator.json')],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        try:
            for line in p.stdout:
                print(line, end='', flush=True); log.write(line); log.flush()
                if line.startswith('[BASE_END] '):
                    end = json.loads(line[len('[BASE_END] '):])
                elif line.startswith('[BASE_REJECT] '):
                    try:
                        reject = json.loads(line[len('[BASE_REJECT] '):])
                    except ValueError:
                        reject = line[len('[BASE_REJECT] '):].strip()
            code = p.wait()
        except BaseException:
            p.send_signal(signal.SIGINT); p.wait(timeout=8); raise
    return code, end, reject


def seek_step(last_good):
    """One small, bounded step to bring the (now-lost) button back toward image
    centre, derived from the last good measurement. Returns (dx, dy, why) in the
    robot frame, or None when there is nothing sensible to do (e.g. the last
    target was already centred, so the loss is not positional). Blind: this runs
    with no current detection, so every component is deliberately small."""
    sc = last_good.get('scene') or {}
    t = sc.get('target_torso_m') or [0.0, 0.0, 0.0]
    ty = float(t[1])
    p = last_good.get('pixel'); wh = last_good.get('wh')
    # Lateral: move toward the button's side so it swings toward image centre.
    # Same sign convention as the normal approach dy (robot-left = image-left = +y).
    lat = max(-SEEK_LAT, min(SEEK_LAT, LATERAL_GAIN * ty))
    if abs(lat) < .015 and p is not None and wh and wh[0] > 0:
        u_norm = p[0] / float(wh[0])
        if u_norm > .5:   lat = -min(1.0, (u_norm - .5) * 4.0) * SEEK_LAT
        elif u_norm < .5: lat =  min(1.0, (.5 - u_norm) * 4.0) * SEEK_LAT
    v_norm = None
    if p is not None and wh and len(wh) == 2 and wh[1] > 0:
        v_norm = p[1] / float(wh[1])
    dx = 0.0; why = '横向'
    if v_norm is not None and v_norm < .30:
        dx = -SEEK_BACK; why = '顶边后退'      # high in frame -> too close/high -> ease back
    elif v_norm is not None and v_norm > .70:
        dx =  SEEK_FWD;  why = '底边前进'      # low in frame -> too far/low -> ease in
    else:
        if abs(lat) < .015:
            return None                        # was centred -> loss not positional (glare/transient)
        dx = SEEK_FWD; why = '侧边斜移'
        lim = .4 * dx                          # keep forward-dominant so G1 actually strides
        lat = max(-lim, min(lim, lat))
    if abs(dx) < 1e-9 and abs(lat) < .015:
        return None
    h = math.hypot(dx, lat)
    if h < .01:
        return None
    if h > SEEK_HYPOT:
        s = SEEK_HYPOT / h; dx *= s; lat *= s
    return dx, lat, why


def backoff_xy(last_good, step=BACKOFF_STEP):
    """r3p: one small BOUNDED backward step (dx<0) to widen the view / restore a
    feasible standoff, with a gentle lateral nudge toward the last-known button
    side so it re-centres on the way back. Uses the last good measurement (blind),
    so every component is deliberately tiny. Returns (dx, dy) in the robot frame."""
    sc = last_good.get('scene') or {}
    t = sc.get('target_torso_m') or [0.0, 0.0, 0.0]
    ty = float(t[1])
    lat = max(-BACKOFF_LAT, min(BACKOFF_LAT, LATERAL_GAIN * ty))
    return -step, lat


def legs_settled(timeout=25):
    """Read-only gate: wait until leg joint speeds are calm before arm handoff.
    The press controller aborts during ACQUIRE if any leg hits 0.25 rad/s, and
    during press/return at 0.18. A single calm window can miss a transient
    spike (e.g. legs still recovering from the last base step), so require two
    calm windows (<=0.10 rad/s held 1.0s each) separated by a quiet gap."""
    probe = ROOT / 'build/leg_speed_probe'

    def calm_window():
        p = subprocess.Popen([str(probe), str(timeout), '0.10', '1.0'],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, bufsize=1)
        try:
            for line in p.stdout:
                print(line, end='', flush=True)
            code = p.wait()
        except BaseException:
            p.send_signal(signal.SIGINT); p.wait(timeout=8); raise
        return code == 0

    while True:
        if calm_window():
            time.sleep(2.0)   # quiet gap: a momentarily-still robot gets caught here
            if calm_window():
                print('[SETTLE] 腿部已静止（双重确认），可安全交给手臂。', flush=True)
                return
            print('[SETTLE] 二次复核时腿部又动了，继续等稳定。', flush=True)
        else:
            print('[SETTLE] 腿部仍在动，保持站位，继续等待后再交给手臂。', flush=True)
        time.sleep(1.0)


def arm_handoff_deep(plan_file, folder):
    """r3z0608retest04a: same as retest04 but the deep-contact sweep repeats up/down/left/right in a 1cm radius for >=10 presses (wiggle7).
    Launches the deep7 binary (deep6 + -28mm surface + raised contact guard) and auto-confirms PRESS. The binary prints '[PRESS_READY] ... 输入PRESS'
    once the hand has reached the aligned pre-press pose; this handoff auto-sends
    'PRESS\\n' the moment that marker appears, so it presses right after alignment
    with NO human PRESS input. The operator RUN gate at start is still manual, and
    stdin is still passed through so 'r' (retract) / Ctrl+C (cancel) remain available.
    It keeps the raised ABSOLUTE following gates (fault() 0.25 rad, pre-press
    SETTLE 0.20 rad) and relaxes the modelled-surface limit to -28mm so the deeper
    (~26mm) planned stroke is not blocked early. The relative following guard
    (.080/.120) and real contact guards (raw>=4Nm, residual 4.5Nm/120ms) are raised
    (r3f) so a firm button press is not cut short.
    New file; does not modify run_residual3 or old binaries."""
    exe = ROOT / 'arm_residual3/build/target_press_quick_deep7_retest04'
    master, slave = pty.openpty()
    child = subprocess.Popen([str(exe), str(plan_file)], stdin=slave, stdout=slave,
                             stderr=slave, start_new_session=True)
    os.close(slave)
    print('[ARM_HANDOFF_deep] r3z0608retest04a 自动按压(同retest04+对准后1cm半径上下左右反复按压>=10次+r3g高力阈值+锁上行键+防掉臂:接近/收回放宽跟随门,前伸0.30)：本次RUN授权继续举手；到位对准后【自动按下去，无需输入PRESS】；r收回，Ctrl+C取消。', flush=True)
    tail = b''; sent_run = False; sent_press = False
    try:
        with (folder / 'arm.log').open('wb') as log:
            while True:
                ready, _, _ = select.select([master, sys.stdin.fileno()], [], [], .1)
                if master in ready:
                    try:
                        data = os.read(master, 8192)
                    except OSError:
                        break
                    if not data:
                        break
                    log.write(data); log.flush(); os.write(sys.stdout.fileno(), data)
                    tail = (tail + data)[-16000:]
                    if not sent_run and '输入 RUN 并回车'.encode() in tail:
                        os.write(master, b'RUN\n'); sent_run = True
                    if not sent_press and b'[PRESS_READY]' in tail:
                        os.write(master, b'PRESS\n'); sent_press = True
                        print('[AUTO_PRESS] 检测到已对准([PRESS_READY])，自动按下（PRESS）；如需中止按 r 或 Ctrl+C。', flush=True)
                if sys.stdin.fileno() in ready:
                    data = os.read(sys.stdin.fileno(), 4096)
                    if data:
                        os.write(master, data)
                    else:
                        os.killpg(child.pid, signal.SIGINT)
                if child.poll() is not None and not ready:
                    break
    except BaseException:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
        child.wait(timeout=12); raise
    finally:
        os.close(master)
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT); child.wait(timeout=12)
    return child.returncode


def main():
    if not sys.stdin.isatty():
        print('必须在现场交互终端运行'); return 1
    folder = Path.home() / '.local/state/guidebot/auto_wall_press_forward_soft_01' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True, exist_ok=True)
    lock = (folder.parent / 'session.lock').open('a'); fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    c = json.loads((Path.home() / '.local/state/guidebot/camera_body_calibration_01/current.json').read_text())
    print('对角小步逼近（前进+小幅横移对准按钮，不转身）；进入0.57米内交给右臂按压。日志：', folder, flush=True)
    print('确认脚下平整、周围1米内无人无障碍、机器人已站立；输入 RUN 开始，q 退出。r3z0608retest04b：横向站点ty=-6.5cm、站位0.466~0.486m、异常测量[SANITY]过滤、失败计划按原因定向调站位；对准后【自动按下，无需输入PRESS】（随时可 r 收回 / Ctrl+C 取消）。', flush=True)
    if input().strip() != 'RUN':
        return 0
    R.atomic(folder / 'operator.json', dict(operator_run=True, confirmed_at=time.monotonic()))
    watch = R.VisionWatch(folder / 'vision.json'); watch.start(); travel = 0.0
    try:
        last_net = None; stalls = 0; blocked = 0
        round_id = 0; attempts = 0; retries = 0
        last_good = None; seek_steps = 0; measure_fail = 0
        backoffs = 0; reacquire = 0   # r3p autonomous back-off budgets
        nodepth_steps = 0             # r3q consecutive no-depth blind forward steps
        blind_backoffs = 0            # r3u blind back-offs when there is no usable last_good
        sanity_ignores = 0            # retest04b consecutive implausible near-range jumps
        plan_fail_key = None; plan_fail_err = ''
        MAX_ATTEMPTS = 40
        while attempts < MAX_ATTEMPTS:
            R.conflicts()
            print('[MEASURE] 读取当次墙面和收回状态。', flush=True)
            try:
                scene = R.stable_scene(c, timeout=STABLE_TIMEOUT)
            except Exception as e:
                msg = str(e)
                if any(k in msg for k in ['内参已改变', '畸变', '重新验证标定']):
                    print('[STOP] 标定异常，需重新验证：%s' % e, flush=True); return 1
                measure_fail += 1
                lost = any(k in msg for k in ['未识别到', '过期', '有效深度', '位置稳定',
                                              '深度不一致', '墙面', '超出'])
                # r3s: overshoot recovery. If the button is lost after (a) walking forward
                # with NO depth (blind) or (b) getting very close, actively BACK UP to pull
                # it back into view. target_lost/reference_missing are dropped from
                # vision_failures so the base is allowed to step backward while the button
                # is out of view; forward motion still needs a real detection, so this only
                # ever retreats. Short vt so a still-dead camera does not block for 20s.
                front = None; blind = False
                if last_good is not None:
                    lg = last_good.get('scene') or {}
                    lt = lg.get('target_torso_m')
                    if lt:
                        front = float(lt[0])
                    blind = bool(lg.get('depth_free'))
                close = front is not None and front < REACQUIRE_CLOSE_M
                # r3v: at the near range (0.40m..<1.0m) a non-blind lost/failed frame is almost
                # always a transient detection or depth-sync flap -- HOLD and re-measure fast
                # instead of backing off. r3u retreated here, and that 3cm retreat tripped 'drift
                # while zero velocity' -> [STOP] self-exit. Retreat is only for after a blind-forward
                # overshoot (blind) or a genuinely-too-close history (<0.40m).
                standoff = front is not None and .40 <= front < REACQUIRE_CLOSE_M
                if (standoff and not blind and last_good is not None
                        and time.monotonic() - last_good['t'] <= SEEK_MAX_AGE):
                    print('[HOLD] 站位处(前方%.1fcm)暂无可规划深度，保持停车快速重测（不后退）。' % (front*100), flush=True)
                    time.sleep(.4); continue
                if (last_good is not None and reacquire < REACQUIRE_MAX
                        and time.monotonic() - last_good['t'] <= SEEK_MAX_AGE
                        and (blind or close)):
                    reacquire += 1
                    bx, by = backoff_xy(last_good, REACQ_BACK_STEP)
                    tag = ('之前无深度盲目前进、可能走过头' if blind
                           else ('已到很近(前方%.1fcm)' % (front*100) if front is not None else '目标丢失'))
                    print('[REACQUIRE] 目标丢失(%s)，主动后退%.1fcm把方块拉回视野（第%d/%d次）。'
                          % (tag, -bx*100, reacquire, REACQUIRE_MAX), flush=True)
                    try:
                        code, end, reject = base_forward(bx, by, folder, round_id, vt=4.0)
                    except Exception as ee:
                        retries += 1
                        print('[RETRY] 后退找回步启动/视觉等待异常：%s；保持停车(第%d次)。' % (ee, retries), flush=True)
                        time.sleep(.8); continue
                    if end is None:
                        print('[RETRY] 后退找回步未执行(%r)；等视觉恢复后重试。' % (reject,), flush=True)
                        time.sleep(.8); continue
                    round_id += 1
                    travel += float(end.get('path_distance_m', 0.0))
                    if travel > MAX_TRAVEL + .0001:
                        print('[STOP] 累计路径超过%.0fcm，停车。' % (MAX_TRAVEL*100), flush=True); return 1
                    reason = end.get('reason') or ''
                    hard = (not end.get('settled')) or end.get('cancelled') or end.get('stop_return') != 0
                    fatal = hard or any(m in reason for m in ('state fault', 'nonfinite', 'drift while zero velocity',
                                                              'turn command', 'SetVelocity rejected',
                                                              'locomotion mode changed', 'another motion library controller'))
                    if fatal:
                        print('[STOP] 后退找回步底盘停止：%s（详见 base.log）。' % reason, flush=True); return 1
                    time.sleep(.3); continue
                if (lost and not blind and not close and last_good is not None
                        and time.monotonic() - last_good['t'] <= SEEK_MAX_AGE
                        and seek_steps < SEEK_MAX_STEPS):
                    step = seek_step(last_good)
                    if step is None:
                        print('[RETRY] 按钮丢失但上次已居中，判定为瞬时(反光/过曝)，保持停车重测(第%d次)：%s'
                              % (measure_fail, e), flush=True)
                        time.sleep(1.2); continue
                    sx, sy, why = step
                    seek_steps += 1
                    print('[SEEK] 按钮丢失(%s)，按最后一帧方向盲移找回 dx=%.1fcm dy=%.1fcm（第%d/%d步）'
                          % (why, sx*100, sy*100, seek_steps, SEEK_MAX_STEPS), flush=True)
                    try:
                        code, end, reject = base_forward(sx, sy, folder, round_id)
                    except Exception as ee:
                        retries += 1
                        print('[RETRY] 找回步启动异常：%s；保持停车(第%d次)。' % (ee, retries), flush=True)
                        time.sleep(1.2); continue
                    if end is None:
                        if isinstance(reject, dict) and R.retryable_precheck(code, reject, False):
                            seek_steps = max(0, seek_steps - 1)
                            retries += 1
                            reasons = ','.join(reject.get('reasons', []))
                            print('[RETRY] 找回步预检暂未通过(%s)，保持停车，稍后重试(第%d次)。' % (reasons, retries), flush=True)
                            time.sleep(1.0); continue
                        print('[STOP] 找回步未执行：%r（详见 base.log）。' % (reject,), flush=True); return 1
                    round_id += 1
                    travel += float(end.get('path_distance_m', 0.0))
                    if travel > MAX_TRAVEL + .0001:
                        print('[STOP] 累计路径超过%.0fcm，停车。' % (MAX_TRAVEL*100), flush=True); return 1
                    reason = end.get('reason') or ''
                    hard = (not end.get('settled')) or end.get('cancelled') or end.get('stop_return') != 0
                    fatal = hard or any(m in reason for m in ('state fault', 'nonfinite', 'drift while zero velocity',
                                                              'turn command', 'SetVelocity rejected',
                                                              'locomotion mode changed', 'another motion library controller'))
                    if fatal:
                        print('[STOP] 找回步底盘停止：%s（详见 base.log）。' % reason, flush=True); return 1
                    time.sleep(.3); continue
                stale_history = (last_good is None
                                 or time.monotonic() - last_good['t'] > SEEK_MAX_AGE)
                if (stale_history and measure_fail >= BLIND_BACKOFF_AFTER
                        and blind_backoffs < BLIND_BACKOFF_MAX):
                    # r3u: no usable recent measurement (e.g. a fresh RUN started already too
                    # close, or the button has been out of the fixed 43deg vertical FOV). Creep
                    # straight back, blind, to widen the view so the button can re-enter frame.
                    blind_backoffs += 1
                    print('[REACQUIRE] 持续看不到按钮且无可用历史(疑似贴太近/出画面)，盲退%.1fcm扩视野（第%d/%d次）。'
                          % (REACQ_BACK_STEP*100, blind_backoffs, BLIND_BACKOFF_MAX), flush=True)
                    try:
                        code, end, reject = base_forward(-REACQ_BACK_STEP, 0.0, folder, round_id, vt=4.0)
                    except Exception as ee:
                        retries += 1
                        print('[RETRY] 盲退扩视野步启动/等待异常：%s；保持停车(第%d次)。' % (ee, retries), flush=True)
                        time.sleep(.8); continue
                    if end is None:
                        print('[RETRY] 盲退扩视野步未执行(%r)；稍后重试。' % (reject,), flush=True)
                        time.sleep(.8); continue
                    round_id += 1
                    travel += float(end.get('path_distance_m', 0.0))
                    if travel > MAX_TRAVEL + .0001:
                        print('[STOP] 累计路径超过%.0fcm，停车。' % (MAX_TRAVEL*100), flush=True); return 1
                    reason = end.get('reason') or ''
                    hard = (not end.get('settled')) or end.get('cancelled') or end.get('stop_return') != 0
                    fatal = hard or any(m in reason for m in ('state fault', 'nonfinite', 'drift while zero velocity',
                                                              'turn command', 'SetVelocity rejected',
                                                              'locomotion mode changed', 'another motion library controller'))
                    if fatal:
                        print('[STOP] 盲退扩视野步底盘停止：%s（详见 base.log）。' % reason, flush=True); return 1
                    time.sleep(.3); continue
                if seek_steps >= SEEK_MAX_STEPS:
                    print('[STOP] 连续%d步盲移仍未找回按钮，请人工把按键移回画面中央/调整站位与角度后再 RUN。'
                          % SEEK_MAX_STEPS, flush=True); return 1
                if measure_fail >= NEVER_SEEN_STOP:
                    if last_good is None:
                        print('[STOP] 本次运行从未识别到按钮（连续%d次）。请先把按键移入画面中央（人工调整站位/朝向）后再 RUN。'
                              % measure_fail, flush=True)
                    else:
                        print('[STOP] 按钮持续丢失且盲移不可用（可能反光/过曝/角度），请人工检查光照与角度后再 RUN。',
                              flush=True)
                    return 1
                print('[RETRY] 墙面测量暂不可用：%s；保持停车重试(第%d次)。' % (e, measure_fail), flush=True)
                time.sleep(1.5); continue
            bad, why = scene_implausible(scene, last_good)
            if bad:
                sanity_ignores += 1
                tt = scene.get('target_torso_m') or [0.0, 0.0, 0.0]
                print('[SANITY] 忽略异常测量(%s)：前方%.1fcm 横向%.1fcm 高%.1fcm 粗=%s；保持停车重测（第%d/%d次）。'
                      % (why, tt[0]*100, tt[1]*100, tt[2]*100,
                         bool(scene.get('coarse_depth_only')) or scene.get('normal_torso') is None,
                         sanity_ignores, SANITY_MISS_MAX), flush=True)
                if sanity_ignores >= SANITY_MISS_MAX:
                    print('[STOP] 连续%d帧目标测量在近站处异常跳变，保持停车；请人工检查后再 RUN。' % sanity_ignores, flush=True)
                    return 1
                time.sleep(.5); continue
            sanity_ignores = 0
            seek_steps = 0; measure_fail = 0; blind_backoffs = 0
            last_good = dict(scene=scene, pixel=scene.get('target_pixel'),
                             wh=scene.get('frame_wh'), t=time.monotonic())
            try:
                state = arm_state()
            except Exception as e:
                retries += 1
                if retries > 30:
                    print('[STOP] 手臂状态连续读取失败：%s' % e, flush=True); return 1
                print('[RETRY] 手臂状态读取失败：%s；保持停车重试(第%d次)。' % (e, retries), flush=True)
                time.sleep(1.0); continue
            R.atomic(folder / ('scene_%d.json' % round_id), dict(state=state, scene=scene))
            t = scene['target_torso_m']; coarse = bool(scene.get('coarse_depth_only'))
            if scene.get('depth_free'):
                nodepth_steps += 1
                print('[DEPTH_FREE] 无有效深度，按红十字二维坐标继续往前走（已连续%d步）；一看到真实深度就切回正常精控。' % nodepth_steps, flush=True)
            else:
                nodepth_steps = 0
                reacquire = 0   # r3s: real depth is back -> replenish the retreat budget
            print('[TARGET] 前方%.1fcm 横向%.1fcm 朝向%.1f度 粗=%s'
                  % (t[0]*100, t[1]*100, math.degrees(math.atan2(t[1], t[0])), coarse), flush=True)
            # retest04b: only prepare the arm at a plausible near standoff with a real
            # plane normal; reuse the previous failure reason for an identical pose so a
            # silent re-measure does not burn another 5-14s on the same deterministic plan.
            plan = None; plan_err = ''
            if not scene.get('depth_free') and in_plan_zone(scene):
                key = pose_key(scene)
                if key == plan_fail_key:
                    plan_err = plan_fail_err or '同一站位上次规划失败'
                else:
                    plan = try_plan(state, c, scene)
                    if plan is None:
                        plan_err = _last_plan_err or '路径未通过'
                        plan_fail_key = key; plan_fail_err = plan_err
                    else:
                        plan_fail_key = None; plan_fail_err = ''
            if plan is not None:
                R.atomic(folder / 'arm_plan.json', plan)
                print('[ARM_READY] 当前实测完整手臂路径通过（r3s：无深度往前走、走过头/丢方块自动后退拉回视野；红十字均值直接伸手；深按约8mm，顶部再上下左右各压一下更用力；手臂瞄准左移%.1fcm、上移%.1fcm）；先等腿部静止，再交给手臂。r3z03：前伸更快，对准后自动按下（无需PRESS；r收回/Ctrl+C取消）。' % (AIM_LEFT_M*100, RAISE_Z_M*100), flush=True)
                legs_settled()
                R.conflicts()
                return arm_handoff_deep(folder / 'arm_plan.json', folder)
            tx = float(t[0]); ty = float(t[1])
            if tx < .12:
                print('[STOP] 距离过近(tx=%.1fcm)，不再前进；请现场处理或重选目标。' % (tx*100), flush=True)
                return 1
            # r3z: FAR -> one big planned walk straight toward AIM_X (same controller,
            # larger envelope) so a remote approach doesn't lurch through many .22m steps;
            # NEAR -> the proven small default steps that centre onto AIM_X.
            dx_raw = tx - AIM_X
            planned_step = (tx > FAR_THRESH and dx_raw > NEAR_STEP)
            if planned_step:
                dx = min(FAR_STEP_MAX, dx_raw)
            else:
                dx = min(NEAR_STEP, max(-BACK_STEP, dx_raw))
            in_x = X_BAND_LO <= tx <= X_BAND_HI
            in_y = TY_BAND_LO <= ty <= TY_BAND_HI
            hold_pose = in_x and in_y and not planned_step and not plan_err
            # retest04b: the failed plan itself says which way to move the stance:
            # hover-clearance <2.5cm -> too close, back off; IK/joint-range -> too far,
            # step closer (at least one useful stride, never a 1cm twitch).
            if plan_err and not planned_step and tx < .60:
                if '不足2.5厘米' in plan_err:
                    dx = -BACK_STEP
                elif any(k in plan_err for k in ('不可达', '逆解变化过大', '关节范围')):
                    if dx_raw > 0:
                        dx = max(STANCE_STEP, min(.15, dx_raw))
                    elif in_x:
                        dx = 0.0
            dy = max(-MAX_DY, min(MAX_DY, LATERAL_GAIN * (ty - TY_AIM)))
            if hold_pose:
                dx = 0.0; dy = 0.0
            # G1 barely initiates a stride for sideways-heavy velocity; keep each
            # step forward-dominant (lateral <= ~0.4*forward) or it stalls in place.
            if dx > 0:
                lim = max(.02, .4 * dx)
                dy = max(-lim, min(lim, dy))
            # Keep the final step inside the base envelope. NEAR_STEP (.29) plus a lateral
            # dy could otherwise exceed the .29 default-mode cap; scale both down together.
            h = math.hypot(dx, dy)
            step_lim = FAR_STEP_MAX if planned_step else .29
            if h > step_lim:
                s = step_lim / h; dx *= s; dy *= s
            if math.hypot(dx, dy) < .02:
                blocked += 1
                # r3p: at standoff but the arm path can't be planned (too close / coarse).
                # Instead of spinning forever on [ALIGN], step BACK a little -- while the
                # button is still detected here, so the base is allowed to move -- and
                # re-measure; one ~3cm back-off usually restores a feasible plan.
                # r3v: only back off when genuinely TOO CLOSE (tx<0.47 -> IK-jump zone). At the
                # feasible standoff (>=0.47m) backing away makes the arm LESS reachable and, as seen
                # in r3u, the 3cm retreat tripped 'drift while zero velocity' -> [STOP] self-exit.
                # Instead just re-measure fast and let a real-normal frame plan the arm.
                if (blocked >= 2 or (blocked >= 1 and plan_err)) and backoffs < BACKOFF_MAX:
                    backoffs += 1
                    near = (('不足2.5厘米' in plan_err)
                            or (not any(k in plan_err for k in ('不可达', '逆解变化过大', '关节范围'))
                                and tx < AIM_X))
                    bx = -BACKOFF_STEP if near else STANCE_STEP
                    by = (max(-BACKOFF_LAT, min(BACKOFF_LAT, LATERAL_GAIN * (ty - TY_AIM))) if near
                          else max(-STANCE_LAT, min(STANCE_LAT, LATERAL_GAIN * (ty - TY_AIM))))
                    print('[STANCE] 手臂路径不可规划(%s)，自动%s%.1fcm（横移%.1fcm）改变站位后重测重规划（第%d次）。'
                          % ((plan_err or '无判据')[:30], '后退' if near else '前移', abs(bx)*100, by*100, backoffs), flush=True)
                    try:
                        code, end, reject = base_forward(bx, by, folder, round_id)
                    except Exception as e:
                        if '其他动作/导航程序' in str(e):
                            print('[STOP] 有其他动作程序占用运控：%s' % e, flush=True); return 1
                        retries += 1
                        print('[RETRY] 站姿调整步启动/等待异常：%s；保持停车，稍后重试(第%d次)。' % (e, retries), flush=True)
                        time.sleep(1.0); continue
                    if end is None:
                        if isinstance(reject, dict) and R.retryable_precheck(code, reject, False):
                            reasons = ','.join(reject.get('reasons', []))
                            print('[RETRY] 站姿调整步预检暂未通过(%s)，保持停车，稍后重试(第%d次)。' % (reasons, retries), flush=True)
                            time.sleep(1.0); continue
                        print('[STOP] 站姿调整步未执行且不可重试：%r（详见 base.log）。' % (reject,), flush=True); return 1
                    round_id += 1
                    travel += float(end.get('path_distance_m', 0.0))
                    if travel > MAX_TRAVEL + .0001:
                        print('[STOP] 累计路径超过%.0fcm，停车。' % (MAX_TRAVEL*100), flush=True); return 1
                    reason = end.get('reason') or ''
                    hard = (not end.get('settled')) or end.get('cancelled') or end.get('stop_return') != 0
                    fatal = hard or any(m in reason for m in ('state fault', 'nonfinite', 'drift while zero velocity',
                                                              'turn command', 'SetVelocity rejected',
                                                              'locomotion mode changed', 'another motion library controller'))
                    if fatal:
                        print('[STOP] 站姿调整步底盘停止：%s（详见 base.log）。' % reason, flush=True); return 1
                    time.sleep(.3); continue
                if blocked >= ALIGN_BLOCKED_STOP:
                    print('[STOP] 已在目标站位但手臂路径始终不可规划（已主动后退%d次仍无解）。请人工微调站位/朝向或检查光照后再 RUN。' % backoffs, flush=True)
                    return 1
                print('[ALIGN] 已到目标站位，等待可规划(真实墙面法向)深度再判定手臂路径（前方%.1fcm 横向%.1fcm 粗=%s，第%d次）。' % (tx*100, ty*100, coarse, blocked), flush=True)
                time.sleep(.6); continue
            blocked = 0
            if planned_step:
                print('[FORWARD-FAR] 连续前进%.1fcm 横移%.1fcm（一次走到约%.0fcm站位，planned）' % (dx*100, dy*100, AIM_X*100), flush=True)
            else:
                print('[FORWARD] 前进%.1fcm 横移%.1fcm（朝按钮）' % (dx*100, dy*100), flush=True)
            try:
                code, end, reject = base_forward(dx, dy, folder, round_id, planned=planned_step)
            except Exception as e:
                if '其他动作/导航程序' in str(e):
                    print('[STOP] 有其他动作程序占用运控：%s' % e, flush=True); return 1
                retries += 1
                print('[RETRY] 底盘启动/等待异常：%s；保持停车，稍后重试(第%d次)。' % (e, retries), flush=True)
                time.sleep(1.5); continue
            if end is None and isinstance(reject, dict) and R.retryable_precheck(code, reject, False):
                retries += 1
                reasons = ','.join(reject.get('reasons', []))
                print('[RETRY] 底盘预检暂未通过(%s)，保持停车，等视觉恢复后重试(第%d次)。' % (reasons, retries), flush=True)
                time.sleep(1.0); continue
            if end is None:
                print('[STOP] 底盘未执行且不可重试：%r' % (reject,), flush=True); return 1
            attempts += 1; round_id += 1
            travel += float(end.get('path_distance_m', 0.0))
            if travel > MAX_TRAVEL + .0001:
                print('[STOP] 累计路径超过%.0fcm，停车。' % (MAX_TRAVEL*100), flush=True); return 1
            reason = end.get('reason') or ''
            hard_fault = (not end.get('settled')) or end.get('cancelled') or end.get('stop_return') != 0
            fatal_markers = ('state fault', 'nonfinite', 'drift while zero velocity',
                             'turn command', 'SetVelocity rejected',
                             'locomotion mode changed', 'another motion library controller')
            fatal = hard_fault or any(m in reason for m in fatal_markers)
            if fatal:
                print('[STOP] 底盘停止：%s（详见 base.log），不继续。' % reason, flush=True); return 1
            if reason:
                print('[CONTINUE] 本步未完全达标但可继续：%s' % reason, flush=True)
            net = float(end.get('actual_distance_m', 0.0))
            print('[BASE_END] 本段位移%.1fcm 累计路径%.1fcm' % (net*100, travel*100), flush=True)
            if last_net is not None and net < .01 and math.hypot(dx, dy) > .04:
                stalls += 1
                if stalls >= 3:
                    print('[STOP] 连续多段几乎无位移（可能被阻挡或底盘未执行速度），停止。', flush=True); return 1
            else:
                stalls = 0
            last_net = net
            time.sleep(.1)   # r3z: base_adjust_soft already settles before BASE_END; .2->.1 trims the visible pause between steps
        print('[STOP] 达到最大运动尝试次数(%d)仍未到位。' % MAX_ATTEMPTS, flush=True); return 1
    finally:
        watch.close(); lock.close()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('\n[CANCEL] 已请求停止。'); sys.exit(130)
    except Exception as e:
        print('[STOP]', str(e)); sys.exit(1)
