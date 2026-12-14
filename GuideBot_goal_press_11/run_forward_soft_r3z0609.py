# retest0609 (NEW file; retest0605/0604/... and ALL older files untouched, byte-identical
# except ONE recovery-branch change): when the button has never been seen / history is
# stale at the elevator stop, creep FORWARD to bring the elevator panel/buttons into
# view instead of blindly backing away. Forward creep is capped at BLIND_FORWARD_MAX_M
# (.60m) and then stops for manual reposition; it never reverses. All approach/press/
# vision/base/guard logic and constants are otherwise identical to retest0605.
# retest0605 (new file; retest0604/0603 and ALL older files untouched): two changes on top
# of retest0604:
#  1) New arm_residual3/target_press_quick_deep9_retest05.cpp (+ build script/binary):
#     relaxes ONLY the C++ runtime pre-press hand-wall guard .015 -> .010 m (1.5cm -> 1.0cm,
#     message updated) after the 21:49 field run 20261214_214954_185028 stopped during
#     TARGET_HOVER with measured box gap 14.95mm vs planned 15.23mm (guard threshold 15mm)
#     while the real contact-support gap was still ~52.6mm. --verify-plan floor .025 -> .010
#     to match. Press/sweep/IK limits/contact guards/speeds are unchanged from deep8r2.
#  2) AIM_LEFT_M .040 -> .037: shift the arm alignment aim 0.3cm further robot-RIGHT (-y).
#  3) RAISE_Z_M .005 -> .002: lower the arm alignment aim 0.3cm further DOWN (-z).
# Downward sweep is already included in wiggle9 (3 rounds x up/down/right/left with inward
# presses at each offset and at the deepest centre), so the sweep itself is unchanged.
# Everything else (wiggle9 press plan +2mm/shoulder -1.85, vision lock04, base soft4,
# approach constants, auto-PRESS) is byte-identical to retest0604.
#
# retest0604 (new file; retest0603 and ALL older files untouched): fixes the 21:09 field
# run where retest0603 aligned accurately and executed the full press + 3-round sweep but
# the button did not light (arm.log: 接触信号=0, surface_limit=0, max raw torque delta only
# ~2.4Nm, modeled endpoint -29.2mm). Offline replay of that exact scene showed the shoulder
# pitch was pinned at the planner's old -1.60 rad bound, so simply asking for +2mm reached
# the same -29.2mm plan. Changes vs retest0603 (driver approach/vision/base/constants are
# byte-identical):
#  1) NEW press_contact_planner_wiggle9.py: press +2mm (DEEP_TARGET -.0293->-.0313,
#     DEEP_ACCEPT -.0270->-.0290, DEEP_FLOOR -.0298->-.0318, guard mesh_min_gap -.033) and
#     IK shoulder-pitch planning bound -1.60 -> -1.85 rad (hardware limit -3.0892).
#     Offline replay of scene_7 (21:09 run): old -29.22mm / contact point 48mm below aim;
#     new -31.43mm / contact point 4mm from aim, sweep still 3 rounds 4-way (amp 8mm).
#  2) NEW arm_residual3/target_press_quick_deep8_retest04.cpp (+ build script/binary):
#     press workspace q5 bound -1.60 -> -1.85, SURFACE_LIMIT/COMMAND_LIMIT -31 -> -33mm,
#     --verify-contact-plan floors min>=-.03199 / endpoint<=-.02899; guards/speeds unchanged.
#  3) arm_handoff_deep launches the new deep8 binary; all press/auto-PRESS logic unchanged.
#
# retest0603 (new file; retest0602 and ALL older files untouched): fixes the field
# complaint that the final near-standoff steps keep micro-adjusting forward/back
# ('想一步到位'). Offline replay of run 20261214_202152_555598 showed the arm plan
# only succeeds in a ~1cm x-window at the current standoff height: too close ->
# hover transit hand-wall clearance <2.5cm; too far (x>=.492) -> IK unreachable/jump
# before reaching the -27mm deep-press threshold. The base then corrects with 2.5-3cm
# commands that G1 executes as noisy 3-9cm strides, so it repeatedly jumps across the
# window. Changes:
#  1) planner hover transit clearance relaxed 2.5cm -> 1.5cm (NEW hover_search_r3b.py
#     + NEW press_contact_planner_wiggle8.py; matches the C++ deep7_retest04 runtime
#     pre-press guard .015 outside the contact zone). Press depth -29.3mm, sweep,
#     guards, IK and floors are UNCHANGED. In offline replay this makes previously
#     failed too-close scenes x=.473/.477 plan successfully (min path gap .0185/.0225).
#  2) AIM_X .485 -> .480 (centre of relaxed feasible window ~.472-.488).
#  3) near-standoff corrections are finer: too-close back-off clamped to 1.2-2.5cm
#     (was fixed 3cm), too-far/IK forward nudge clamped to 1.2-2.0cm (was >=2.5cm up
#     to 15cm), ordinary forward commands inside tx<=.56 capped at 2cm, backward
#     lateral bounded, and the blocked/ALIGN threshold lowered .02 -> .01 so a
#     1.2cm fine command actually executes instead of becoming a 2.5-3cm STANCE step.
# Vision lock04 / base soft4 / arm deep7_retest04 / auto-press / skew / sanity /
# recovery are unchanged from 0602.
#
# retest0602 (new file; retest06 / retest04b05 / retest04b04 / lock04 and ALL older
# files untouched): user ran retest06 twice successfully at 19:55 (runs
# 20261214_195518_764716 4 steps, 20261214_195753_613949 3 steps) and asked to LEARN
# those two successes too. Learned module updated in a NEW file
# learned_approach_r3z0608retest0602.py: 58 successful standoffs (+ the two new raw
# poses .4826/-.0935/.3897 and .4928/-.0907/.3900), their approach trajectories
# (planned far step landed x=.612-.683, near steps -> .570/.528 -> .527 -> .483/.493),
# and their arm plan clearance (.0280m / .0393m). Changes vs 06 (driver + learned
# module only; vision lock04 / base soft4 / arm wiggle7+deep7_retest04 / FOV guard /
# recovery / sanity / auto-press unchanged):
#  1) SKEW_TURN_TRIG .24 -> .27 rad (~15.5deg): both new successful runs walked at
#     mid-approach skew .229-.248 rad (13.1-14.2deg) WITHOUT turning and still
#     reached a successful arm plan; projection FOV guard still blocks unsafe turns,
#     lost-button branch stays .30;
#  2) TY_BAND_LO -.095 -> -.130: includes both new successes (y -.091/-.094) and the
#     learned success at -.1254;
#  3) learned summary now reports 58 successes (startup [LEARN] prints it); target
#     x/y and plan zone unchanged (.485 / -.060 / .440-.512m / -.135..+.025).
#
# retest06 (new file; retest04b05 / retest04b04 / lock04 and ALL earlier files untouched):
# user now starts ~1m directly facing the button and asked to LEARN the successful
# trajectories/standoff positions from past logs. Read-only extraction of 56 successful
# arm_plan standoffs + 51 approach sequences starting 0.85-1.45m frontal is baked into
# learned_approach_r3z0608retest06.py (new file). Changes vs 04b05 (driver constants
# + far-step staging ONLY; vision lock04 / base soft4 / arm wiggle7+deep7_retest04 /
# skills, FOV guard, skew thresholds, recovery, sanity, auto-press all unchanged):
#  1) AIM_X .475 -> .485 and hold band x .471-.503, ty -.095..-.015: old .475 sat at
#     the too-close edge (hover<2.5cm at .469-.478); learned successes have x median
#     .485 (z-cluster n=50, IQR .477-.496) and recent y median -.060;
#  2) TY_AIM -.065 -> -.060 and plan zone widened to x .440-.512 / y -.135..+.025,
#     covering 54/56 learned successful standoffs (old zone covered 34/56), so an
#     already-successful pose is planned immediately instead of micro-corrected;
#  3) far planned step now follows the learned intermediate landing: from ~1m it
#     stops at FAR_LAND_X=.550m (learned first/second landing median ~.55-.57), then
#     near steps finish to AIM_X; from 1.2-1.4m the .60m cap lands ~.65-.78 as in
#     the successful logs. Avoids one giant .51m lunge overshooting into the
#     too-close zone (~.47) that triggered the old close<->far oscillation;
#  4) startup prints the learned reference summary ([LEARN]).
#
# retest04b05 (new file; retest04b04 and all earlier files untouched): fixes the
# 04b04 field complaint 'forced squaring is too rigid -> very slow and pushes the
# button out of the centre of view, target is often lost'. Run 18:51 (04b04): the
# 3.4deg trigger fired on every small yaw drift from blind-back steps (~2-3.5deg each)
# so [TURN] and blind-back alternated for 14 steps; and a 3.5deg turn at x=.445m
# shifted the target pixel from u=574 to ~628 (out of frame), after which the button
# was lost. Baseline r3z walked fine with 11-14deg skew without any turns. Changes
# (driver only; lock04 vision / base_adjust_soft4 / arm press / stance / speeds /
# bands / sanity / auto-press unchanged):
#  1) SKEW_TURN_TRIG .06 -> .24 rad (~13.8deg): small/medium skew is deliberately
#     tolerated (like the proven baseline); only genuinely very skewed bodies turn;
#  2) separate SKEW_TURN_TRIG_LOST .30 rad (~17.2deg) for the lost-button branch so
#     normal yaw drift of blind recovery steps never triggers a turn/turn oscillation;
#     a genuinely huge skew (>17deg) still squares up first, even with no button;
#  3) FOV guard now PROJECTS the post-turn target position with the calibrated
#     T_camera_from_torso + intrinsics and requires it to stay in the CENTRAL image
#     region (|u-320|<=170px, |v-240|<=160px). If a turn would move the button off
#     centre/out of view it is skipped and the driver centres/approaches first;
#  4) no turning in the near/plan zone: require tx >= SKEW_TURN_MIN_X (.50m);
#  5) SKEW_TURN_MAX .15 -> .17 rad (still inside goal_policy .1745) so one call
#     fixes a genuinely large skew, re-measuring after each turn.
# retest04b04 (new file; retest04b03 and all earlier files untouched): square the body
# to the wall FIRST, including when the button is not detected and before any blind
# retreat, and at far range/coarse scenes. Field runs 18:41 & 18:45 (04b03): (1) on
# start with the button out of frame the driver blind-retreated -5cm first; only after
# re-acquiring a scene did it turn; (2) at x=1.2m / coarse scenes normal_torso was None
# so skew was unknown -> it translated while 10-15deg skewed; (3) near-button normal was
# biased at oblique angles (down-sampled z-slice) and turn cap .08 rad only fixed ~2-5deg
# per call, interleaved with translation/retreat. Fixes: import lock04, which provides a
# well-conditioned wide-frame wall normal ('skew_rad' on every scene) plus
# wall_normal_now(calibration) that measures skew from a fresh depth freeze even with no
# button; whenever |skew| > SKEW_TURN_TRIG (~3.4deg) the driver turns in place first
# (cap .15 rad/call, re-measure each call, FOV guard using fresh last_good), both in the
# normal scene loop and in the observation-failure branch BEFORE HOLD/SEEK/REACQUIRE/
# blind-backoff; only once squared does it proceed with approach/retreat. Arm planning,
# press, stance, speeds, bands, sanity and recovery budgets unchanged from 04b03.
# retest04b03 (new file; retest04b02 / retest04b / all other files untouched):
# fixes the retest04b field behavior 'walks too much / never stops adjusting and the view
# is clearly skewed'. Measured on run 20261214_180743: every base step has yaw_rad=0 but
# each stride drifts yaw -0.03..-0.09 rad; together with an oblique start left over from
# earlier blind retreats the wall normal in torso frame is 11..14 deg off -x. Because the
# camera is body-fixed the view looks skewed; and every yaw drift rotates the stationary
# button in the torso frame by ~x*dyaw (3-5 cm/step), so the tight +-1cm acceptance bands
# keep seeing a 'new' x/y error and issue another corrective step (back/forth .035, .025,
# -.030 m). Fix (driver only, same frozen/base controller):
#  1) vision lock03 lets the real RANSAC normal appear from ~1m instead of .67m;
#  2) when the measured wall normal shows skew > SKEW_TURN_TRIG, straighten with a
#     bounded base_adjust_soft4 navigation_goal pure turn (yaw_rad up to .08 rad, the
#     existing goal_policy envelope, heading-first AxisMove/TURN_BRAKE); only when the
#     code reaches the arm handoff/press does it proceed, so pressing geometry is square;
#  3) widen the hold bands to X .457-.492 / TY -.090..-.040 (bigger than one 2.5-3cm
#     stride) and lower the off-axis diagonal threshold to .08 so the base re-centres
#     in one diagonal planned step instead of chasing 2cm twitches.
# retest04b02 (new file; retest04b / nodepth4_lock / all other files untouched):
# retest04b + the nodepth4_lock02 vision module + two approach fixes for the field run
# 20261214_180328 where the button was detected accurately yet the robot never moved forward:
# (1) the vision module now keeps a valid measured button-center depth (the old 2cm
#     consistency gate discarded it and printed "无深度"), accepts off-axis detections in
#     the coarse 2D+depth scene, and falls back to that coarse scene when the wall-plane
#     fit fails near the button instead of raising;
# (2) this driver treats 平面/拟合 errors as positional loss and, when the button is far
#     off-axis (|ty-TY_AIM| > OFF_AXIS_TRIG), plans a diagonal step straight to the true
#     standoff (AIM_X, TY_AIM) instead of saturating forward to AIM_X first and then
#     issuing pure-lateral steps that G1 barely executes. Centred-button behaviour is
#     unchanged (OFF_AXIS_TRIG never fires inside the normal approach band).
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
import numpy as np
from pathlib import Path
from datetime import datetime
sys.path.insert(0, '/home/lxy/GuideBot_goal_press_11')
import run_residual3 as R          # establishes correct module paths / helpers
import approach_scene_avg_nodepth4_lock04 as _vision   # retest04b05: same lock04 vision as 04b04 (untouched)
import learned_approach_r3z0608retest0602 as _learned   # retest0602: 58 successful standoffs (incl 19:55 two new) + trajectories (new file)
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
from press_contact_planner_wiggle9 import prepare   # retest0605: same wiggle9 press+2mm/-1.85 planning as 0604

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
AIM_X = .480     # retest0603: centre of relaxed feasible window (~.472-.488 with 1.5cm hover); was learned .485
X_BAND_LO = _learned.X_BAND_LO   # retest06: learned success window .471-.497 (was .457-.492)
X_BAND_HI = _learned.X_BAND_HI
TY_AIM = _learned.TARGET_Y       # retest06: learned recent median y -.060 (was -.065)
TY_BAND_LO = _learned.Y_BAND_LO  # retest06: -.095..-.030 covers learned success IQR
TY_BAND_HI = _learned.Y_BAND_HI
PLAN_MIN_X = _learned.PLAN_MIN_X  # retest06: learned plan zone .440-.512 / -.135..+.025 (54/56 successes)
PLAN_MAX_X = _learned.PLAN_MAX_X
PLAN_MIN_Y = _learned.PLAN_MIN_Y
PLAN_MAX_Y = _learned.PLAN_MAX_Y
FAR_LAND_X = _learned.FAR_LAND_X  # retest06: learned first far landing ~.550m from ~1m starts
BACK_STEP = .03   # max backward correction (m) if an overshoot lands inside the too-close zone
# retest0603: fine near-standoff corrections instead of 2.5-3cm nudges that ping-pong across
# the narrow arm-feasible window (G1 executes small commands as noisy 3-9cm strides).
FINE_MIN_STEP = .012   # smallest fine correction command (m)
FINE_FWD_MAX = .020    # cap forward correction when the plan says too far / IK unreachable
FINE_BACK_MAX = .025   # cap backward correction when the plan says too close
FINE_ZONE_HI = .56     # cap ordinary near-approach forward commands only inside this x
FINE_BLOCK_MIN = .010  # <= this hypot is treated as [ALIGN]/[STANCE] instead of a step (was .02)
# r3z: two-phase approach. Default-mode steps are hard-capped at 0.30m by
# base_policy::validate, so the old .22 forward cap wasted ~27% of each stride and
# paid a fixed settle per step -> a far approach lurched through many small steps.
# FAR: while the button is still far, walk straight to the standoff in ONE
# planned_translation step (same controller/guards, just a larger envelope).
# NEAR: the proven small default steps that centre onto AIM_X.
FAR_THRESH = .85    # tx above this (m) -> use one big planned walk toward AIM_X
FAR_STEP_MAX = .60  # cap a single planned far-walk (m); planned_translation allows <=.90
NEAR_STEP = .29     # near default-mode per-step cap (m); base hard limit is .30
OFF_AXIS_TRIG = .08  # retest04b03: was .15; after straightening the off-axis error is ~6-15cm
SKEW_TURN_TRIG = _learned.SKEW_TOLERATED_RAD  # retest0602: .27 (~15.5deg) learned from 19:55 successes walking at 13-14.2deg
SKEW_TURN_TRIG_LOST = .30  # retest04b05: lost-button branch needs >~17.2deg so blind-back yaw drift never triggers turns
SKEW_TURN_MAX = .17     # per-turn yaw command cap (rad); goal_policy hard limit is .1745 (~10deg)
SKEW_TURN_MIN_X = .50   # retest04b05: only turn while button >= .50m away (never in near/plan zone)
SKEW_FOV_HALF_W = 170.0 # retest04b05: post-turn button must project within +-170px of image centre-x
SKEW_FOV_HALF_H = 160.0 # retest04b05: and within +-160px of image centre-y
SKEW_FOV_OK = .42       # fallback angular limit if the camera transform is unavailable
MAX_DY = .08      # per-step lateral correction cap (m); r3e raised .06->.08 to centre
                  # a side offset before close range (still hypot(dx,dy) < 0.30)
LATERAL_GAIN = .7 # fraction of measured lateral error to close per step
AIM_LEFT_M = .037 # r3z0608retest0605: .040->.037 = aim 0.3cm further RIGHT (-y); shift the ARM plan this many metres toward robot-left (+y).
                  # Was .02; add 1.5cm more left so the hand lands on the button (it was
                  # still landing right of it). Affects only the arm press target (HANDOFF),
                  # NOT the base centering, which still tracks the real button.
                  # Robot-left = image-left = +y (verified).
RAISE_Z_M = .002  # r3z0608retest0605: .005->.002 = aim 0.3cm further DOWN (-z); aim the ARM press target up in torso +z.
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
BLIND_BACKOFF_AFTER = 4   # r3u: after this many consecutive no-history misses, recover blindly
BLIND_BACKOFF_MAX = 10**9  # r3z0603: unlimited (was 6); blind recovery may continue until re-detected
BLIND_FORWARD_MAX_M = .60  # retest0609: blind FORWARD creep cap when the button was never seen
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


def wall_skew_rad(scene):
    """retest04b03: yaw error (rad) between robot torso +x and the wall normal.
    normal_torso points from the wall toward the robot (about -x when square).
    For n=[-cos,-sin] and positive turn +d (robot CCW/left): n'_y = n_y - d*n_x,
    so zeroing n_y needs d = atan2(-n_y, -n_x). Returns None when no real plane."""
    if scene.get('coarse_depth_only'):
        return None
    n = scene.get('normal_torso')
    if not n or len(n) < 2:
        return None
    nx, ny = float(n[0]), float(n[1])
    if not (math.isfinite(nx) and math.isfinite(ny)) or nx >= -.5:
        return None
    return math.atan2(-ny, -nx)


_SKEW_CACHE = {'t': None, 'rad': None}
def _skew_from_depth_now(calibration, max_age=1.0):
    """retest04b04: wall skew from a fresh wide-frame depth fit (works without a button
    detection). Short cache avoids freezing every fast retry; callers invalidate after
    any base motion."""
    now = time.monotonic()
    if (_SKEW_CACHE['t'] is not None and now - _SKEW_CACHE['t'] <= max_age
            and _SKEW_CACHE['rad'] is not None):
        return _SKEW_CACHE['rad']
    try:
        info = _vision.wall_normal_now(calibration)
        rad = float(info['skew_rad'])
        if not math.isfinite(rad):
            raise ValueError('非有限偏斜')
        _SKEW_CACHE.update(t=now, rad=rad)
        print('[SKEW] 宽视野深度测得墙面偏斜%.1f度（内点%d 残差%.1fmm）。'
              % (math.degrees(rad), info.get('skew_plane_support', 0),
                 info.get('skew_plane_p90_m', 0.0)*1000), flush=True)
        return rad
    except Exception as e:
        print('[SKEW] 宽视野深度测墙面法向失败：%s' % e, flush=True)
        return None


def _invalidate_skew_cache():
    _SKEW_CACHE.update(t=None, rad=None)


def _turn_fov_ok(calibration, tinfo, turn):
    """retest04b05: tinfo is a dict with target_torso_m (current scene or fresh
    last_good scene). Project the post-turn target with the calibrated camera
    transform and require it to stay in the CENTRAL image region so a squaring turn
    never pushes the button toward/out of the frame edge. Falls back to the old
    angular check if the transform is unavailable."""
    if not tinfo:
        return True
    t = tinfo.get('target_torso_m')
    if not t or len(t) < 2:
        return True
    tx0 = float(t[0]); ty0 = float(t[1])
    if not (math.isfinite(tx0) and math.isfinite(ty0)):
        return True
    if tx0 < SKEW_TURN_MIN_X:
        return False
    cc, ss = math.cos(turn), math.sin(turn)
    nx = cc * tx0 + ss * ty0
    ny = -ss * tx0 + cc * ty0
    try:
        cam = calibration['camera']
        T = np.asarray(calibration['T_camera_from_torso'], float)
        if T.shape != (4, 4) or not np.isfinite(T).all():
            raise ValueError('bad transform')
        tz = float(t[2]) if len(t) > 2 else 0.0
        p_cam = T @ np.array([nx, ny, tz, 1.0])
        X, Y, Z = float(p_cam[0]), float(p_cam[1]), float(p_cam[2])
        if not (math.isfinite(X) and math.isfinite(Y) and math.isfinite(Z)) or Z < .05:
            return False
        u = cam['fx'] * X / Z + cam['cx']
        v = cam['fy'] * Y / Z + cam['cy']
        W = float(cam.get('width', 640)); H = float(cam.get('height', 480))
        if abs(u - W / 2.0) > SKEW_FOV_HALF_W or abs(v - H / 2.0) > SKEW_FOV_HALF_H:
            return False
        return nx >= .05
    except Exception:
        pred_ang = math.atan2(abs(ny), max(.05, nx))
        return pred_ang <= SKEW_FOV_OK


def _rotate_last_good(last_good, turn):
    """retest04b04: after an in-place body CCW rotation +turn, fixed-world target
    coordinates in the new torso frame rotate by R(-turn). Keep last_good consistent
    so a subsequent lost-button recovery does not steer by the stale pre-turn bearing."""
    if not last_good:
        return
    sc = last_good.get('scene')
    if not sc:
        return
    t = sc.get('target_torso_m')
    if not t or len(t) < 3:
        return
    x, y = float(t[0]), float(t[1])
    if not (math.isfinite(x) and math.isfinite(y)):
        return
    c, s = math.cos(turn), math.sin(turn)
    ns = dict(sc)
    ns['target_torso_m'] = [c * x + s * y, -s * x + c * y, t[2]]
    ns.pop('skew_rad', None); ns.pop('skew_normal_torso', None)
    ng = dict(last_good)
    ng['scene'] = ns; ng['pixel'] = None
    last_good.clear(); last_good.update(ng)


def _scene_skew(calibration, scene, tinfo=None):
    """retest04b04: prefer the wide-frame skew_rad attached by lock04; fall back to the
    near plane normal; if neither exists (e.g. coarse frame with failed wide fit) try a
    fresh wide depth fit."""
    sk = scene.get('skew_rad')
    if sk is not None:
        try:
            sk = float(sk)
        except (TypeError, ValueError):
            sk = None
        if sk is not None and math.isfinite(sk):
            return sk
    sk = wall_skew_rad(scene)
    if sk is not None:
        return sk
    return _skew_from_depth_now(calibration)


def base_turn(turn, folder, round_id, vt=4.0):
    """retest04b03: bounded pure yaw via base_adjust_soft4 navigation_goal mode.
    goal_policy allows |yaw|<=.1745 rad and drags <=.10m drift; we cap one command at
    SKEW_TURN_MAX and let the driver re-measure after every turn."""
    if not math.isfinite(turn) or abs(turn) < 1e-6 or abs(turn) > SKEW_TURN_MAX + 1e-6:
        raise ValueError('turn outside bound: %.3f rad' % turn)
    R.conflicts()
    R.wait_visual_ready(folder / 'vision.json', timeout=vt)
    R.atomic(folder / 'operator.json', dict(operator_run=True, confirmed_at=time.monotonic()))
    step_file = folder / ('step_%d.json' % round_id)
    R.atomic(step_file, dict(dx_m=0.0, dy_m=0.0, yaw_rad=float(turn),
                             speed_m_s=SPEED, continuous_approach=False,
                             planned_translation=False, navigation_goal=True,
                             arrival_radius_m=.05))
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
    _invalidate_skew_cache()
    return code, end, reject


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
    _invalidate_skew_cache()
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
    """r3z0608retest0605: launches the deep9 binary (pre-press guard 1.0cm, press workspace -1.85, surface limit -33mm, verify floors -.03199/-.02899) for the wiggle9 plan (press +2mm to -31.3mm + 3-round 4-way sweep) and auto-confirms PRESS.
    The binary prints '[PRESS_READY] ... 输入PRESS' once the hand reaches the aligned
    pre-press pose; this handoff auto-sends 'PRESS\\n' the moment that marker appears,
    so it presses right after alignment with NO human PRESS input. The operator RUN
    gate at start is still manual, and stdin is still passed through so 'r' (retract)
    / Ctrl+C (cancel) remain available. Guards, speeds and approach logic are unchanged
    from retest0604 (plus AIM_LEFT_M .040->.037 and RAISE_Z_M .005->.002 in this driver).
    New file; does not modify run_residual3 or old binaries."""
    exe = ROOT / 'arm_residual3/build/target_press_quick_deep9_retest05'
    master, slave = pty.openpty()
    child = subprocess.Popen([str(exe), str(plan_file)], stdin=slave, stdout=slave,
                             stderr=slave, start_new_session=True)
    os.close(slave)
    print('[ARM_HANDOFF_deep] r3z0608retest0605 自动按压(wiggle9按压+2mm至-31.3mm+肩俯仰-1.85+3轮上下左右扫+deep9触面限位-33mm+按压前守卫1.0cm+对准右移0.3cm下移0.3cm+r3g高力阈值)：本次RUN授权继续举手；到位对准后【自动按下去，无需输入PRESS】；r收回，Ctrl+C取消。', flush=True)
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
    print('对角小步逼近（前进+小幅横移对准按钮，偏斜时小角度原地摆正）；进入0.57米内交给右臂按压。日志：', folder, flush=True)
    print('确认脚下平整、周围1米内无人无障碍、机器人已站立；输入 RUN 开始，q 退出。r3z0608retest0605：在0604基础上把按压前贴墙守卫1.5cm放宽到1.0cm（修hover阶段误停），并把对准目标往右移0.3cm、往下移0.3cm（AIM_LEFT_M .040->.037，RAISE_Z_M .005->.002）；按压+2mm/肩俯仰-1.85/deep9触面限位-33mm/接近/视觉/底盘/速度全部同0604（x≈48.0cm带47.1~50.3cm/ty=-13.0~-1.5cm；对准后【自动按下，无需输入PRESS】（随时可 r 收回 / Ctrl+C 取消）。', flush=True)
    if input().strip() != 'RUN':
        return 0
    print('[LEARN] 成功轨迹参考：%s；目标x=%.1fcm y=%.1fcm；远段先落到x≈%.0fcm再小步进站；规划带x=%.1f~%.1fcm y=%.1f~%.1fcm；细步%.1f~%.1fcm(前进cap%.1f/后退cap%.1f)。'
          % (_learned.summary(), AIM_X*100, TY_AIM*100, FAR_LAND_X*100,
             PLAN_MIN_X*100, PLAN_MAX_X*100, PLAN_MIN_Y*100, PLAN_MAX_Y*100,
             FINE_MIN_STEP*100, FINE_FWD_MAX*100, FINE_FWD_MAX*100, FINE_BACK_MAX*100), flush=True)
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
                                              '深度不一致', '墙面', '超出', '平面', '拟合'])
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
                # retest04b04: button lost but the body can still see the wall in depth.
                # If the wall normal says we are skewed, SQUARE UP FIRST (before HOLD,
                # SEEK, REACQUIRE retreat or blind back-off).
                skew_now = _skew_from_depth_now(c)
                if skew_now is not None and abs(skew_now) > SKEW_TURN_TRIG_LOST:
                    tinfo = None
                    if last_good is not None and time.monotonic() - last_good['t'] <= SEEK_MAX_AGE:
                        tinfo = last_good.get('scene')
                    turn = max(-SKEW_TURN_MAX, min(SKEW_TURN_MAX, skew_now))
                    if _turn_fov_ok(c, tinfo, turn):
                        print('[TURN] 未识别到按钮但机身与墙面偏斜%.1f度，先原地回转%.1f度摆正机身，再做下一步（不先盲退）。'
                              % (math.degrees(skew_now), math.degrees(turn)), flush=True)
                        try:
                            code, end, reject = base_turn(turn, folder, round_id)
                        except Exception as ee:
                            if '其他动作/导航程序' in str(ee):
                                print('[STOP] 有其他动作程序占用运控：%s' % ee, flush=True); return 1
                            retries += 1
                            print('[RETRY] 盲态转向摆正步启动/等待异常：%s；保持停车，稍后重试(第%d次)。' % (ee, retries), flush=True)
                            time.sleep(1.0); continue
                        if end is None:
                            print('[STOP] 盲态转向摆正步未执行：%r（详见 base.log）。' % (reject,), flush=True); return 1
                        attempts += 1; round_id += 1
                        travel += float(end.get('path_distance_m', 0.0))
                        if travel > MAX_TRAVEL + .0001:
                            print('[STOP] 累计路径超过%.0fcm，停车。' % (MAX_TRAVEL*100), flush=True); return 1
                        reason = end.get('reason') or ''
                        hard = (not end.get('settled')) or end.get('cancelled') or end.get('stop_return') != 0
                        fatal = hard or any(m in reason for m in ('state fault', 'nonfinite', 'drift while zero velocity',
                                                                  'turn command', 'SetVelocity rejected',
                                                                  'locomotion mode changed', 'another motion library controller',
                                                                  'goal heading envelope', 'goal position envelope',
                                                                  'fixed-goal movement deadline', 'terminal settling timeout'))
                        if fatal:
                            print('[STOP] 盲态转向摆正步底盘停止：%s（详见 base.log），不继续。' % reason, flush=True); return 1
                        if reason:
                            print('[CONTINUE] 盲态转向摆正步未完全达标但可继续：%s' % reason, flush=True)
                        net = float(end.get('actual_distance_m', 0.0))
                        print('[BASE_END] 盲态转向实际位移%.1fcm 累计路径%.1fcm' % (net*100, travel*100), flush=True)
                        _rotate_last_good(last_good, turn)
                        time.sleep(.2); continue
                    print('[TURN] 偏斜%.1f度但按钮位置/距离不允许原地转向（会转出视野），先按现有方式恢复。'
                          % math.degrees(skew_now), flush=True)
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
                        and blind_backoffs * REACQ_BACK_STEP >= BLIND_FORWARD_MAX_M - 1e-9):
                    print('[STOP] 已盲进%.0fcm仍未识别到按键，不再后退；请人工把按键移入画面/调整站位后再 RUN。'
                          % (BLIND_FORWARD_MAX_M*100), flush=True)
                    return 1
                if (stale_history and measure_fail >= BLIND_BACKOFF_AFTER
                        and blind_backoffs * REACQ_BACK_STEP < BLIND_FORWARD_MAX_M):
                    # retest0609: no usable recent measurement at the elevator stop (e.g. a fresh
                    # RUN started too far / buttons not yet in view). Creep straight FORWARD, blind,
                    # to bring the elevator panel into view; never back away here.
                    blind_backoffs += 1
                    print('[REACQUIRE] 持续看不到按钮且无可用历史，盲进%.1fcm靠近电梯找按键（第%d步，上限%.0fcm）。'
                          % (REACQ_BACK_STEP*100, blind_backoffs, BLIND_FORWARD_MAX_M*100), flush=True)
                    try:
                        code, end, reject = base_forward(REACQ_BACK_STEP, 0.0, folder, round_id, vt=4.0)
                    except Exception as ee:
                        retries += 1
                        print('[RETRY] 盲进找按键步启动/等待异常：%s；保持停车(第%d次)。' % (ee, retries), flush=True)
                        time.sleep(.8); continue
                    if end is None:
                        print('[RETRY] 盲进找按键步未执行(%r)；稍后重试。' % (reject,), flush=True)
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
            # retest04b03: straighten to the wall normal BEFORE planning/stepping when a real
            # RANSAC normal is available and the skew exceeds ~2.3 deg. Every translation step
            # drifts yaw, so this runs ahead of each step; it also keeps the camera view square.
            skew = _scene_skew(c, scene, t)
            if skew is not None and abs(skew) > SKEW_TURN_TRIG:
                turn = max(-SKEW_TURN_MAX, min(SKEW_TURN_MAX, skew))
                tx0 = float(t[0]); ty0 = float(t[1])
                if _turn_fov_ok(c, scene, turn):
                    print('[TURN] 机身与墙面法向偏斜%.1f度，先原地回转%.1f度摆正机身再重测/前进（前方%.0fcm 横向%.0fcm）。'
                          % (math.degrees(skew), math.degrees(turn), tx0*100, ty0*100), flush=True)
                    try:
                        code, end, reject = base_turn(turn, folder, round_id)
                    except Exception as e:
                        if '其他动作/导航程序' in str(e):
                            print('[STOP] 有其他动作程序占用运控：%s' % e, flush=True); return 1
                        retries += 1
                        print('[RETRY] 转向摆正步启动/等待异常：%s；保持停车，稍后重试(第%d次)。' % (e, retries), flush=True)
                        time.sleep(1.0); continue
                    if end is None:
                        print('[STOP] 转向摆正步未执行：%r（详见 base.log）。' % (reject,), flush=True); return 1
                    attempts += 1; round_id += 1
                    travel += float(end.get('path_distance_m', 0.0))
                    if travel > MAX_TRAVEL + .0001:
                        print('[STOP] 累计路径超过%.0fcm，停车。' % (MAX_TRAVEL*100), flush=True); return 1
                    reason = end.get('reason') or ''
                    hard = (not end.get('settled')) or end.get('cancelled') or end.get('stop_return') != 0
                    fatal = hard or any(m in reason for m in ('state fault', 'nonfinite', 'drift while zero velocity',
                                                              'turn command', 'SetVelocity rejected',
                                                              'locomotion mode changed', 'another motion library controller',
                                                              'goal heading envelope', 'goal position envelope',
                                                              'fixed-goal movement deadline', 'terminal settling timeout'))
                    if fatal:
                        print('[STOP] 转向摆正步底盘停止：%s（详见 base.log），不继续。' % reason, flush=True); return 1
                    if reason:
                        print('[CONTINUE] 转向摆正步未完全达标但可继续：%s' % reason, flush=True)
                    net = float(end.get('actual_distance_m', 0.0))
                    print('[BASE_END] 转向实际位移%.1fcm 累计路径%.1fcm' % (net*100, travel*100), flush=True)
                    _rotate_last_good(last_good, turn)
                    time.sleep(.2); continue
                print('[TURN] 偏斜%.1f度但原地转向会把按钮转出视野中央/位于近站区(前方%.0fcm 横向%.0fcm)，先继续对中/接近。'
                      % (math.degrees(skew), tx0*100, ty0*100), flush=True)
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
            dy_err = ty - TY_AIM
            # retest04b02: far off-axis button (e.g. at the image edge, ~0.5m lateral):
            # drive a diagonal planned step toward the TRUE standoff (AIM_X, TY_AIM).
            # The old logic saturated forward to AIM_X first (lateral capped 8cm/step)
            # and then left pure-lateral steps that G1 barely executes -> it stalled
            # beside the panel while the plane fit kept failing.
            off_axis = abs(dy_err) > OFF_AXIS_TRIG
            far_phase = tx > FAR_THRESH and dx_raw > NEAR_STEP
            planned_step = far_phase or (
                off_axis and math.hypot(dx_raw, dy_err) > NEAR_STEP)
            if planned_step:
                # retest06: learned staging - a far planned step lands at FAR_LAND_X (~.55m)
                # first instead of lunging straight to AIM_X and overshooting too close.
                far_dx = tx - FAR_LAND_X if far_phase else dx_raw
                if off_axis:
                    gh0 = math.hypot(far_dx, dy_err)
                    s0 = min(1.0, FAR_STEP_MAX / gh0) if gh0 > 0 else 0.0
                    dx = far_dx * s0; dy = dy_err * s0
                else:
                    dx = min(FAR_STEP_MAX, far_dx)
                    dy = max(-MAX_DY, min(MAX_DY, LATERAL_GAIN * dy_err))
            else:
                dx = min(NEAR_STEP, max(-BACK_STEP, dx_raw))
                if tx <= FINE_ZONE_HI and dx > FINE_FWD_MAX:
                    dx = FINE_FWD_MAX
                dy = max(-MAX_DY, min(MAX_DY, LATERAL_GAIN * dy_err))
            in_x = X_BAND_LO <= tx <= X_BAND_HI
            in_y = TY_BAND_LO <= ty <= TY_BAND_HI
            hold_pose = in_x and in_y and not planned_step and not plan_err
            # retest0603: the failed plan itself says which way to move the stance:
            # hover-clearance <1.5cm -> too close, back off gently; IK/joint-range -> too far,
            # nudge forward gently (targets the centre of the relaxed standoff window).
            if plan_err and not planned_step and tx < .60:
                if any(k in plan_err for k in ('不足1.5厘米', '不足2.5厘米')):
                    dx = -min(FINE_BACK_MAX, max(FINE_MIN_STEP, AIM_X - tx))
                elif any(k in plan_err for k in ('不可达', '逆解变化过大', '关节范围')):
                    if dx_raw > 0:
                        dx = min(FINE_FWD_MAX, max(FINE_MIN_STEP, dx_raw))
                    elif in_x:
                        dx = 0.0
            if hold_pose:
                dx = 0.0; dy = 0.0
            # G1 barely initiates a stride for sideways-heavy velocity; keep each
            # step forward-dominant (lateral <= ~0.4*forward) or it stalls in place.
            # retest04b02: exempt the off-axis diagonal planned step (one straight-line
            # planned translation) so its lateral component is not truncated.
            if dx > 0 and not (planned_step and off_axis):
                lim = max(.02, .4 * dx)
                dy = max(-lim, min(lim, dy))
            elif dx < 0 and tx <= FINE_ZONE_HI:
                lim = max(FINE_MIN_STEP, .5 * abs(dx))
                dy = max(-lim, min(lim, dy))
            # Keep the final step inside the base envelope. NEAR_STEP (.29) plus a lateral
            # dy could otherwise exceed the .29 default-mode cap; scale both down together.
            h = math.hypot(dx, dy)
            step_lim = FAR_STEP_MAX if planned_step else .29
            if h > step_lim:
                s = step_lim / h; dx *= s; dy *= s
            if math.hypot(dx, dy) < FINE_BLOCK_MIN:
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
                    near = (any(k in plan_err for k in ('不足1.5厘米', '不足2.5厘米'))
                            or (not any(k in plan_err for k in ('不可达', '逆解变化过大', '关节范围'))
                                and tx < AIM_X))
                    if near:
                        bx = -min(FINE_BACK_MAX, max(FINE_MIN_STEP, AIM_X - tx))
                    elif any(k in plan_err for k in ('不可达', '逆解变化过大', '关节范围')) and dx_raw > 0:
                        bx = min(FINE_FWD_MAX, max(FINE_MIN_STEP, dx_raw))
                    else:
                        bx = STANCE_STEP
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
                _tgt = FAR_LAND_X if far_phase else AIM_X
                print('[FORWARD-FAR] 连续前进%.1fcm 横移%.1fcm（一次走到约%.0fcm站位，planned）' % (dx*100, dy*100, _tgt*100), flush=True)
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
