# r3z0608retest0604 (new file, based on press_contact_planner_wiggle8.py; wiggle8/retest0603
# are untouched): press +2mm deeper and free the shoulder-pitch planning bound by 25deg.
#   DEEP_TARGET -.0293 -> -.0313
#   DEEP_ACCEPT -.0270 -> -.0290
#   DEEP_FLOOR  -.0298 -> -.0318   (verify floors min -.03199 / endpoint -.02899)
#   contact guard mesh_min_gap -.031 -> -.033
#   IK shoulder-pitch bound -1.60 -> -1.85 rad (hardware URDF limit is -3.0892)
# Field 2026-12-14 21:09 (run 20261214_210916): retest0603 aligned accurately and ran the
# whole stroke (+3-round 4-way sweep) but the button did not light and the contact guard saw
# no real load. Offline replay of that exact scene showed the shoulder pitch was already
# pinned at the old -1.60 planning bound at the -29.22mm endpoint, so a deeper target alone
# reproduced the same plan; with -1.85 the same scene now reaches -31.43mm and the model
# contact point lands ~4mm from the aim (vs ~48mm below it on the old bound-hugging branch).
# The sweep, speed, hover clearance, schema and all other parameters are unchanged from wiggle8.
#
# r3z0608retest0603 (new file, based on press_contact_planner_wiggle7.py): ONLY the hover
# transit clearance check is relaxed via hover_search_r3b (.025 -> .015 m, matching the
# C++ deep7_retest04 runtime pre-press guard .015), widening the feasible near-standoff
# window by ~0.5-1cm. Press depths, sweep, IK, floors, guards, schema and every other
# parameter are UNCHANGED from wiggle7.
#
# r3z0608retest04a (new file, based on press_contact_planner_wiggle6.py): the retest04 runs
# aligned and executed the whole press path, but the button never lit and contact was never
# confirmed. Press depth, guards, IK, floors and geometry are UNCHANGED. Only the sweep is
# replaced by a repeated pattern inside a 1cm radius: 3 rounds x (up, down, right, left) with
# a deepest centre press after each direction (12+ deepest presses), plus a best-effort inward
# press at each 1cm offset and a 1cm-radius side touch. 1cm amplitude is tried first with
# increasing setback; smaller amplitudes are only a kinematic fallback. The final waypoint is
# still the deepest centre pose.

from pathlib import Path
import sys,numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
H=Path(__file__).resolve().parent.parent/'GuideBot_wall_target_reach_01';sys.path.insert(0,H)
from hover_search_r3b import prepare as hover_plan,G,RightArm,screen_path,position
from gravity_model import parameters

# r3z0608retest03 (on top of wiggle5): the 15:53 run pressed but the button did not light and
# the arm was force-stopped at only ~13mm, so the modelled press stroke is pushed a further
# +3mm: DEEP_TARGET -.0263->-.0293, DEEP_ACCEPT -.0240->-.0270, DEEP_FLOOR -.0268->-.0298,
# contact guard mesh_min_gap -.028->-.031. The up/down/left/right 4-way sweep and every other
# parameter are UNCHANGED from wiggle5.
# r3z0608 (on top of wiggle4): press DEEPER and sweep all four directions. The field run
# (r3z0607) aligned, reached the -23mm surface limit and the button did NOT light, so the
# modelled stroke is pushed +5mm: DEEP_TARGET -.0213->-.0263, DEEP_ACCEPT -.0190->-.0240,
# DEEP_FLOOR -.0218->-.0268, contact guard mesh_min_gap -.023->-.028. The tangential sweep,
# formerly up / up-right / right, is now a full up/down/left/right cross so the fingertip
# scrubs past the button from every side; it still ends on the DEEPEST pose (pressed in).
# r3z0603 (on top of r3z06/wiggle3): the alignment hover sits 0.5cm CLOSER to the
# wall and the press stroke goes another 0.5cm DEEPER (total ~2.1cm modelled
# penetration); the runner also aims the hand 0.5cm higher (RAISE_Z_M .005->.010).
# The hover is pulled in by planning it against a target shifted 5mm into the wall
# (HOVER_DEEPEN); the press clearance search and the scene stored for the C++ guard
# keep the REAL raised target, so all depths stay measured from the true wall.
# Real contact guards, torque/following checks, joint bounds and the up/right sweep
# are unchanged. Verified offline on run 20261214_122330 scene_9: old plan -16.61mm,
# new plan reaches a true -21.39mm (deep4 rejects rc=2, deep5 accepts rc=0).
# r3z06 (on top of r3x/wiggle2): press 0.6cm DEEPER.
# Field 2026-12-14: wiggle2 reached ~-10.6mm modelled penetration but the button still
# did not light; the soft rubber fingertip compresses, so the stroke must go deeper.
# Offline replay of the 11:41 plan showed this standoff reaches ~-16.9mm, so:
#   DEEP_TARGET -.0103 -> -.0163 (aim 6mm deeper)
#   DEEP_FLOOR  -.0108 -> -.0168 (waypoint floor; verify min floor now -.01699)
#   DEEP_ACCEPT -.0080 -> -.0140 (must reach >=14mm; verify endpoint floor -.01399)
# The press path must run through target_press_quick_deep4 (surface limit -18mm, verify
# floors -16.99/-13.99). The up/right sweep, joint bounds, IK, and the real contact
# guards (raw>=3Nm, residual 3Nm/120ms, following error) are unchanged. If the arm cannot
# reach 14mm from the current standoff, planning raises so the base can re-position.
DEEP_TARGET=-.0313   # r3z0608retest0604: +2mm over retest0603 (-.0293); deep8 binary limit -33mm
DEEP_ACCEPT=-.0290   # r3z0608retest0604: must reach at least 29mm (verify endpoint floor -.02899)
DEEP_FLOOR=-.0318    # r3z0608retest0604: no waypoint may go below (verify min floor -.03199)
HOVER_DEEPEN=.005    # r3z0603: plan the alignment hover this far CLOSER to the wall
SWEEP_AMP=.010       # up / right sweep amplitude (m) at the deep contact
SWEEP_SETBACK=.0010  # pull this far off the deepest pose for the tangential sweep (m)
SWEEP_ROUNDS=3       # r3z0608retest04a: repeat the 4-way sweep (=> 12 deepest centre presses)
SWEEP_CANDIDATES=((.010,.001),(.010,.002),(.010,.003),(.010,.004),(.010,.005),(.010,.006),
                  (.008,.003),(.006,.004),(.005,.005),(.004,.006))  # full 1cm radius first


def prepare(state,calibration,scene,urdf,raise_m=.02):
 if not 0<=raise_m<=.03:raise ValueError('本次上移范围0～3厘米')
 scene=dict(scene);n=np.array(scene['normal_torso']);up=np.array([0.,0.,raise_m]);up-=n*(up@n);scene['original_target_torso_m']=scene['target_torso_m'];scene['target_torso_m']=(np.array(scene['target_torso_m'])+up).tolist();scene['manual_raise_m']=raise_m
 nhat=np.array(scene['normal_torso'],float);nhat=nhat/np.linalg.norm(nhat)
 hover_scene=dict(scene);hover_scene['target_torso_m']=(np.array(scene['target_torso_m'])-HOVER_DEEPEN*nhat).tolist()
 p=hover_plan(state,calibration,hover_scene,urdf);m=RightArm(urdf);last=np.array(p['command_path_rad'][-1]);q0=last[5:];start=np.array(p['hover_goal_torso_m']);target=np.array(scene['target_torso_m']);axes=[0,1,2,3];lo=np.array([-1.85,-.7,-.35,-.85]);hi=np.array([.4,.15,.23,1.50]);seed=q0[axes].copy()
 mesh=G/'official_mesh/right_wrist_roll_rubber_hand.STL';raw=mesh.read_bytes();verts=np.frombuffer(raw,dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]),offset=84)['v'].reshape(-1,3);verts=np.unique(verts,axis=0);support=verts[ConvexHull(verts).vertices].astype(float)
 if len(support)>2000:raise ValueError('手部支撑模型过大，未生成试按路径')
 def clearance(q):
  T=m.fk(q);return float(np.min((support@T[:3,:3].T+T[:3,3]-target)@n))
 press=[last.tolist()];travel=0.;gap=clearance(q0)
 # Search only as far as current modeled wall gap requires; push toward DEEP_TARGET.
 search_distance=max(.001,float(np.ceil((gap+.05)*1000)/1000))
 if search_distance>.32:raise ValueError('墙面超出本次有限规划范围，请调整站位；不执行盲目前伸')
 for distance in np.arange(.001,search_distance+.0001,.001):
  goal=start-n*distance
  def pose(x):
   q=q0.copy();q[axes]=x;return q
  fit=least_squares(lambda x:np.r_[(position(m,pose(x))-goal)*1000,(x-seed)*.1],seed,bounds=(lo,hi),max_nfev=150)
  q=pose(fit.x)
  if np.linalg.norm(position(m,q)-goal)>.001:
   # already deep enough -> stop here rather than abort; otherwise genuinely unreachable
   if gap<=DEEP_ACCEPT:break
   raise ValueError('试按路径在当前关节范围内不可达')
  row=last.copy();row[5:]=q
  before=np.array(press[-1]);count=max(1,int(np.ceil(max(abs(row-before))/.01)))
  if count>20:
   if gap<=DEEP_ACCEPT:break
   raise ValueError('试按逆解变化过大，未生成路径')
  done=False
  for t in np.linspace(0,1,count+1)[1:]:
   middle=before+(row-before)*t;middle_gap=clearance(middle[5:])
   if middle_gap<DEEP_FLOOR:done=True;break   # would cross verify/floor -> keep last safe pose
   press.append(middle.tolist());gap=middle_gap
   if gap<=DEEP_TARGET:done=True;break
  seed=fit.x;travel=float(distance)
  if done:break
 if gap>DEEP_ACCEPT:raise ValueError('当前姿态无法到达模型墙面接近点，请调整站位；不执行未完成路径')
 if len(press)>512:raise ValueError('接触路径过长，请调整站位')
 # --- deep up/right sweep: best-effort hunt for the button at the deep contact ---
 # Slides on the wall plane (no deeper than the guarded stroke) and finishes back at the
 # deepest pose (so the C++ endpoint stays >=8mm past the wall). At full forward extension
 # the arm may have little tangential slack, so try the largest up/right sweep that still
 # solves, pulling a little further off the wall (setback) to reclaim slack; if nothing is
 # feasible, keep the plain DEEP press (still deeper than the old 8mm stroke). Never
 # regress below r3w.
 _pre_wiggle=len(press);sweep_info=None
 try:
  nvec=np.asarray(n,float);nvec=nvec/np.linalg.norm(nvec)
  def _in_plane(a):
   a=np.asarray(a,float);a=a-nvec*(a@nvec);nm=np.linalg.norm(a)
   return a/nm if nm>1e-6 else None
  upv=_in_plane([0.,0.,1.]);leftv=_in_plane([0.,1.,0.])
  if upv is None or leftv is None:raise ValueError('墙面法向接近竖直，无法生成上右扫动')
  rightv=-leftv                                   # image-right = robot-right = -y
  deep_q=np.asarray(press[-1],float)[5:]
  base_pos=position(m,deep_q)                      # the deepest (pressed) hand position
  base_seed=np.asarray(press[-1],float)[5:][axes].copy()
  def _solve(goal,seedv):
   def pz(x):
    q=q0.copy();q[axes]=x;return q
   fit=least_squares(lambda x:np.r_[(position(m,pz(x))-goal)*1000,(x-seedv)*.1],seedv,bounds=(lo,hi),max_nfev=150)
   q=pz(fit.x)
   if np.linalg.norm(position(m,q)-goal)>.001:raise ValueError('扫动方向在当前关节范围内不可达')
   return fit.x,q
  def _move_to(goal,guard,wseed):
   wseed,q=_solve(goal,wseed)
   row=last.copy();row[5:]=q
   before=np.array(press[-1]);cnt=max(1,int(np.ceil(max(abs(row-before))/.01)))
   if cnt>40:raise ValueError('扫动方向逆解变化过大，未生成路径')
   for t in np.linspace(0,1,cnt+1)[1:]:
    mid=before+(row-before)*t;mg=clearance(mid[5:])
    if mg<guard:raise ValueError('扫动提前穿过墙面，未生成路径')
    press.append(mid.tolist())
   return wseed
  # largest amplitude first; increasing setback (off-wall) reclaims tangential reach
  last_err=None;swept=False
  for amp,setback in SWEEP_CANDIDATES:
   del press[_pre_wiggle:]
   try:
    deep_goal=base_pos+nvec*setback
    w=base_seed.copy();n_presses=0;n_side=0
    # r3z0608retest04a: 3 rounds x up/down/right/left, pressing to the deepest centre pose
    # after every direction; at each offset also try an inward press at the same depth.
    for _round in range(SWEEP_ROUNDS):
     for dv in (upv,-upv,rightv,-rightv):
      w=_move_to(deep_goal+dv*amp,DEEP_FLOOR,w)
      n_side+=1
      mark=len(press)
      try:
       w=_move_to(base_pos+dv*amp,DEEP_FLOOR,w)
       n_presses+=1
      except ValueError:
       del press[mark:]
      w=_move_to(base_pos,DEEP_FLOOR,w)
      n_presses+=1
    if len(press)>512:raise ValueError('接触+扫动路径过长，请调整站位')
    swept=True;sweep_info=dict(amplitude_m=amp,setback_m=setback,rounds=SWEEP_ROUNDS,
                               directions=['up','down','right','left'],presses=n_presses,
                               side_touches=n_side);break
   except ValueError as e:
    last_err=e
  if not swept:
   del press[_pre_wiggle:]
   print('[SWEEP_SKIP] 上右扫动生成失败，退回纯深按（原因：%s）'%last_err,flush=True)
 except ValueError as e:
  del press[_pre_wiggle:]
  print('[SWEEP_SKIP] 上右扫动生成失败，退回纯深按（原因：%s）'%e,flush=True)
 screen_path(m,press)
 p.update(schema_version=7,contact_motion_enabled=True,press_path_rad=press,press_max_travel_m=travel,predicted_mesh_end_gap_m=gap,press_expected_model_contact=gap<=0,press_contact_guard=dict(extra_joint_error_rad=.02,torque_change_nm=1.0,mesh_min_gap_m=-.033),support_points=support.tolist(),press_endpoint_policy="modeled_wall_31mm_stroke_plus_4way_sweep",press_sweep_m=sweep_info,press_search_distance_m=search_distance)
 p['scene']=scene   # real raised target (NOT the 5mm-deeper hover copy) so the C++ wall guard is true
 p['gravity_contact_model']=parameters(urdf,-9.80665*np.array(p['model_plan']['floor_reference']['torso_rotation_to_gravity'])[2])
 p['contact_policy_version']='bounded_surface_stroke_v1'
 return p
