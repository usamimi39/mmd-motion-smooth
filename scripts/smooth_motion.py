"""Hand-keyed MMD motion smoothing (stand-alone runner around motion_lab.py).

  blender -b SCENE.blend --python smooth_motion.py -- [options]

SCENE.blend  a scene with one MMD model imported by mmd_tools (root + armature).
             The motion is either already on the armature, or imported with --vmd.

Options
  --vmd PATH        import this VMD first (replaces the armature's current motion;
                    VMD frame 0 -> Blender frame 1, no import margin)
  --smooth ROT,LOC  low-pass cut-off in Hz for rotations / locations (default 6,4 =
                    the production setting). Lower = smoother but duller.
  --ground          also ground fit + foot lock (motion_lab.ground_fit + foot_lock2)
                    using this model's own floor heights. Skipped with a warning when
                    足IK親 is animated (feet driven by the IK parent).
  --start N         first frame (default 1)
  --end N           last frame (default: last key of the motion)
  --fs HZ           sample rate the cut-offs refer to (default 30 = VMD frame rate)
  --skip A,B,...    bones to leave untouched (e.g. fingers to keep crisp hand signs)
  --out-vmd PATH    write the result as VMD (bones + morphs when the root exists)
  --scale S         VMD export scale (default 12.5 = 1 / mmd_tools import 0.08)
  --save PATH       save the result as .blend

Prints [smooth] lines. Nothing is written unless --out-vmd / --save is given.
"""
import os
import sys
import time

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import motion_lab as ml  # noqa: E402

a = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []


def opt(name, default=None, cast=str):
    return cast(a[a.index(name) + 1]) if name in a else default


def log(*x):
    print('[smooth]', *x, flush=True)


def activate(o):
    for ob in bpy.context.view_layer.objects:
        ob.select_set(False)
    o.hide_set(False)
    o.hide_viewport = False
    o.select_set(True)
    bpy.context.view_layer.objects.active = o


def fix_slots(*obs):
    """Blender 5.x: after swapping actions the slot must be set or nothing plays."""
    for ob in obs:
        ad = ob.animation_data if ob else None
        if ad and ad.action and getattr(ad.action, 'slots', None) and not ad.action_slot:
            ad.action_slot = ad.action.slots[0]


def remove_fcurve(act, fc):
    try:
        act.fcurves.remove(fc)          # legacy actions
        return
    except Exception:
        pass
    for lay in act.layers:              # Blender 5.x layered actions
        for st in lay.strips:
            for cb in st.channelbags:
                if fc in list(cb.fcurves):
                    cb.fcurves.remove(fc)
                    return


def moves(arm, bn):
    """True if any F-curve of the bone actually changes value."""
    for c in ml._fcurves(arm.animation_data.action):
        if c.data_path.startswith(f'pose.bones["{bn}"].'):
            v = ml._vals(c, len(c.keyframe_points))
            if len(v) > 1 and v.max() - v.min() > 1e-6:
                return True
    return False


def loc_keys(arm, bn):
    cs = [c for c in ml._fcurves(arm.animation_data.action) if c.data_path == f'pose.bones["{bn}"].location']
    return len(cs[0].keyframe_points) if len(cs) == 3 else 0


def ensure_dense_loc(arm, bn, f0, f1):
    """Give a bone per-frame location keys (needed by ground_fit / foot_lock2 even when
    the bone never moves, because densify_action leaves constant groups alone)."""
    n = f1 - f0 + 1
    if loc_keys(arm, bn) == n:
        return False
    act = arm.animation_data.action
    pb = arm.pose.bones[bn]
    dp = f'pose.bones["{bn}"].location'
    for c in [c for c in ml._fcurves(act) if c.data_path == dp]:
        remove_fcurve(act, c)
    for f in range(f0, f1 + 1):
        pb.keyframe_insert('location', frame=f, group=bn)
    return True


sc = bpy.context.scene
fr, fl = (float(v) for v in opt('--smooth', '6,4').split(','))
fs = opt('--fs', 30.0, float)
f0 = opt('--start', 1, int)
skip = tuple(s for s in opt('--skip', '').split(',') if s)

root = next((o for o in bpy.data.objects if o.mmd_type == 'ROOT'), None)
if root:
    arm = next(o for o in root.children_recursive if o.type == 'ARMATURE' and o.mmd_type != 'PLACEHOLDER')
else:
    arm = next(o for o in bpy.data.objects if o.type == 'ARMATURE')
log('armature', arm.name, '(root ' + (root.name if root else 'none') + ')')

# --- 1. optional VMD import -----------------------------------------------------
vmd = opt('--vmd')
if vmd:
    if arm.animation_data:
        arm.animation_data.action = None
    fps = sc.render.fps
    sc.frame_start = 1
    sc.frame_set(1)
    tgt = root or arm
    activate(tgt)
    log('import', os.path.basename(vmd),
        bpy.ops.mmd_tools.import_vmd(filepath=vmd, margin=0, update_scene_settings=False, use_pose_mode=False))
    sc.render.fps = fps
    fix_slots(arm, root)

if not (arm.animation_data and arm.animation_data.action):
    raise SystemExit('[smooth] ERROR: the armature has no action (give --vmd)')
act = arm.animation_data.action
last = int(max(c.range()[1] for c in ml._fcurves(act)))
f1 = opt('--end', last, int)
log(f'frames {f0}..{f1} (last key {last}), fs {fs}')

# --- 2. densify + zero-phase low-pass ------------------------------------------------
t = time.time()
bones = [b.name for b in arm.pose.bones if b.name not in skip] if skip else None
log('densified groups', ml.densify_action(arm, f0, f1, bones=bones), f'({time.time() - t:.0f}s)')
log(f'low-pass rot {fr} Hz / loc {fl} Hz, groups', ml.butter_smooth_action(arm, fr, fl, fs=fs, skip=skip))

# --- 3. optional ground fit + foot lock --------------------------------------------
if '--ground' in a:
    need = ['センター', '足ＩＫ.L', '足ＩＫ.R', 'つま先ＩＫ.L', 'つま先ＩＫ.R']
    missing = [b for b in need if b not in arm.pose.bones]
    parent_moves = [b for b in ('足IK親.L', '足IK親.R') if b in arm.pose.bones and moves(arm, b)]
    if missing:
        log('WARNING: --ground skipped, missing bones', missing)
    elif parent_moves:
        log('WARNING: --ground skipped, feet are driven by', parent_moves,
            '(ground_fit / foot_lock2 assume an unanimated 足IK親)')
    else:
        added = [b for b in need if ensure_dense_loc(arm, b, f0, f1)]
        if added:
            log('keyed static bones per frame', added)
        fa, ft = ml.floor_heights(arm)
        log(f'floor heights ankle {fa:.3f} toe {ft:.3f}')
        log('ground fit (max lift, max drop) m', ml.ground_fit(arm, floor_ank=fa, floor_toe=ft, fs=fs))
        log('foot lock contacts', ml.foot_lock2(arm, floor_ank=fa, floor_toe=ft))

# --- 4. output -------------------------------------------------------------------
out_vmd = opt('--out-vmd')
if out_vmd:
    os.makedirs(os.path.dirname(os.path.abspath(out_vmd)), exist_ok=True)
    sc.frame_start = 1
    activate(root or arm)
    log('export', out_vmd, bpy.ops.mmd_tools.export_vmd(filepath=out_vmd, scale=opt('--scale', 12.5, float)))
save = opt('--save')
if save:
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(save))
    log('saved', save)
log('done')
