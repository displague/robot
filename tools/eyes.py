"""
eyes.py - what the robot's three eyes see, and what seeing costs (docs/50).

The head carries three cameras (export_mjcf.EYES): eye.L and eye.R, a pair 60 mm apart, and eye.C above them, a
third eye read as range (MuJoCo's depth render standing in for a time-of-flight sensor).

    python tools/eyes.py --duo          # docs/img/eyes.png: robot B's view of robot A in the two-robot scene
    python tools/eyes.py --cost         # milliseconds per rendered frame against a physics step, by resolution
    python tools/eyes.py --demo         # sim/getup_demo.json: the scripted get-up as a trainer's demonstration

--demo runs the hand-written get-up from a half-kneel (getup.py, the committed firm set, the helper under the arms)
and records where every link of the skeleton is, ten times a second. The sibling's trainer figure replays it in
front of a learning policy (its rl/coach.Figure): the hand-written controller as the instructor.
"""
import contextlib
import io
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import mujoco  # noqa: E402

RANGE_MAX = 6.0     # m: the range eye's reach in the picture


def _render(model, data, cam, size, depth=False, renderer=None):
    r = renderer or mujoco.Renderer(model, size, size)
    if depth:
        r.enable_depth_rendering()
    r.update_scene(data, camera=cam)
    img = r.render().copy()
    if depth:
        r.disable_depth_rendering()
    if renderer is None:
        r.close()
    return img


def duo_view(out, size=320):
    from PIL import Image, ImageDraw
    import duo
    with contextlib.redirect_stdout(io.StringIO()):
        d = duo.Duo()
        d.a.run(0.2)
    m, data = d.model, d.a.data
    who = duo.PREFIX
    left = _render(m, data, who + "eye.L", size)
    right = _render(m, data, who + "eye.R", size)
    rng = _render(m, data, who + "eye.C", size, depth=True)
    near = (255 * (1.0 - np.clip(rng, 0.0, RANGE_MAX) / RANGE_MAX)).astype(np.uint8)
    small = lambda a, n: np.asarray(Image.fromarray(a).resize((n, n), Image.BOX).resize((size, size), Image.NEAREST))
    rows = [[left, right, np.stack([near] * 3, axis=2)],
            [small(left, 16), small(right, 16), np.stack([small(near, 8)] * 3, axis=2)]]
    pad, head = 6, 18
    W, H = 3 * size + 4 * pad, 2 * (size + head) + 3 * pad
    img = Image.new("RGB", (W, H), (20, 20, 20))
    draw = ImageDraw.Draw(img)
    names = [["left eye", "right eye, 60 mm to its right", "third eye: range (white is near)"],
             ["left eye at 16 x 16", "right eye at 16 x 16", "range at 8 x 8"]]
    for j, row in enumerate(rows):
        for i, a in enumerate(row):
            x, y = pad + i * (size + pad), pad + j * (size + head + pad)
            draw.text((x, y + 2), names[j][i], fill=(230, 230, 230))
            img.paste(Image.fromarray(a), (x, y + head))
    img.save(out)
    # what the pair can tell: the nearest thing's range from the third eye, and the disparity that range gives
    mid = rng[size // 3:2 * size // 3, size // 3:2 * size // 3]
    z = float(mid.min())
    f_px = 0.5 * size / np.tan(np.radians(0.5 * m.cam_fovy[m.camera(who + "eye.L").id]))
    print("wrote %s; nearest range at the centre %.2f m; disparity there %.1f px of %d (%.1f px at 16 x 16)"
          % (out, z, 0.06 * f_px / z, size, 0.06 * f_px / z * 16 / size))


def cost():
    m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "sim", "robot.xml"))
    s = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "sim", "robot_standin.xml"))
    d, ds = mujoco.MjData(m), mujoco.MjData(s)
    for _ in range(300):                   # onto the floor first, so the steps timed have contacts to solve
        mujoco.mj_step(m, d)
        mujoco.mj_step(s, ds)

    def ms(f, n):
        t = time.perf_counter()
        for _ in range(n):
            f()
        return 1000.0 * (time.perf_counter() - t) / n

    step_full = ms(lambda: mujoco.mj_step(m, d), 400)
    step_stand = ms(lambda: mujoco.mj_step(s, ds), 2000)
    tick_stand = step_stand * round(0.02 / s.opt.timestep)
    print("physics: tendon model %.3f ms a step (%.0f steps a control tick of 20 ms); stand-in %.3f ms a step, "
          "%.3f ms a tick" % (step_full, 0.02 / m.opt.timestep, step_stand, tick_stand))
    print("| Side, px | Colour, ms a frame | Range, ms a frame | Three eyes a tick, ms | Against a stand-in tick |")
    print("| ---: | ---: | ---: | ---: | ---: |")
    for size in (8, 16, 32, 64, 128, 320):
        r = mujoco.Renderer(s, size, size)
        _render(s, ds, "eye.L", size, renderer=r)
        rgb = ms(lambda: _render(s, ds, "eye.L", size, renderer=r), 60)
        dep = ms(lambda: _render(s, ds, "eye.C", size, depth=True, renderer=r), 60)
        r.close()
        three = 2 * rgb + dep
        print("| %d | %.2f | %.2f | %.2f | %.0fx |" % (size, rgb, dep, three, three / tick_stand))


def demo(out, every=0.1):
    os.environ["GETUP_GRIP"] = "elbow"
    import getup
    import sim_tendon as st
    d = json.load(open(os.path.join(ROOT, "sim", "getup_params.json")))["firm"]
    getup.gapply(d["params"])
    stand = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "sim", "robot_standin.xml"))
    names = [stand.body(i).name for i in range(1, stand.nbody)]
    r = st.Rig()
    with contextlib.redirect_stdout(io.StringIO()):
        getup.kneel(r)
    ids = [r.model.body(n).id for n in names]
    cfg = dict(d["helper"])
    cfg.pop("arms_hold", None)
    h = getup.Lifter(r, **cfg)
    r.lifter = h
    frames, nxt = [], [r.data.time]

    def cap(rig):
        if rig.data.time >= nxt[0]:
            nxt[0] += every
            frames.append(rig.data.xpos[ids].copy())

    r.hook = h.chain(cap)
    with contextlib.redirect_stdout(io.StringIO()):
        res = getup.getup(r)
    f = np.array(frames)
    feet = [names.index("foot.L"), names.index("foot.R")]
    origin = f[-1, feet, :2].mean(axis=0)
    f[:, :, :2] -= origin
    # the figure's frame: x forward (the model's -y), y left (its +x), z up; the floor at 0
    g = np.stack([-f[:, :, 1], f[:, :, 0], f[:, :, 2]], axis=2)
    pz = g[:, names.index("pelvis"), 2]
    last = int(np.argmax(pz > 0.98 * pz.max())) + 1          # up to the first frame at standing height
    g = g[:last]
    json.dump(dict(source="tools/eyes.py --demo: tools/getup.py, sim/getup_params.json firm, the helper under the arms",
                   note="frames[t][body] = (x forward, y left, z up) m, the floor at z 0, the origin between the "
                        "feet at the end; one frame every `every_s` from the half-kneel to standing height",
                   every_s=every, stood=bool(res["stood"]), bodies=names,
                   frames=np.round(g, 3).tolist()), open(out, "w"))
    print("wrote %s: %d frames of %d bodies over %.1f s; stood %s; pelvis %.2f to %.2f m"
          % (out, len(g), len(names), every * (len(g) - 1), res["stood"], pz[0], pz[last - 1]))


if __name__ == "__main__":
    a = sys.argv[1:]
    if "--duo" in a:
        duo_view(os.path.join(ROOT, "docs", "img", "eyes.png"))
    elif "--cost" in a:
        cost()
    elif "--demo" in a:
        demo(os.path.join(ROOT, "sim", "getup_demo.json"))
    else:
        print(__doc__)
