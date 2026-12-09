"""Run the standalone Terra 0596 arm simulator."""

import argparse
import json
from time import perf_counter
from warnings import catch_warnings, simplefilter

import numpy as np
from scipy.spatial.transform import Rotation

from arm_sim_model import Arm0596


MODES = ("Position jog", "Hold tool attitude", "Rotate tool")


def run(args):
    from arm_sim_view import SLIDER_ROW, SLIDER_START, SLIDER_WIDTH, SLIDER_Y, VIEW, View, gl, pg

    started = perf_counter()
    arm = Arm0596(tcp_xyz=args.tcp, tcp_rpy=np.deg2rad(args.tcp_rpy))
    view = View(arm, args.skeleton)
    try:
        pg.key.set_repeat(250, 70)
        q = np.zeros(6)
        mode = 0
        target = None
        status = "CAD home"
        dragging = None
        links, point, attitude, _ = arm.forward(q)
        directions = {
            pg.K_RIGHT: (0, 1), pg.K_LEFT: (0, -1),
            pg.K_UP: (1, 1), pg.K_DOWN: (1, -1),
            pg.K_PAGEUP: (2, 1), pg.K_PAGEDOWN: (2, -1),
        }

        def slider(index, x):
            fraction = np.clip((x - VIEW - SLIDER_START) / SLIDER_WIDTH, 0., 1.)
            limit = np.pi / 2 if index == 1 else np.pi
            q[index] = arm.zero[index] + (2 * fraction - 1) * limit

        def draw(fine=False):
            with catch_warnings():
                simplefilter("ignore", UserWarning)  # Euler readout at gimbal lock.
                rpy = Rotation.from_matrix(attitude).as_euler("xyz", degrees=True)
            step = ("0.25°" if fine else "2°") if mode == 2 else ("1 mm" if fine else "5 mm")
            view.draw_scene(links, point, attitude, target)
            view.draw_panel(arm.display_angles(q), point, rpy, MODES[mode], step, status)

        draw()
        if args.screenshot:
            view.screenshot(args.screenshot)
        view.present(cap=0)
        if args.render_benchmark:
            startup = perf_counter() - started
            start = perf_counter()
            samples = []
            for frame in range(args.render_benchmark):
                pg.event.pump()
                tick = perf_counter()
                q[0] = 0.4 * np.sin(frame / 40)
                q[2] = 0.3 * np.sin(frame / 70)
                links, point, attitude, _ = arm.forward(q)
                draw()
                view.present(cap=0)
                gl.glFinish()
                samples.append((perf_counter() - tick) * 1000)
            print(json.dumps({
                "renderer": gl.glGetString(gl.GL_RENDERER).decode(),
                "triangles": sum(count // 3 for _, _, count in view.meshes),
                "first_frame_s": round(startup, 3),
                "frame_p95_ms": round(float(np.percentile(samples, 95)), 2),
                "mean_fps": round(args.render_benchmark / (perf_counter() - start), 1),
            }))
            return
        if args.screenshot:
            return

        while True:
            changed = False
            # Let the GPU and CPU sleep until input or a window event arrives.
            for event in (pg.event.wait(), *pg.event.get()):
                if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                    return
                if event.type in (pg.WINDOWFOCUSLOST, pg.MOUSEBUTTONUP):
                    dragging = None
                elif event.type == pg.MOUSEWHEEL and pg.mouse.get_pos()[0] < VIEW:
                    view.zoom(event.y)
                elif event.type == pg.MOUSEMOTION and event.buttons[2] and event.pos[0] < VIEW:
                    view.orbit(*event.rel)
                elif event.type == pg.MOUSEBUTTONDOWN and event.button == 1:
                    x, y = event.pos
                    row, remainder = divmod(y - SLIDER_Y, SLIDER_ROW)
                    if 0 <= row < 6 and 2 <= remainder <= 23 and (
                        VIEW + SLIDER_START - 8 <= x <= VIEW + SLIDER_START + SLIDER_WIDTH + 8
                    ):
                        dragging = row
                        slider(row, x)
                        changed, target, status = True, None, "Joint control"
                elif event.type == pg.MOUSEMOTION and dragging is not None:
                    slider(dragging, event.pos[0])
                    changed, target, status = True, None, "Joint control"
                elif event.type == pg.KEYDOWN and pg.key.get_focused():
                    if event.key == pg.K_HOME:
                        q = np.zeros(6)
                        changed, target, status = True, None, "CAD home"
                    elif event.key == pg.K_TAB:
                        mode = (mode + 1) % len(MODES)
                        target, status = None, ""
                    elif event.key in directions:
                        if changed:
                            links, point, attitude, _ = arm.forward(q)
                            changed = False
                        axis, sign = directions[event.key]
                        fine = bool(event.mod & pg.KMOD_SHIFT)
                        delta = np.eye(3)[axis] * sign
                        target = point.copy()
                        desired = attitude if mode else None
                        if mode == 2:
                            rotation = Rotation.from_rotvec(delta * np.deg2rad(0.25 if fine else 2))
                            desired = rotation.as_matrix() @ attitude
                        else:
                            target += delta * (0.001 if fine else 0.005)
                        solution = arm.solve(target, q, desired, locked=(3, 5) if mode == 0 else ())
                        residual = f"{solution.position_error*1000:.2f} mm"
                        if desired is not None:
                            residual += f" / {np.rad2deg(solution.angle_error):.2f}°"
                        if solution.converged:
                            q = solution.q
                            changed = True
                            status = f"Target reached  ·  {residual}"
                        else:
                            status = f"Target blocked  ·  {residual}"
            if changed:
                links, point, attitude, _ = arm.forward(q)
            draw(bool(pg.key.get_mods() & pg.KMOD_SHIFT))
            view.present()
    finally:
        view.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tcp", type=float, nargs=3, default=(0, 0, 0),
                        metavar=("X", "Y", "Z"), help="tool offset in flange coordinates, metres")
    parser.add_argument("--tcp-rpy", type=float, nargs=3, default=(0, 0, 0),
                        metavar=("ROLL", "PITCH", "YAW"), help="tool rotation relative to flange, degrees")
    parser.add_argument("--skeleton", action="store_true", help="display the joint chain without CAD")
    parser.add_argument("--render-benchmark", type=int, metavar="FRAMES")
    parser.add_argument("--screenshot", metavar="PNG")
    args = parser.parse_args()
    if args.render_benchmark is not None and args.render_benchmark < 1:
        parser.error("--render-benchmark requires at least one frame")
    if not np.isfinite((*args.tcp, *args.tcp_rpy)).all():
        parser.error("tool offset and rotation must be finite")
    run(args)


if __name__ == "__main__":
    main()
