"""Build teacher feedback from the successful Q1 rollout and verify saved actors."""

import argparse
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.linalg import solve

from simulate_q1_shanshenbu import FPS, Q1_MODEL, feet
from track_q1_shanshenbu import configure_servos, summarize


BLOCK_STEPS = 10  # 20 ms feedback on the existing 2 ms physical plant.
CORRECTION_SCALE = .12
PUSH_CASES = {
    "nominal": (0., 0., 1, 0.),
    "push_left": (.80, .86, 1, 6.),
    "push_right": (.80, .86, 1, -6.),
    "push_forward": (.80, .86, 0, 6.),
    "push_second_cross": (2.47, 2.53, 1, 8.),
}


def plant():
    model = mujoco.MjModel.from_xml_path(str(Q1_MODEL))
    configure_servos(model)
    return model


def tracking_gains(model, poses, controls):
    data = mujoco.MjData(model)
    data.qpos[:] = poses[0]
    mujoco.mj_forward(model, data)
    count = len(controls) // BLOCK_STEPS
    dim = 2 * model.nv
    a = np.empty((count, dim, dim))
    b = np.empty((count, dim, model.nu))
    velocity = np.empty((count, model.nv))
    step_a = np.empty_like(a[0])
    step_b = np.empty_like(b[0])
    for k in range(count):
        velocity[k] = data.qvel
        combined_a = np.eye(dim)
        combined_b = np.zeros((dim, model.nu))
        for control in controls[k * BLOCK_STEPS:(k + 1) * BLOCK_STEPS]:
            data.ctrl[:] = control
            mujoco.mjd_transitionFD(model, data, 1.e-5, True, step_a, step_b, None, None)
            combined_a = step_a @ combined_a
            combined_b = step_a @ combined_b + step_b
            mujoco.mj_step(model, data)
        a[k], b[k] = combined_a, combined_b
    if not np.allclose(data.qpos, poses[-1], atol=1.e-9, rtol=0):
        raise RuntimeError("Cannot linearize a teacher trajectory that differs from its physical replay")
    error_scale = np.r_[np.full(3, .02), np.full(3, .12), np.full(model.nu, .16),
                        np.full(3, .30), np.full(3, 1.4), np.full(model.nu, 3.2)]
    q = np.diag(1. / error_scale**2)
    r = np.eye(model.nu) / CORRECTION_SCALE**2
    value = q * 5.
    gain = np.empty((count, model.nu, dim))
    for k in reversed(range(count)):
        next_value = value @ a[k]
        gain[k] = solve(r + b[k].T @ value @ b[k], b[k].T @ next_value, assume_a="pos")
        value = q + a[k].T @ value @ (a[k] - b[k] @ gain[k])
        value = (value + value.T) * .5
    return velocity, error_scale, gain


def prepare(trace_path, output):
    model = plant()
    with np.load(trace_path) as trace:
        positions, commands = trace["qpos"], trace["joint_target_rad"]
        if len(commands) % BLOCK_STEPS or not np.isclose(float(trace["dt"]), model.opt.timestep):
            raise ValueError("Teacher timing must match the 20 ms feedback blocks")
        velocity, scale, gain = tracking_gains(model, positions, commands)
        np.savez_compressed(output, reference=trace["reference"], command=commands,
                            position=positions[:-1:BLOCK_STEPS], velocity=velocity,
                            gain=gain, error_scale=scale, dt=model.opt.timestep,
                            block_steps=BLOCK_STEPS, source_sha256=hashlib.sha256(trace_path.read_bytes()).hexdigest())
    print(f"Saved {len(velocity)} teacher feedback phases to {output}", flush=True)


def state_error(model, data, position, velocity):
    error = np.empty(2 * model.nv)
    mujoco.mj_differentiatePos(model, error[:model.nv], 1., position, data.qpos)
    error[model.nv:] = data.qvel - velocity
    return error


def replay(model, position, velocity, reference, steps, command, case):
    data = mujoco.MjData(model)
    data.qpos[:] = position[0]
    mujoco.mj_forward(model, data)
    foot_ids = feet(model)
    floor = model.geom("floor").id
    pelvis = model.body("pelvis").id
    poses = [data.qpos.copy()]
    speeds, controls, torques, contact, corrections = [], [], [], [], []
    correction = np.zeros(model.nu)
    start, stop, axis, force = PUSH_CASES[case]
    for step in range(steps):
        phase, micro = divmod(step, BLOCK_STEPS)
        if micro == 0:
            error = state_error(model, data, position[phase], velocity[phase])
            correction = command.feedback(phase, error)
        time = step * model.opt.timestep
        data.xfrc_applied[pelvis, axis] = force if start <= time < stop else 0.
        data.ctrl[:] = command.nominal(phase, micro) + correction
        mujoco.mj_step(model, data)
        bodies = set()
        for impact in data.contact[:data.ncon]:
            if impact.efc_address >= 0 and floor in impact.geom:
                other = impact.geom[1] if impact.geom[0] == floor else impact.geom[0]
                bodies.add(model.geom_bodyid[other])
        contact.append([*(foot in bodies for foot in foot_ids), bool(bodies.difference(foot_ids))])
        poses.append(data.qpos.copy())
        speeds.append(data.qvel.copy())
        controls.append(data.ctrl.copy())
        torques.append(data.actuator_force.copy())
        corrections.append(correction)
    return dict(qpos=np.asarray(poses), qvel=np.asarray(speeds), joint_target_rad=np.asarray(controls),
                torque_nm=np.asarray(torques), floor_contact=np.asarray(contact),
                feedback_rad=np.asarray(corrections), reference=reference, reference_fps=FPS,
                dt=model.opt.timestep)


class Teacher:
    def __init__(self, arrays, open_loop):
        self.command = arrays["command"]
        self.gain = arrays["gain"]
        self.open_loop = open_loop

    def nominal(self, phase, micro):
        return self.command[phase * BLOCK_STEPS + micro]

    def feedback(self, phase, error):
        if self.open_loop:
            return np.zeros_like(self.command[0])
        return np.clip(-self.gain[phase] @ error, -.30, .30)


def evaluate(source, output, policy, cases, open_loop):
    model = plant()
    output.mkdir(parents=True, exist_ok=True)
    with np.load(source) as arrays:
        if policy == "teacher":
            control = Teacher(arrays, open_loop)
        else:
            from q1_bear_policy import TrainedController

            control = TrainedController(arrays, open_loop)
        position, velocity, reference = arrays["position"], arrays["velocity"], arrays["reference"]
        for case in cases:
            result = replay(model, position, velocity, reference, len(position) * BLOCK_STEPS, control, case)
            start, stop, axis, force = PUSH_CASES[case]
            summary = {"case": case, "applied_push_n": force, "push_axis": "xy"[axis],
                       "push_start_s": start, "push_end_s": stop, "feedback_hz": 50,
                       "physical_steps": len(result["qvel"]), "open_loop": open_loop,
                       "feedback_rms_rad": float(np.sqrt(np.mean(result["feedback_rad"]**2)))}
            summarize(model, result, summary)
            path = output / f"{policy}-{case}{'-open-loop' if open_loop else ''}"
            np.savez_compressed(path.with_suffix(".npz"), **result)
            path.with_name(path.name + "-physics.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
            print(json.dumps(summary), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    stage = parser.add_subparsers(dest="stage", required=True)
    collect = stage.add_parser("prepare")
    collect.add_argument("trace", type=Path)
    collect.add_argument("output", type=Path)
    verify = stage.add_parser("evaluate")
    verify.add_argument("model", type=Path)
    verify.add_argument("output", type=Path)
    verify.add_argument("--policy", choices=("teacher", "student"), default="student")
    verify.add_argument("--cases", nargs="+", choices=list(PUSH_CASES), default=list(PUSH_CASES))
    verify.add_argument("--open-loop", action="store_true")
    args = parser.parse_args()
    if args.stage == "prepare":
        prepare(args.trace, args.output)
    else:
        evaluate(args.model, args.output, args.policy, args.cases, args.open_loop)


if __name__ == "__main__":
    main()
