"""Vectorized Q1 dance physics and observations shared with Actor playback."""

from pathlib import Path

import mujoco
import numpy as np
import torch
from tensordict import TensorDict


PHYSICS_DT = .002
ACTION_SCALE = .12
ACTION_LIMIT = .30
SOLE_CENTER = (.0225, 0., -.0411)
SIDES = ("left", "right")
STATE_DIM = 56


def motor_setup(model):
    # The actuator order and gains are the verified teacher's Q1 setup.
    kp = np.r_[np.tile([70., 65., 45., 80., 60., 50.], 2), 80., 54., np.repeat(35., 8)]
    kd = np.r_[np.tile([3., 2.8, 1.5, 3., 2.4, 1.8], 2), 3.5, 2., np.repeat(1.3, 8)]
    expected = [f"motor_{side}_{joint}" for side in SIDES
                for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
    expected += ["motor_waist_roll", "motor_waist_yaw"]
    expected += [f"motor_{side}_{joint}" for side in SIDES
                 for joint in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")]
    if [model.actuator(i).name for i in range(model.nu)] != expected:
        raise ValueError("Unexpected Q1 motor order")
    model.opt.timestep = PHYSICS_DT
    model.actuator_forcerange[:] = model.actuator_ctrlrange
    model.actuator_forcelimited[:] = True
    model.actuator_ctrllimited[:] = False
    model.actuator_biastype[:] = mujoco.mjtBias.mjBIAS_AFFINE
    model.actuator_gainprm[:, 0] = kp
    model.actuator_biasprm[:, 1] = -kp
    model.actuator_biasprm[:, 2] = -kd
    return model


def configure_q1(path: Path):
    return motor_setup(mujoco.MjModel.from_xml_path(str(path)))


def phase_features(count, device):
    phase = torch.linspace(0., 1., count, device=device)
    modes = torch.arange(1., 17., device=device)
    angles = phase[:, None] * modes * (2. * np.pi)
    return torch.cat((phase[:, None], angles.sin(), angles.cos()), dim=-1)


def state_error(positions, velocities, target_pos, target_vel):
    ref, actual = target_pos[..., 3:7], positions[..., 3:7]
    real = (ref * actual).sum(dim=-1, keepdim=True)
    imaginary = (ref[..., :1] * actual[..., 1:] - actual[..., :1] * ref[..., 1:]
                 - torch.cross(ref[..., 1:], actual[..., 1:], dim=-1))
    length = torch.linalg.vector_norm(imaginary, dim=-1, keepdim=True)
    rotation_error = (2. * torch.atan2(length, real.abs()) / length.clamp_min(1.e-8)) * imaginary
    rotation_error = torch.where(real >= 0., rotation_error, -rotation_error)
    return torch.cat((positions[..., :3] - target_pos[..., :3], rotation_error,
                      positions[..., 7:] - target_pos[..., 7:], velocities - target_vel), dim=-1)


def add_phase(error, phases, features):
    return TensorDict({"policy": torch.cat((error, features[phases]), dim=-1)}, [len(phases)])


class Q1BearEnv:
    def __init__(self, model_path, motion_path, world_count, device, seed, backend="warp", workers=12):
        self.cfg = {"seed": seed, "num_envs": world_count, "physics_dt": PHYSICS_DT,
                    "physics_backend": backend, "physics_workers": workers if backend == "native" else 0}
        self.device = device
        self.num_envs = world_count
        self.num_actions = 22
        self.backend = backend
        self.generator = torch.Generator(device=device).manual_seed(seed)
        with np.load(motion_path) as motion:
            self.positions, self.velocities, self.commands, self.feet, self.wrists, self.human_gap, self.scale = (
                torch.as_tensor(motion[key], device=device, dtype=torch.float32) for key in
                ("positions", "velocities", "targets", "feet", "wrists", "human_gap", "error_scale")
            )
            self.clap = (torch.as_tensor(motion["clap_weight"], device=device, dtype=torch.float32)
                         if "clap_weight" in motion else None)
        self.steps = self.commands.shape[1]
        self.length = len(self.commands)
        self.max_episode_length = self.length
        self.features = phase_features(self.length, device)
        self.phase = torch.zeros(world_count, device=device, dtype=torch.long)
        self.episode_length_buf = torch.zeros_like(self.phase)
        self.push_phase = torch.zeros_like(self.phase)
        self.push = torch.zeros((world_count, 2), device=device)
        self.last_action = torch.zeros((world_count, self.num_actions), device=device)
        self.targets = torch.zeros((world_count, self.steps, self.num_actions), device=device)
        if backend == "native":
            self.init_native(model_path, workers)
        else:
            if self.clap is not None:
                raise ValueError("Use the native backend for the palm contact reward")
            self.init_warp(model_path)

    def init_native(self, model_path, workers):
        from mujoco.rollout import Rollout

        spec = mujoco.MjSpec.from_file(str(model_path))
        for side in SIDES:
            boot = spec.body(f"{side}_ankle_roll_link")
            site = boot.add_site(name=f"{side}_learning_sole", pos=SOLE_CENTER, size=[.001, .001, .001])
            spec.add_sensor(name=f"{side}_sole_position", type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
                            objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site.name)
        for side in SIDES:
            spec.add_sensor(name=f"{side}_wrist_position", type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
                            objtype=mujoco.mjtObj.mjOBJ_XBODY, objname=f"{side}_wrist_yaw_link")
        if self.clap is not None:
            for side in SIDES:
                spec.body(f"{side}_wrist_yaw_link").geoms[0].name = f"{side}_ppo_palm"
            spec.add_sensor(name="ppo_palm_gap", type=mujoco.mjtSensor.mjSENS_GEOMDIST,
                            objtype=mujoco.mjtObj.mjOBJ_GEOM, objname="left_ppo_palm",
                            reftype=mujoco.mjtObj.mjOBJ_GEOM, refname="right_ppo_palm", cutoff=.45)
        model = motor_setup(spec.compile())
        self.native_body_start = model.sensor("left_sole_position").adr[0]
        self.native_palm_distance = model.sensor("ppo_palm_gap").adr[0] if self.clap is not None else None
        self.native_rollout = Rollout(nthread=workers)
        self.native_models = [model] * self.num_envs
        self.native_workspaces = [mujoco.MjData(model) for _ in range(workers)]
        self.native_spec = int(mujoco.mjtState.mjSTATE_CTRL | mujoco.mjtState.mjSTATE_XFRC_APPLIED)
        self.native_state = np.zeros((self.num_envs, 1 + model.nq + model.nv))
        nsteps = self.steps + 1
        self.native_next = np.empty((self.num_envs, nsteps, self.native_state.shape[1]))
        self.native_sensors = np.empty((self.num_envs, nsteps, model.nsensordata))
        self.native_control = np.zeros((self.num_envs, nsteps, model.nu + 6 * model.nbody))
        self.native_force_index = model.nu + 6 * model.body("pelvis").id
        self.qpos = torch.zeros((self.num_envs, model.nq), device=self.device)
        self.qvel = torch.zeros((self.num_envs, model.nv), device=self.device)
        self.reset(torch.ones(self.num_envs, device=self.device, dtype=torch.bool))

    def init_warp(self, model_path):
        import mujoco_warp as mjw
        import warp as wp

        self.wp, self.mjw = wp, mjw
        world_count, device = self.num_envs, self.device
        wp.init()
        self.stream = wp.stream_from_torch(torch.cuda.current_stream(device))
        model = configure_q1(model_path)
        self.foot_ids = [model.body(f"{side}_ankle_roll_link").id for side in SIDES]
        self.wrist_ids = [model.body(f"{side}_wrist_yaw_link").id for side in SIDES]
        self.pelvis = model.body("pelvis").id
        self.sole_offset = torch.tensor(SOLE_CENTER, device=device)

        @wp.kernel
        def set_control(target: wp.array3d(dtype=wp.float32), micro: int, control: wp.array2d(dtype=wp.float32)):
            world, joint = wp.tid()
            control[world, joint] = target[world, micro, joint]

        with wp.ScopedStream(self.stream):
            self.model = mjw.put_model(model)
            self.data = mjw.make_data(model, nworld=world_count, nconmax=32, nccdmax=48, njmax=96)
            self.qpos = wp.to_torch(self.data.qpos)
            self.qvel = wp.to_torch(self.data.qvel)
            self.xpos = wp.to_torch(self.data.xpos)
            self.xmat = wp.to_torch(self.data.xmat).reshape(world_count, model.nbody, 3, 3)
            self.force = wp.to_torch(self.data.xfrc_applied)
            target_view = wp.from_torch(self.targets, dtype=wp.float32)
            self.reset(torch.ones(world_count, device=device, dtype=torch.bool))
            wp.launch(set_control, dim=(world_count, self.num_actions), inputs=[target_view, 0, self.data.ctrl])
            mjw.step(self.model, self.data)
            mjw.kinematics(self.model, self.data)
            with wp.ScopedCapture() as capture:
                for micro in range(self.steps):
                    wp.launch(set_control, dim=(world_count, self.num_actions),
                              inputs=[target_view, micro, self.data.ctrl])
                    mjw.step(self.model, self.data)
                mjw.kinematics(self.model, self.data)
            self.graph = capture.graph
            self.reset(torch.ones(world_count, device=device, dtype=torch.bool))

    def reset(self, mask):
        count = int(mask.sum().item())
        phases = torch.randint(self.length - 12, (count,), generator=self.generator, device=self.device)
        draw = torch.rand(count, generator=self.generator, device=self.device)
        phases = torch.where(draw < .20, 0, phases)
        noise = torch.randn((count, 3), generator=self.generator, device=self.device)
        base_noise = torch.randn((count, 3), generator=self.generator, device=self.device)
        if self.backend == "warp":
            self.mjw.reset_data(self.model, self.data, self.wp.from_torch(mask, dtype=self.wp.bool))
        self.phase[mask] = phases
        self.qpos[mask] = self.positions[phases]
        self.qvel[mask] = self.velocities[phases]
        self.qpos[mask, :3] += noise * torch.tensor([.003, .004, .001], device=self.device)
        self.qvel[mask, :3] += base_noise * .045
        self.episode_length_buf[mask] = 0
        self.last_action[mask] = 0.
        self.push_phase[mask] = phases + torch.randint(12, 155, (count,), generator=self.generator, device=self.device)
        self.push[mask] = torch.randn((count, 2), generator=self.generator, device=self.device).clamp(-2., 2.) * 4.
        if self.backend == "native":
            selected = mask.cpu().numpy()
            self.native_state[selected, 0] = 0.
            self.native_state[selected, 1:30] = self.qpos[mask].cpu().numpy()
            self.native_state[selected, 30:] = self.qvel[mask].cpu().numpy()

    def get_observations(self):
        error = state_error(self.qpos, self.qvel, self.positions[self.phase], self.velocities[self.phase])
        return add_phase((error / self.scale).clamp(-8., 8.), self.phase, self.features)

    def step(self, actions):
        correction = (actions * ACTION_SCALE).clamp(-ACTION_LIMIT, ACTION_LIMIT)
        self.targets.copy_(self.commands[self.phase] + correction[:, None, :])
        push_age = self.phase - self.push_phase
        force = self.push * ((push_age >= 0) & (push_age < 3))[:, None]
        soles, wrists, palm_gap = self.advance(force)
        self.phase += 1
        self.episode_length_buf += 1
        price, log = self.reward(correction, soles, wrists)
        if self.clap is not None:
            near = self.clap[self.phase]
            price += near * (2.5 * torch.exp(-palm_gap.clamp_min(0.).square() / .018**2)
                             + .45 * (palm_gap <= 0.))
            log["Physics/clap_match"] = near * (palm_gap <= 0.)
        end = self.phase >= self.length
        upright = 1. - 2. * self.qpos[:, 4:6].square().sum(dim=1)
        fall = (self.qpos[:, 2] < .24) | (upright < .5)
        done = end | fall
        price = price - fall * 3.
        self.last_action.copy_(correction)
        if done.any():
            if self.backend == "native":
                self.reset(done)
            else:
                with self.wp.ScopedStream(self.stream):
                    self.reset(done)
        log["Physics/fall"] = fall.float()
        return self.get_observations(), price, done.long(), {"time_outs": end & ~fall, "log": log}

    def advance(self, force):
        if self.backend == "native":
            control = self.native_control
            control[:, :-1, :self.num_actions] = self.targets.cpu().numpy()
            control[:, -1, :self.num_actions] = control[:, -2, :self.num_actions]
            index = self.native_force_index
            control[:, :, index:index + 2] = force.cpu().numpy()[:, None, :]
            self.native_rollout.rollout(self.native_models, self.native_workspaces, self.native_state, control,
                                        control_spec=self.native_spec, skip_checks=True, nstep=self.steps + 1,
                                        state=self.native_next, sensordata=self.native_sensors)
            # The extra step reads sensors at the final retained state.
            self.native_state[:] = self.native_next[:, -2]
            self.qpos.copy_(torch.from_numpy(self.native_state[:, 1:30]))
            self.qvel.copy_(torch.from_numpy(self.native_state[:, 30:]))
            start = self.native_body_start
            parts = torch.as_tensor(self.native_sensors[:, -1, start:start + 12].copy(),
                                    device=self.device, dtype=torch.float32)
            parts = parts.reshape(self.num_envs, 4, 3)
            palm_gap = None
            if self.native_palm_distance is not None:
                gap = self.native_sensors[:, 1:, self.native_palm_distance].min(axis=1)
                palm_gap = torch.as_tensor(gap, device=self.device, dtype=torch.float32)
            return parts[:, :2], parts[:, 2:], palm_gap
        self.force[:, self.pelvis, :2] = force
        with self.wp.ScopedStream(self.stream):
            self.wp.capture_launch(self.graph)
        soles = self.xpos[:, self.foot_ids] + self.xmat[:, self.foot_ids] @ self.sole_offset
        return soles, self.xpos[:, self.wrist_ids], None

    def reward(self, actions, soles, world_wrists):
        root = self.qpos[:, :3]
        wrists = world_wrists - root[:, None, :]
        target = self.positions[self.phase]
        foot_error = (soles - self.feet[self.phase]).square().sum(dim=-1).mean(dim=-1)
        wrist_error = (wrists - self.wrists[self.phase]).square().sum(dim=-1).mean(dim=-1)
        root_error = (root - target[:, :3]).square().sum(dim=-1)
        root_velocity_error = (self.qvel[:, :3] - self.velocities[self.phase, :3]).square().sum(dim=-1)
        orientation_error = 1. - (self.qpos[:, 3:7] * target[:, 3:7]).sum(dim=1).square().clamp_max(1.)
        human_gap = self.human_gap[self.phase]
        gap = soles[:, 0, 1] - soles[:, 1, 1]
        cross = (human_gap < 0.).float()
        cross_error = (gap - human_gap).square()
        change = (actions - self.last_action).square().mean(dim=-1)
        reward = (1.4 * torch.exp(-foot_error / .045**2)
                  + .65 * torch.exp(-wrist_error / .09**2)
                  + .9 * torch.exp(-root_error / .045**2)
                  + .35 * torch.exp(-root_velocity_error / .36**2)
                  + .4 * torch.exp(-orientation_error / .04)
                  + 1.2 * cross * torch.exp(-cross_error / .04**2)
                  - 4. * change - 2. * actions.square().mean(dim=-1))
        return reward, {"Physics/sole_error_m": foot_error.sqrt(), "Physics/root_error_m": root_error.sqrt(),
                        "Physics/missed_cross": cross * (gap >= 0.).float()}
