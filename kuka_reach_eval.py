"""
KUKA iiwa 14 reaching: simulation, sensor logging and evaluation in MuJoCo.

What it does
  1. Loads DeepMind's official KUKA iiwa 14 model (downloads it on first run).
  2. Picks random target points in front of the robot.
  3. Solves inverse kinematics (damped least squares) to get joint angles.
  4. Sends those angles to the joint motors and simulates 2 seconds.
  5. Logs joint angles and end-effector position every 10 ms to CSV.
  6. Evaluates every trial: final error, success (< 1 cm), time to reach.
  7. Saves the sensor log, per-trial results and plots to results/.

Run
  pip install mujoco pandas matplotlib
  python kuka_reach_eval.py                 # 100 trials, headless
  python kuka_reach_eval.py --view          # watch the arm move
  python kuka_reach_eval.py --gravity-comp  # cancel gravity sag
  python kuka_reach_eval.py --noise 0.002   # add 2 mm sensor noise
"""
import argparse
import os
import time
import urllib.request

import mujoco
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MODEL_DIR = "kuka_iiwa_14"
BASE_URL = ("https://raw.githubusercontent.com/google-deepmind/"
            "mujoco_menagerie/main/kuka_iiwa_14/")
MESHES = ["band.obj", "kuka.obj", "link_0.obj", "link_1.obj", "link_2_grey.obj",
          "link_2_orange.obj", "link_3.obj", "link_4_grey.obj", "link_4_orange.obj",
          "link_5.obj", "link_6_grey.obj", "link_6_orange.obj", "link_7.obj"]

SUCCESS_TOL = 0.01      # 1 cm
SIM_SECONDS = 2.0
LOG_EVERY = 0.01        # log every 10 ms


def download_model():
    """Fetch the model files once, so the script runs anywhere."""
    os.makedirs(os.path.join(MODEL_DIR, "assets"), exist_ok=True)
    files = ["iiwa14.xml", "scene.xml"] + ["assets/" + m for m in MESHES]
    for f in files:
        path = os.path.join(MODEL_DIR, f)
        if not os.path.exists(path):
            print("downloading", f)
            urllib.request.urlretrieve(BASE_URL + f, path)


def solve_ik(model, target, site_id, q_start, iters=300, damping=0.05):
    """Damped least-squares IK: nudge joint angles until the
    end-effector reaches the target (or we run out of iterations)."""
    d = mujoco.MjData(model)
    d.qpos[:] = q_start
    jacp = np.zeros((3, model.nv))
    lo, hi = model.jnt_range[:, 0], model.jnt_range[:, 1]
    for _ in range(iters):
        mujoco.mj_kinematics(model, d)
        mujoco.mj_comPos(model, d)
        err = target - d.site_xpos[site_id]
        if np.linalg.norm(err) < 1e-4:
            break
        mujoco.mj_jacSite(model, d, jacp, None, site_id)
        J = jacp
        dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(3), err)
        d.qpos[:] = np.clip(d.qpos + dq, lo, hi)   # respect joint limits
    mujoco.mj_kinematics(model, d)
    return d.qpos.copy(), float(np.linalg.norm(target - d.site_xpos[site_id]))


def random_target(rng):
    """Targets in a box in front of the robot. Some lie beyond its
    reach on purpose, so we can see where it fails."""
    return np.array([rng.uniform(0.2, 0.9),
                     rng.uniform(-0.6, 0.6),
                     rng.uniform(0.1, 1.1)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=100)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--noise", type=float, default=0.0,
                    help="std dev of simulated sensor noise on position (m)")
    ap.add_argument("--view", action="store_true", help="open the 3D viewer")
    ap.add_argument("--gravity-comp", action="store_true",
                    help="cancel gravity on the joints (fixes the sag)")
    args = ap.parse_args()

    os.makedirs("results", exist_ok=True)
    tag = "gravcomp" if args.gravity_comp else "baseline"
    if args.noise > 0:
        tag += f"_noise{args.noise*1000:g}mm"
    download_model()
    model = mujoco.MjModel.from_xml_path(os.path.join(MODEL_DIR, "scene.xml"))
    data = mujoco.MjData(model)
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "attachment_site")
    home = model.key("home").id
    # Measure the arm's reach from its own geometry: straighten every joint
    # and take the distance from the shoulder (joint 2) to the end-effector.
    probe = mujoco.MjData(model)
    mujoco.mj_forward(model, probe)              # all joints at zero = straight up
    shoulder = probe.xanchor[model.joint("joint2").id].copy()
    max_reach = float(np.linalg.norm(probe.site_xpos[site_id] - shoulder))
    rng = np.random.default_rng(args.seed)            # targets
    noise_rng = np.random.default_rng(args.seed + 1)  # sensor noise (separate,
                                                      # so every run gets the same targets)
    steps = int(SIM_SECONDS / model.opt.timestep)
    log_stride = max(1, int(LOG_EVERY / model.opt.timestep))

    viewer = None
    if args.view:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(model, data)

    log_rows, trial_rows = [], []
    for trial in range(args.trials):
        target = random_target(rng)
        mujoco.mj_resetDataKeyframe(model, data, home)
        mujoco.mj_forward(model, data)

        q_goal, ik_residual = solve_ik(model, target, site_id, data.qpos.copy())
        data.ctrl[:] = q_goal                  # position-controlled motors

        reach_time = None
        for k in range(steps):
            if args.gravity_comp:
                # Motors behave like springs, so gravity makes the arm droop.
                # Applying the gravity torque as a feed-forward cancels it.
                data.qfrc_applied[:] = data.qfrc_bias
            mujoco.mj_step(model, data)
            ee = data.site_xpos[site_id].copy()
            if args.noise > 0:                  # simulate a noisy sensor
                ee += noise_rng.normal(0, args.noise, 3)
            err = float(np.linalg.norm(target - ee))
            if reach_time is None and err < SUCCESS_TOL:
                reach_time = data.time
            if k % log_stride == 0:             # sensor log
                log_rows.append([trial, round(data.time, 4), *data.qpos[:7],
                                 *ee, err])
            if viewer is not None:
                viewer.sync()
                time.sleep(model.opt.timestep)

        final_err = err
        joint_lag = np.abs(data.ctrl - data.qpos[:7])   # command vs actual angle
        trial_rows.append({
            "trial": trial,
            "target_x": target[0], "target_y": target[1], "target_z": target[2],
            "dist_from_shoulder": float(np.linalg.norm(target - shoulder)),
            "ik_residual_m": ik_residual,
            "final_error_m": final_err,
            "success": final_err < SUCCESS_TOL,
            "time_to_reach_s": reach_time,
            "max_joint_lag_rad": float(joint_lag.max()),
        })

    if viewer is not None:
        viewer.close()

    # ---------- save the sensor log and the per-trial summary ----------
    cols = (["trial", "t"] + [f"q{i}" for i in range(1, 8)] +
            ["ee_x", "ee_y", "ee_z", "error_m"])
    pd.DataFrame(log_rows, columns=cols).to_csv(f"results/sensor_log_{tag}.csv", index=False)
    trials = pd.DataFrame(trial_rows)
    trials.to_csv(f"results/trial_results_{tag}.csv", index=False)

    # ---------- evaluation ----------
    ok = trials[trials.success]
    print(f"[{tag}]")
    print(f"Trials: {len(trials)}  |  success (< 1 cm): {trials.success.mean():.0%}")
    print(f"Median final error: {trials.final_error_m.median()*1000:.1f} mm")
    if len(ok):
        print(f"Median time to reach (successful): {ok.time_to_reach_s.median():.2f} s")
    reach = trials.dist_from_shoulder <= max_reach + SUCCESS_TOL  # within 1 cm of reach counts
    print(f"Arm reach (measured): {max_reach:.3f} m")
    r = trials[trials.dist_from_shoulder <= max_reach + SUCCESS_TOL]
    print(f"Diagnosis on reachable targets: median IK error "
          f"{r.ik_residual_m.median()*1000:.2f} mm, median joint lag "
          f"{r.max_joint_lag_rad.median():.4f} rad")
    print(f"Success on reachable targets: {trials[reach].success.mean():.0%} "
          f"({reach.sum()} trials)")
    print(f"Success on unreachable targets: {trials[~reach].success.mean():.0%} "
          f"({(~reach).sum()} trials)")

    # ---------- plots ----------
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    c = trials.success.map({True: "tab:green", False: "tab:red"})
    ax[0].scatter(trials.dist_from_shoulder, trials.final_error_m * 1000, c=c, s=18)
    ax[0].axhline(SUCCESS_TOL * 1000, ls="--", c="grey")
    ax[0].axvline(max_reach, ls=":", c="black")
    ax[0].set_yscale("log")
    ax[0].set_xlabel("target distance from shoulder (m)")
    ax[0].set_ylabel("final error (mm, log scale)")
    ax[0].set_title("Where the arm fails")
    if len(ok):
        ax[1].hist(ok.time_to_reach_s, bins=20, color="tab:blue")
    ax[1].set_xlabel("time to reach within 1 cm (s)")
    ax[1].set_ylabel("trials")
    ax[1].yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    ax[1].set_title("How fast it gets there")
    fig.tight_layout()
    fig.suptitle(f"KUKA iiwa 14 reaching: {tag}")
    fig.tight_layout()
    fig.savefig(f"results/evaluation_{tag}.png", dpi=150)
    print(f"Saved to results/: sensor_log_{tag}.csv, trial_results_{tag}.csv, evaluation_{tag}.png")


if __name__ == "__main__":
    main()
