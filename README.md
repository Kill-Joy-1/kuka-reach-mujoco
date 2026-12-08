# KUKA iiwa 14 Reaching in MuJoCo: Simulation, Sensor Logging and Evaluation

A simulated KUKA robot arm is sent to 100 random target points. The project
solves inverse kinematics, drives the joint motors, logs sensor data every
10 ms, and evaluates how accurately and how quickly the arm reaches each target.
It then diagnoses why the arm misses, fixes it, and tests how it holds up with a
noisy sensor.

## Results (100 random targets, seed 42)

| Run | Success on reachable targets | Median final error | Median time to reach |
|---|---|---|---|
| Baseline (position motors only) | 13% | 23.7 mm | 0.41 s |
| With gravity compensation | **100%** | **< 0.1 mm** | 0.34 s |
| Gravity compensation + 2 mm sensor noise | 99% | 3.6 mm* | 0.32 s |

Success means ending within 1 cm of the target. 89 of the 100 targets were
within the arm's reach; the other 11 failed in every run, as they should.
\*Error as seen through the noisy sensor.

| Baseline | With gravity compensation |
|---|---|
| ![baseline](results/evaluation_baseline.png) | ![gravity compensation](results/evaluation_gravcomp.png) |

## Sensor noise sweep (my own experiment)

With gravity compensation on, I added random noise to the measured gripper
position (standard deviation per axis) while keeping the same 100 targets.
The arm itself was perfect in every run (joint lag 0.0000 rad, IK error
0.04 mm), so every drop in success comes from the measurement, not the robot.

| Sensor noise (per axis) | Success on reachable targets | Median measured error |
|---|---|---|
| 0 mm | 100% | < 0.1 mm |
| 2 mm | 99% | 3.6 mm |
| 4 mm | 85% | 7.1 mm |
| 6 mm | 48% | 10.6 mm |
| 8 mm | 29% | 14.2 mm |
| 10 mm | 18% | 17.1 mm |

**Finding:** with a 1 cm success threshold, the evaluation is reliable up to
about 2 mm of noise and breaks at about 6 mm. There, the median measured error
(10.6 mm) crosses the threshold, so about half of near-perfect reaches are
misjudged as failures. With a noisier sensor, average several final readings
before judging success: averaging N readings cuts noise by a factor of √N.

## What I found

### 1. The arm sagged under gravity

In the baseline run the arm hit only 13% of reachable targets. Two numbers
separated the possible causes:

- **Inverse kinematics error: 0.04 mm.** The joint angles being commanded were correct.
- **Joint lag: about 0.025 rad.** The joints never quite reached those angles.

The arm's motors are position servos that act like springs
(torque = 2000 × angle error − 200 × joint speed). A spring only pushes back
when it is stretched, so holding the arm up against gravity needs a constant
angle error. At the home pose, gravity puts about 57 Nm on joint 2:
57 ÷ 2000 ≈ 0.029 rad of sag, which is roughly 1.7 cm at the gripper.

**Fix:** gravity compensation. MuJoCo computes the gravity torque on every
joint (`qfrc_bias`), and the script applies it directly
(`data.qfrc_applied = data.qfrc_bias`), so the motors only correct real errors.
Success rose to 100% of reachable targets.

### 2. A reference-point bug in the arm's reach

The arm's datasheet gives an 820 mm reach. Labelling targets with that number
produced an impossible result: 69% of "unreachable" targets were hit. The
datasheet measures reach between different reference points from the ones in
this code (shoulder joint to tool point). The script now measures reach from
the model itself, by straightening every joint and taking the distance:
**0.946 m**. Success on unreachable targets is reported as its own line and
must always read 0%.

## How it works

1. **Load the robot.** DeepMind's official KUKA iiwa 14 model from
   [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
   (downloaded automatically on first run). Seven joints, each with a
   position-controlled motor.
2. **Pick a target.** A random point in a box in front of the robot. Some lie
   beyond its reach on purpose, to check that failures are detected correctly.
3. **Inverse kinematics (damped least squares).** Repeatedly nudge the joint
   angles to shrink the gap between the gripper point and the target:
   `dq = Jᵀ (J Jᵀ + λ² I)⁻¹ e`, where `J` is the Jacobian and `e` the position
   error. Damping (`λ`) keeps steps stable when the arm is fully stretched.
   Joint limits are respected at every step.
4. **Control.** Send the joint angles to the motors (`data.ctrl`) and simulate
   2 seconds at 2 ms per step.
5. **Sensor logging.** Every 10 ms, record time, all 7 joint angles, the gripper
   position and the error. Optional Gaussian noise simulates an imperfect sensor.
6. **Evaluation.** For every trial: final error, success (< 1 cm), time to
   reach, inverse kinematics error and joint lag. Then plots.

## Run it

```bash
pip install -r requirements.txt
python kuka_reach_eval.py                                # baseline
python kuka_reach_eval.py --gravity-comp                 # with the fix
python kuka_reach_eval.py --gravity-comp --noise 0.002   # 2 mm sensor noise
python kuka_reach_eval.py --gravity-comp --view          # watch it (macOS: use mjpython)
```

Options: `--trials` (default 100), `--seed` (default 42), `--noise` (metres).

Noise sweep: run `--gravity-comp --noise` with 0.002, 0.004, 0.006, 0.008 and 0.01.

## Output files (in `results/`)

| File | Contents |
|---|---|
| `sensor_log_<run>.csv` | Every 10 ms: trial, time, joint angles q1–q7, gripper x/y/z, error |
| `trial_results_<run>.csv` | One row per trial: target, distance, IK error, final error, success, time to reach, joint lag |
| `evaluation_<run>.png` | Final error vs distance from the shoulder, and time-to-reach histogram |

The per-step sensor logs are about 4.5 MB each, so they are not committed;
run the script to regenerate them.

## Next steps

- Average the final sensor readings so success judgments survive noisy sensors.
- Add orientation targets, not just position.
- Simulate sensor delay as well as noise.
- Add obstacles so the arm has to plan around them.

## Credits

Robot model: [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie),
Google DeepMind. Built with AI-assisted coding.

Author: Polisetty Lakshmi Narasimha Mukesh, IIT (ISM) Dhanbad