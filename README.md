# 3-DOF Robotic Arm: Kinematics and Pick-and-Place Path Trace

Simulation of a 3-joint (R-R-R) robotic arm in MATLAB. The arm uses forward and inverse kinematics to follow a smooth pick-and-place path in 3D space, with built-in safety checks.

## What it does

- **Forward kinematics (FK):** joint angles to hand position.
- **Inverse kinematics (IK):** target position to joint angles (closed form, elbow-up). Targets outside the arm's reach are detected and rejected.
- **Path planning:** 8 waypoints (home, above pick, pick, lift, above drop, drop, retreat, home) joined with quintic (5th-order) profiles, so each joint starts and stops with zero velocity and zero acceleration.
- **Gripper state:** closes at the pick point and opens at the drop point.
- **Safety checks:** joint limits, floor clearance, singularity, base-axis and joint-speed limits.

## Arm geometry

| Joint | Motion |
|---|---|
| q1 (base) | rotation about the vertical axis |
| q2 (shoulder) | pitch of the upper arm |
| q3 (elbow) | pitch of the forearm |

Link lengths: base height L1 = 0.30 m, upper arm L2 = 0.40 m, forearm L3 = 0.30 m.

### Forward kinematics

```
r = L2*cos(q2) + L3*cos(q2 + q3)
z = L1 + L2*sin(q2) + L3*sin(q2 + q3)
x = r*cos(q1)        y = r*sin(q1)
```

### Inverse kinematics

```
q1 = atan2(y, x)
r  = sqrt(x^2 + y^2)          s = z - L1
D  = (r^2 + s^2 - L2^2 - L3^2) / (2*L2*L3)      (target unreachable if |D| > 1)
q3 = atan2(-sqrt(1 - D^2), D)                   (elbow up)
q2 = atan2(s, r) - atan2(L3*sin(q3), L2 + L3*cos(q3))
```

## Results

Path duration: 10.5 s. Safety report from the final run:

| Check | Result | Value |
|---|---|---|
| Joint limits | PASS | q1 0.0 to 53.1, q2 42.4 to 77.7, q3 -105.7 to -74.9 deg |
| Floor clearance | PASS | lowest point 0.350 m (needs 0.05 m) |
| Singularity | PASS | min abs(sin q3) = 0.96 (needs 0.17) |
| Base axis | PASS | closest approach 0.35 m (needs 0.05 m) |
| Peak joint speed | PASS | 66.4 deg/s (limit 120 deg/s) |

![Joint trajectories](joint_trajectories.png)

![Pick-and-place path](pick_and_place_path.png)

Demo video: [pick_and_place_demo.mp4](pick_and_place_demo.mp4)

## How to run

1. Open MATLAB (MATLAB Online works; no toolboxes are needed).
2. Run `pick_and_place.m`.
3. The script prints the safety report, saves the two plots as PNG files and then plays the 3D animation.

## Files

| File | Description |
|---|---|
| `pick_and_place.m` | Complete simulation script |
| `joint_trajectories.png` | Joint angles, speeds and gripper state over time |
| `pick_and_place_path.png` | 3D hand path with the arm at home, pick and drop poses |
| `pick_and_place_demo.mp4` | Screen recording of the animation |

## Limitations

- The gripper is shown only as an open/closed state; no object or collision model is simulated.
- Paths are planned in joint space, so the hand follows a curved rather than a straight line between waypoints.
- Only the elbow-up IK solution is used.

## Tools

MATLAB Online, Windows PowerShell, Git and GitHub.
