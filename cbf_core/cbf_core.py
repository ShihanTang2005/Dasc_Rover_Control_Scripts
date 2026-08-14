#!/usr/bin/env python3

import math
from dataclasses import dataclass

import cvxpy as cp
import numpy as np

from typing import Optional


@dataclass
class CbfQpResult:
    v: float
    omega: float
    h_min: float
    closest_obstacle: Optional[str]
    status: str

# for reducing the abs value of the calculated ref v, while keeping the same direction
def _clip_norm(vec, max_norm):
    vec = np.asarray(vec, dtype=np.float64).reshape(2)
    norm = float(np.linalg.norm(vec))
    if norm > max_norm and norm > 1e-9:
        vec = vec * (max_norm / norm)
    return vec

# core function
def solve_unicycle_cbf_qp(
    robot_pos,
    robot_yaw,
    goal_pos,
    obstacles,
    robot_radius,
    safety_margin,
    lookahead,
    cbf_alpha,
    v_min,
    v_max,
    omega_max,
    k_v,
):
    """
    Unicycle lookahead CBF-QP.

    robot_pos: (x, y)
    robot_yaw: theta, rad
    goal_pos: (goal_x, goal_y)

    obstacles:
      [
        {
          "pos": (ox, oy),
          "vel": (ovx, ovy),   # optional, default static
          "radius": 0.25,
          "name": "obs1",      # optional
        },
      ]

    returns:
      CbfQpResult(v, omega, h_min, closest_obstacle, status)
    """

    p = np.asarray(robot_pos, dtype=np.float64).reshape(2)
    goal = np.asarray(goal_pos, dtype=np.float64).reshape(2)

    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)

    # Why we need a lookahead point: because our rover can't move sideways,
    # so we need a point in front of it to evaluate safety and apply control.

    # Lookahead point velocity:
    # p_L_dot = J(theta) @ [v, omega]
    # p_L = p + lookahead * [cos(theta), sin(theta)] under world frame x and y, theta is the yaw
    # or p_L_x = x + L cosθ
    # p_L_y = y + L sinθ
    # so we take derivative of p_L, and we get J(theta) as below, which maps unicycle control [v, omega] to lookahead point velocity:
    J = np.array(
        [
            [c, -lookahead * s],
            [s,  lookahead * c],
        ],
        dtype=np.float64,
    )

    # Lookahead point position:
    p_L = p + lookahead * np.array([c, s], dtype=np.float64)

    # PID/go-to-goal nominal velocity in Cartesian world frame.
    # PID control value. The velocity if there were no obstacles.
    u_nom_xy = k_v * (goal - p)
    u_nom_xy = _clip_norm(u_nom_xy, max(abs(v_min), abs(v_max)))

    u = cp.Variable(2)  # [v, omega]

    constraints = [
        u[0] >= float(v_min),
        u[0] <= float(v_max),
        u[1] >= -float(omega_max),
        u[1] <= float(omega_max),
    ]

    h_min = float("inf")
    closest_name = None

    for i, obs in enumerate(obstacles):
        obs_pos = np.asarray(obs["pos"], dtype=np.float64).reshape(2)
        obs_vel = np.asarray(obs.get("vel", (0.0, 0.0)), dtype=np.float64).reshape(2)
        obs_radius = float(obs["radius"])
        obs_name = str(obs.get("name", f"obstacle_{i}"))

        # Same structure as Xinyi Wang's cbf_qp_node.py:
        # h = ||p_L - p_obs||^2 - R^2
        # R includes lookahead because safety is evaluated at p_L.
        safe_radius = float(robot_radius) + obs_radius + float(safety_margin) + float(lookahead)

        rel = p_L - obs_pos
        h = float(rel @ rel) - safe_radius * safe_radius # judge if the obstacle is in the safety area of the robot.
        # two dot distance derived from dis squared

        # Moving obstacle CBF:
        # 2 rel^T J u >= -alpha h + 2 rel^T v_obs
        constraints.append(
            2.0 * rel @ (J @ u)
            >= -float(cbf_alpha) * h + 2.0 * float(rel @ obs_vel)
        )

        if h < h_min:
            h_min = h
            closest_name = obs_name

    objective = cp.Minimize(cp.sum_squares(J @ u - u_nom_xy))  # Picking the control closest to the nominal go-to-goal velocity
    # the judging metric is the difference between the actual lookahead point velocity (J @ u) and the nominal go-to-goal velocity (u_nom_xy), we want to minimize this difference
    problem = cp.Problem(objective, constraints)
    
    try:
        problem.solve(solver=cp.OSQP, warm_start=True)
    except Exception as exc:
        raise RuntimeError(f"CBF-QP solve raised: {exc}") from exc

    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or u.value is None:
        raise RuntimeError(f"CBF-QP failed: status={problem.status}")

    u_sol = np.asarray(u.value, dtype=np.float64).reshape(2)

    return CbfQpResult(
        v=float(u_sol[0]),
        omega=float(u_sol[1]),
        h_min=float(h_min),
        closest_obstacle=closest_name,
        status=str(problem.status),
    )