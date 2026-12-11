#!/usr/bin/env python3
"""Best-effort BURT forearm mating with longitudinal alignment (ROS 1 Noetic).

Designed for the simplified combined2.urdf that includes the fixed frames
`forearm_mate` and `cuff_mate`. This runs ONE motion (not continuous tracking).

Unlike a strict Cartesian pose goal, this samples and locally optimizes allowed
BURT joint angles to get the cradle close to the human forearm while keeping
its *long* axis aligned with the forearm. The U-shaped cradle's longitudinal
axis is the cuff_mate +Z axis; the forearm's elbow-to-wrist axis is the
forearm_mate +Z axis. This is NOT a physical mating or contact constraint.

A MoveIt joint-space plan is required before execution; a candidate with more
than the permitted angular misalignment is rejected even if it is close.

Usage:
  python3 armsync_axis_aligned.py --plan-only
  python3 armsync_axis_aligned.py
  python3 armsync_axis_aligned.py --max-axis-error 20 --restarts 25

Requires ROS 1, moveit_commander, tf, tf2_ros, rospy, and numpy (no SciPy).
"""
import argparse
import math
import sys
import xml.etree.ElementTree as ET

import numpy as np
import rospy
import tf.transformations as tr
import tf2_ros
import moveit_commander

HUMAN_MATE = 'forearm_mate'
CUFF_MATE = 'cuff_mate'
BURT_GROUP = 'Burt'


def as_matrix(stamped):
    t = stamped.transform.translation
    q = stamped.transform.rotation
    T = tr.quaternion_matrix([q.x, q.y, q.z, q.w])
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def matrix_origin(element):
    if element is None:
        return np.eye(4)
    xyz = [float(v) for v in element.get('xyz', '0 0 0').split()]
    rpy = [float(v) for v in element.get('rpy', '0 0 0').split()]
    T = tr.euler_matrix(*rpy, axes='sxyz')
    T[:3, 3] = xyz
    return T


def parse_kinematic_chain(robot_xml, tip_link):
    """Parse the URDF chain from its root to the given tip link."""
    root = ET.fromstring(robot_xml)
    joints_by_child = {}
    links = {link.attrib['name'] for link in root.findall('link')}
    for joint in root.findall('joint'):
        child = joint.find('child').get('link')
        parent = joint.find('parent').get('link')
        jtype = joint.get('type')
        origin = matrix_origin(joint.find('origin'))
        axis_elem = joint.find('axis')
        axis = np.array([float(x) for x in (axis_elem.get('xyz', '1 0 0')
                         if axis_elem is not None else '1 0 0').split()])
        if np.linalg.norm(axis) != 0:
            axis = axis / np.linalg.norm(axis)
        limit_elem = joint.find('limit')
        limits = None
        if limit_elem is not None and jtype in ('revolute', 'prismatic'):
            limits = (float(limit_elem.get('lower')), float(limit_elem.get('upper')))
        joints_by_child[child] = (joint.get('name'), jtype, parent, origin,
                                  axis, limits)
    if tip_link not in links:
        raise ValueError("'{}' is absent from robot_description".format(tip_link))
    chain = []
    link = tip_link
    while link in joints_by_child:
        name, jtype, parent, origin, axis, limits = joints_by_child[link]
        chain.append((name, jtype, origin, axis, limits))
        link = parent
    chain.reverse()
    return link, chain


def fk_mate(T_planning_root, chain, joint_values):
    """Compute mate frame's 4x4 transform using URDF joint origins and axes."""
    T = T_planning_root.copy()
    for name, kind, origin, axis, _ in chain:
        T = T @ origin
        if kind in ('revolute', 'continuous'):
            T = T @ tr.rotation_matrix(joint_values[name], axis)
        elif kind == 'prismatic':
            shift = np.eye(4)
            shift[:3, 3] = axis * joint_values[name]
            T = T @ shift
        elif kind != 'fixed':
            raise ValueError('Unsupported joint type {} in {}'.format(kind, name))
    return T


def angle_axis_error(T_target, T_actual):
    """Rotation vector taking actual orientation toward target orientation."""
    relative = np.eye(4)
    relative[:3, :3] = T_target[:3, :3] @ T_actual[:3, :3].T
    quat = tr.quaternion_from_matrix(relative)
    if quat[3] < 0:
        quat *= -1
    v = quat[:3]
    norm_v = np.linalg.norm(v)
    if norm_v < 1e-12:
        return np.zeros(3)
    angle = 2.0 * math.atan2(norm_v, max(float(quat[3]), 0.0))
    return angle * v / norm_v


def errors(T_target, T_actual):
    position = float(np.linalg.norm(T_target[:3, 3] - T_actual[:3, 3]))
    angular = float(np.linalg.norm(angle_axis_error(T_target, T_actual)))
    return position, angular


def extract_plan(result):
    """MoveIt Commander API differs across Noetic package versions."""
    if isinstance(result, tuple):
        if len(result) < 2:
            return False, None
        ok, traj = bool(result[0]), result[1]
    else:
        traj = result
        ok = traj is not None and bool(traj.joint_trajectory.points)
    return ok and traj is not None and bool(traj.joint_trajectory.points), traj


def optimize(seed, residual, low, high, iterations):
    """Bounded, damped numerical least squares (no SciPy required)."""
    q = np.clip(np.array(seed, dtype=float), low, high)
    damping = 0.01
    r = residual(q)
    cost = float(r @ r)
    for _ in range(iterations):
        jac = np.empty((len(r), len(q)))
        for j in range(len(q)):
            probe = q.copy()
            probe[j] = min(high[j], q[j] + 1.0e-4)
            if probe[j] == q[j]:
                probe[j] = max(low[j], q[j] - 1.0e-4)
            delta = probe[j] - q[j]
            if abs(delta) < 1.0e-12:
                jac[:, j] = 0
            else:
                jac[:, j] = (residual(probe) - r) / delta
        try:
            step = np.linalg.solve(jac.T @ jac + damping * np.eye(len(q)),
                                   -jac.T @ r)
        except np.linalg.LinAlgError:
            break
        if np.linalg.norm(step) < 1e-6:
            break
        step = np.clip(step, -0.45, 0.45)
        improved = False
        for factor in (1.0, 0.5, 0.25, 0.125):
            trial = np.clip(q + factor * step, low, high)
            r_trial = residual(trial)
            trial_cost = float(r_trial @ r_trial)
            if trial_cost < cost - 1e-11:
                q, r, cost = trial, r_trial, trial_cost
                damping = max(damping * 0.8, 0.0001)
                improved = True
                break
        if not improved:
            damping = min(damping * 5.0, 100.0)
            if damping > 50.0:
                break
    return cost, q


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan-only', action='store_true',
                        help='Find a joint-space plan, but do not execute it')
    parser.add_argument('--axis-weight', type=float, default=0.25,
                        help='Weight (metres/radian) for cradle axis alignment (default 0.25)')
    parser.add_argument('--twist-weight', type=float, default=0.012,
                        help='Small secondary preference for matching full frame rotation (default 0.012)')
    parser.add_argument('--max-axis-error', type=float, default=30.0,
                        help='Do not execute a pose with cradle vs forearm axis mismatch above this many degrees (default 30)')
    parser.add_argument('--restarts', type=int, default=24,
                        help='Starting guesses for the nearest-pose search (default 24)')
    parser.add_argument('--iterations', type=int, default=80,
                        help='Maximum local optimization iterations per guess (default 80)')
    parser.add_argument('--seed', type=int, default=7,
                        help='Random seed for reproducibility (default 7)')
    parser.add_argument('--candidates', type=int, default=12,
                        help='Number of aligned configurations to try planning (default 12)')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if (args.axis_weight <= 0 or args.twist_weight < 0 or
            not (0 < args.max_axis_error <= 180) or
            args.restarts < 1 or args.iterations < 1 or args.candidates < 1):
        parser.error('Require positive axis weight and angle limit, nonnegative twist weight, positive counts')

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('burt_best_effort_mating', anonymous=True)
    burt = moveit_commander.MoveGroupCommander(BURT_GROUP)
    planning_frame = burt.get_planning_frame()

    tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
    listener = tf2_ros.TransformListener(tf_buffer)
    try:
        human_tf = tf_buffer.lookup_transform(
            planning_frame, HUMAN_MATE, rospy.Time(0), rospy.Duration(10.0))
    except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException) as exc:
        rospy.logerr('Could not read %s TF: %s', HUMAN_MATE, exc)
        return 1
    target = as_matrix(human_tf)
    try:
        root_name, chain = parse_kinematic_chain(rospy.get_param('/robot_description'), CUFF_MATE)
    except (ET.ParseError, ValueError, KeyError) as exc:
        rospy.logerr('Could not parse URDF mating-frame chain: %s', exc)
        return 1
    if root_name == planning_frame:
        T_planning_root = np.eye(4)
    else:
        try:
            base_tf = tf_buffer.lookup_transform(
                planning_frame, root_name, rospy.Time(0), rospy.Duration(4.0))
            T_planning_root = as_matrix(base_tf)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            rospy.logerr('Could not transform URDF root %s to %s: %s',
                         root_name, planning_frame, exc)
            return 1

    names = burt.get_active_joints()
    active = {name: info for name, kind, orig, axis, info in chain
              if kind in ('revolute', 'prismatic', 'continuous')}
    if set(names) != set(active):
        rospy.logerr('MoveIt group and URDF chain differ: MoveIt=%s, chain=%s',
                     names, list(active))
        return 1
    if any(active[name] is None for name in names):
        rospy.logerr('All active BURT joints need finite URDF limits')
        return 1
    low = np.array([active[name][0] for name in names])
    high = np.array([active[name][1] for name in names])
    current = np.asarray(burt.get_current_joint_values(), dtype=float)
    if len(current) != len(names):
        rospy.logerr('MoveIt returned the wrong number of joint values')
        return 1

    def predict(q):
        return fk_mate(T_planning_root, chain, dict(zip(names, q)))

    def axis_error_rad(pose):
        # Both fixed URDF mating frames have local +Z pointed toward the wrist.
        # Requiring their +Z axes to coincide prevents the cradle from slicing
        # across the arm even when axial twist is unconstrained.
        dot = np.clip(float(np.dot(target[:3, 2], pose[:3, 2])), -1.0, 1.0)
        return math.acos(dot)

    def residual(q):
        pose = predict(q)
        dp = target[:3, 3] - pose[:3, 3]
        # The difference of UNIT axis vectors is about theta for small theta.
        # It also penalizes 180-degree reversals (unlike cross product alone).
        daxis = target[:3, 2] - pose[:3, 2]
        dw = angle_axis_error(target, pose)
        return np.concatenate((dp, args.axis_weight * daxis,
                               args.twist_weight * dw))

    before_p, before_a = errors(target, predict(current))
    rospy.loginfo('Starting mate center error: %.1f mm; axis error: %.1f deg; full rotation error: %.1f deg',
                  1000.0 * before_p, math.degrees(axis_error_rad(predict(current))),
                  math.degrees(before_a))
    rospy.loginfo('Search: %d starts, %d iterations, longitudinal axis weight %.3f, twist weight %.3f',
                  args.restarts, args.iterations, args.axis_weight, args.twist_weight)
    rng = np.random.RandomState(args.seed)
    seeds = [current, (low + high) / 2.0, np.clip(np.zeros(len(names)), low, high)]
    while len(seeds) < args.restarts:
        if len(seeds) % 3 == 0:
            seeds.append(np.clip(current + rng.randn(len(names)) * 0.4, low, high))
        else:
            seeds.append(rng.uniform(low, high))
    scores = [optimize(s, residual, low, high, args.iterations)
              for s in seeds[:args.restarts]]
    # Also try the unchanged current pose if the optimizer does not improve it.
    scores.append((float(residual(current) @ residual(current)), current.copy()))
    scores.sort(key=lambda x: x[0])
    for score, q in scores[:min(4, len(scores))]:
        pose = predict(q)
        dp, da = errors(target, pose)
        rospy.loginfo('Candidate: center %.1f mm; axis error %.1f deg; full rotation %.1f deg',
                      1000 * dp, math.degrees(axis_error_rad(pose)), math.degrees(da))
    aligned = [(score, q) for score, q in scores
               if math.degrees(axis_error_rad(predict(q))) <= args.max_axis_error]
    if not aligned:
        rospy.logwarn('No candidate within %.1f deg of forearm axis; refusing to command a perpendicular cuff.',
                      args.max_axis_error)
        rospy.logwarn('Try more search restarts or a different human-arm pose; do NOT set axis weight to zero.')
        return 2

    burt.set_max_velocity_scaling_factor(0.15)
    burt.set_max_acceleration_scaling_factor(0.15)
    burt.set_goal_joint_tolerance(0.01)
    burt.set_planning_time(8.0)
    burt.set_num_planning_attempts(5)

    chosen = None
    for score, q in aligned[:args.candidates]:
        burt.set_start_state_to_current_state()
        burt.set_joint_value_target(dict(zip(names, map(float, q))))
        try:
            ok, trajectory = extract_plan(burt.plan())
        except Exception as exc:
            rospy.logwarn('Joint-space plan attempt failed: %s', exc)
            continue
        if not ok:
            rospy.logwarn('Joint-space plan failed for one candidate; trying next')
            continue
        chosen = (q, trajectory)
        break
    if chosen is None:
        rospy.logerr('No valid joint-space plan found even for best-effort candidates')
        return 2

    q, trajectory = chosen
    expected_p, expected_a = errors(target, predict(q))
    expected_axis = axis_error_rad(predict(q))
    rospy.loginfo('Selected mating: center %.1f mm; axis %.1f deg; full rotation %.1f deg',
                  1000.0 * expected_p, math.degrees(expected_axis), math.degrees(expected_a))
    rospy.loginfo('Selected BURT joint targets: %s',
                  ', '.join('{}={:.3f}'.format(n, v) for n, v in zip(names, q)))
    if args.plan_only:
        rospy.loginfo('Plan found (%d trajectory points). No movement commanded.',
                      len(trajectory.joint_trajectory.points))
        return 0

    try:
        success = burt.execute(trajectory, wait=True)
        burt.stop()
        if not success:
            rospy.logwarn('MoveIt did not confirm successful trajectory execution')
            return 2
        rospy.sleep(0.7)
        try:
            actual_tf = tf_buffer.lookup_transform(
                planning_frame, CUFF_MATE, rospy.Time(0), rospy.Duration(3.0))
            actual_p, actual_a = errors(target, as_matrix(actual_tf))
            actual_pose = as_matrix(actual_tf)
            rospy.loginfo('Actual mating: center %.1f mm; axis %.1f deg; full rotation %.1f deg',
                          1000.0 * actual_p, math.degrees(axis_error_rad(actual_pose)), math.degrees(actual_a))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            rospy.logwarn('Could not verify final mate TF: %s', exc)
    finally:
        burt.clear_pose_targets()
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (rospy.ROSException, rospy.ROSInterruptException) as exc:
        print('ROS error: {}'.format(exc), file=sys.stderr)
        sys.exit(1)
