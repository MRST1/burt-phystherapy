#!/usr/bin/env python3
"""Best-effort BURT forearm mating, with direction and upright constraints.

For combined2_cuff_mating_v1.urdf. Runs ONE motion, not continuous tracking.

Verified URDF conventions:
 - cuff link +Y: cradle long axis; cuff link +Z: OPEN side of cradle
 - forearm_mate +Z: elbow -> wrist
 - cuff_mate +Z: cuff link +Y

By default the cradle +Y points TOWARD THE ELBOW (opposite the forearm's
elbow->wrist direction). If that direction turns out wrong, pass
--cuff-direction toward-wrist to compare. This is a project-specific mating
convention, not a generic anatomical rule.

The script constrains cradle_tube_adj near its neutral angle and refuses to
execute if the cradle opening points too far sideways or down. The opening
constraint uses +Z of the MoveIt planning frame as "up", which is true for
this URDF's base_link setup. No physics/contact or collision constraints are
added. The result is a closest-FOUND configuration, not a guaranteed optimum.

Usage:
  python3 armsync_upright.py --plan-only
  python3 armsync_upright.py
  python3 armsync_upright.py --cuff-direction toward-wrist --plan-only

Requires ROS 1, moveit_commander, tf, tf2_ros, rospy, numpy (no SciPy).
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
CUFF_LINK = 'cuff'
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
    parser.add_argument('--axis-weight', type=float, default=0.35,
                        help='Weight for long-axis alignment (default 0.35)')
    parser.add_argument('--cuff-direction', choices=('toward-elbow', 'toward-wrist'),
                        default='toward-elbow',
                        help='Direction of cuff +Y along the forearm (default toward-elbow)')
    parser.add_argument('--cradle-limit-deg', type=float, default=65.0,
                        help='Symmetric cradle_tube_adj joint limit around 0 degrees (default 65)')
    parser.add_argument('--min-opening-up', type=float, default=0.25,
                        help='Hard minimum of cuff opening +Z dotted with planning-frame +Z (default 0.25)')
    parser.add_argument('--up-weight', type=float, default=0.25,
                        help='Soft preference for the cuff opening facing upward (default 0.25)')
    parser.add_argument('--max-axis-error', type=float, default=30.0,
                        help='Do not execute a pose with cradle vs forearm axis mismatch above this many degrees (default 30)')
    parser.add_argument('--restarts', type=int, default=24,
                        help='Starting guesses for the nearest-pose search (default 24)')
    parser.add_argument('--iterations', type=int, default=80,
                        help='Maximum local optimization iterations per guess (default 80)')
    parser.add_argument('--seed', type=int, default=7,
                        help='Random seed for reproducibility (default 7)')
    parser.add_argument('--candidates', type=int, default=12,
                        help='Number of valid end configurations to try planning (default 12)')
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if (args.axis_weight <= 0 or args.up_weight <= 0 or
            not (0 < args.max_axis_error <= 180) or
            not (0 < args.cradle_limit_deg <= 130) or
            not (0 < args.min_opening_up <= 1.0) or
            args.restarts < 1 or args.iterations < 1 or args.candidates < 1):
        parser.error('Require positive weights, valid opening/cradle/axis limits, positive counts')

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
        robot_xml = rospy.get_param('/robot_description')
        root_name, chain = parse_kinematic_chain(robot_xml, CUFF_MATE)
        cuff_root, cuff_chain = parse_kinematic_chain(robot_xml, CUFF_LINK)
        if cuff_root != root_name:
            raise ValueError('Cuff and mate must have the same URDF root')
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
    # Keep the articulated cradle from inverting around cradle_tube_adj.
    # This is an application constraint only; we leave the URDF untouched.
    if 'cradle_tube_adj' not in names:
        rospy.logerr('Expected cradle_tube_adj in the Burt planning group')
        return 1
    cradle_idx = names.index('cradle_tube_adj')
    cradle_limit = math.radians(args.cradle_limit_deg)
    low[cradle_idx] = max(low[cradle_idx], -cradle_limit)
    high[cradle_idx] = min(high[cradle_idx], cradle_limit)
    if low[cradle_idx] > high[cradle_idx]:
        rospy.logerr('No feasible cradle_tube_adj joint interval')
        return 1
    current = np.asarray(burt.get_current_joint_values(), dtype=float)
    if len(current) != len(names):
        rospy.logerr('MoveIt returned the wrong number of joint values')
        return 1

    sign = -1.0 if args.cuff_direction == 'toward-elbow' else 1.0

    def predict(q):
        values = dict(zip(names, q))
        mate = fk_mate(T_planning_root, chain, values)
        cuff = fk_mate(T_planning_root, cuff_chain, values)
        return mate, cuff

    def axis_error_rad(mate):
        # URDF: cuff_mate +Z = cuff +Y; forearm_mate +Z = elbow -> wrist.
        # The sign sets which END of the cradle faces the wrist.
        directed_cuff_axis = sign * mate[:3, 2]
        dot = np.clip(float(np.dot(target[:3, 2], directed_cuff_axis)), -1.0, 1.0)
        return math.acos(dot)

    def opening_up(cuff):
        # The U-shaped cradle is open along cuff LINK +Z, not cuff_mate +Z.
        # base_link +Z points up in the current simplified model.
        return float(np.dot(cuff[:3, 2], np.array([0.0, 0.0, 1.0])))

    def residual(q):
        mate, cuff = predict(q)
        dp = target[:3, 3] - mate[:3, 3]
        daxis = target[:3, 2] - sign * mate[:3, 2]
        # Prefer a largely upward opening while not insisting on a fixed roll.
        # Strong extra penalty below the safety cutoff aids search convergence.
        up = opening_up(cuff)
        preferred_up = max(args.min_opening_up, 0.75)
        tilt_penalty = args.up_weight * max(0.0, preferred_up - up)
        down_penalty = max(0.0, args.min_opening_up - up)
        return np.concatenate((dp, args.axis_weight * daxis,
                               [tilt_penalty, 2.0 * down_penalty]))

    current_mate, current_cuff = predict(current)
    before_p = float(np.linalg.norm(target[:3, 3] - current_mate[:3, 3]))
    rospy.loginfo('Conventions: cuff +Y faces %s; cradle_tube_adj limited to +/- %.1f deg',
                  args.cuff_direction.replace('toward-', ''), args.cradle_limit_deg)
    rospy.loginfo('Current: mate center %.1f mm; directed long-axis error %.1f deg; opening-up dot %.2f',
                  1000.0 * before_p, math.degrees(axis_error_rad(current_mate)),
                  opening_up(current_cuff))
    rospy.loginfo('Search: %d starts, %d iterations, axis weight %.3f, upright weight %.3f',
                  args.restarts, args.iterations, args.axis_weight, args.up_weight)
    rng = np.random.RandomState(args.seed)
    seeds = [current, (low + high) / 2.0, np.clip(np.zeros(len(names)), low, high)]
    while len(seeds) < args.restarts:
        if len(seeds) % 3 == 0:
            seeds.append(np.clip(current + rng.randn(len(names)) * 0.4, low, high))
        else:
            seeds.append(rng.uniform(low, high))
    scores = [optimize(s, residual, low, high, args.iterations)
              for s in seeds[:args.restarts]]
    # Only add current if it obeys the restricted cradle joint bounds.
    if np.all(current >= low) and np.all(current <= high):
        scores.append((float(residual(current) @ residual(current)), current.copy()))
    scores.sort(key=lambda x: x[0])
    for score, q in scores[:min(5, len(scores))]:
        mate, cuff = predict(q)
        dp = float(np.linalg.norm(target[:3, 3] - mate[:3, 3]))
        rospy.loginfo('Candidate: center %.1f mm; directed axis %.1f deg; opening-up %.2f; cradle_joint %.1f deg',
                      1000 * dp, math.degrees(axis_error_rad(mate)), opening_up(cuff),
                      math.degrees(q[cradle_idx]))
    feasible = []
    for score, q in scores:
        mate, cuff = predict(q)
        if (math.degrees(axis_error_rad(mate)) <= args.max_axis_error and
                opening_up(cuff) >= args.min_opening_up):
            feasible.append((score, q))
    if not feasible:
        rospy.logwarn('No pose satisfies directed axis error <= %.1f deg AND opening-up >= %.2f.',
                      args.max_axis_error, args.min_opening_up)
        rospy.logwarn('Refusing to flip the cradle or send a backwards pose. Try more restarts or another human pose.')
        return 2

    burt.set_max_velocity_scaling_factor(0.15)
    burt.set_max_acceleration_scaling_factor(0.15)
    burt.set_goal_joint_tolerance(0.01)
    burt.set_planning_time(8.0)
    burt.set_num_planning_attempts(5)

    # We check the WHOLE planned path, not just the final joint state. MoveIt
    # does not know about our application-only upright / cradle joint limits.
    # Reject plans passing through an inverted cradle even transiently.
    def path_is_upright(trajectory):
        jt = trajectory.joint_trajectory
        if not jt.points:
            return False
        try:
            indices = [names.index(joint) for joint in jt.joint_names]
        except ValueError as exc:
            rospy.logwarn('Unexpected joint in planned trajectory: %s', exc)
            return False
        last = current.copy()
        check_step_rad = 0.08
        for pt in jt.points:
            if len(pt.positions) != len(indices):
                return False
            next_q = last.copy()
            for idx, angle in zip(indices, pt.positions):
                next_q[idx] = float(angle)
            steps = max(1, int(math.ceil(float(np.max(np.abs(next_q-last))) /
                                         check_step_rad)))
            for fraction in np.linspace(0.0, 1.0, steps+1):
                qt = last + fraction * (next_q-last)
                if not (low[cradle_idx]-0.001 <= qt[cradle_idx] <=
                        high[cradle_idx]+0.001):
                    return False
                _, cuff = predict(qt)
                if opening_up(cuff) < args.min_opening_up-0.001:
                    return False
            last = next_q
        return True

    chosen = None
    for score, q in feasible[:args.candidates]:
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
        if not path_is_upright(trajectory):
            rospy.logwarn('Rejected planned trajectory: cradle would tilt too far or cradle_tube_adj would exceed its allowed range')
            continue
        chosen = (q, trajectory)
        break
    if chosen is None:
        rospy.logerr('No executable joint-space plan passed the upright/cradle limits')
        return 2

    q, trajectory = chosen
    expected_mate, expected_cuff = predict(q)
    expected_p = float(np.linalg.norm(target[:3, 3] - expected_mate[:3, 3]))
    rospy.loginfo('Selected: center %.1f mm; directed axis %.1f deg; opening-up %.2f; cradle_joint %.1f deg',
                  1000.0 * expected_p, math.degrees(axis_error_rad(expected_mate)),
                  opening_up(expected_cuff), math.degrees(q[cradle_idx]))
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
            actual_mate_tf = tf_buffer.lookup_transform(
                planning_frame, CUFF_MATE, rospy.Time(0), rospy.Duration(3.0))
            actual_cuff_tf = tf_buffer.lookup_transform(
                planning_frame, CUFF_LINK, rospy.Time(0), rospy.Duration(3.0))
            actual_mate = as_matrix(actual_mate_tf)
            actual_cuff = as_matrix(actual_cuff_tf)
            actual_p = float(np.linalg.norm(target[:3, 3] - actual_mate[:3, 3]))
            rospy.loginfo('Actual: center %.1f mm; directed axis %.1f deg; opening-up %.2f',
                          1000.0 * actual_p, math.degrees(axis_error_rad(actual_mate)),
                          opening_up(actual_cuff))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            rospy.logwarn('Could not verify final mate and cuff TF: %s', exc)
    finally:
        burt.clear_pose_targets()
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (rospy.ROSException, rospy.ROSInterruptException) as exc:
        print('ROS error: {}'.format(exc), file=sys.stderr)
        sys.exit(1)
