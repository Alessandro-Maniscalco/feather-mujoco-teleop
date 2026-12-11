"""Exact intentional hand/floor pairs; physical contacts remain unchanged."""
import mujoco
import numpy as np

HAND_FLOOR_POLICY = 'distal_hand_floor_v1'
HAND_BODIES = ('left_wrist_pitch_link_1', 'right_wrist_pitch_link_1')


def hand_floor_enabled(configuration):
    policy = getattr(configuration, 'hand_floor_contact_policy', 'forbidden_v1')
    if policy not in ('forbidden_v1', HAND_FLOOR_POLICY):
        raise ValueError('explicit_hand_floor_contact_policy_required')
    return policy == HAND_FLOOR_POLICY


def retained_collision_pairs(model, first, second, *, allow_hand_floor_contact):
    """Keep every pair except the declared distal bodies against named floor."""
    if type(allow_hand_floor_contact) is not bool:
        raise ValueError('explicit_hand_floor_contact_permission_required')
    first, second = np.asarray(first), np.asarray(second)
    keep = np.ones(first.shape, dtype=bool)
    if not allow_hand_floor_contact:
        return keep
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
    hands = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) for name in HAND_BODIES]
    if (floor < 0 or min(hands) < 0 or model.geom_bodyid[floor] != 0 or
            model.geom_type[floor] != mujoco.mjtGeom.mjGEOM_PLANE):
        raise ValueError('named_floor_and_distal_hand_geometry_required')
    # Both named Linear 4310 grippers are distal tools. Keep their physical
    # floor contacts and the stricter park checks, as for the original hands.
    tools = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f'tool_{side}_{part}')
             for side in ('left', 'right') for part in ('gripper', 'tip_left', 'tip_right')]
    if any(tool >= 0 for tool in tools):
        if min(tools) < 0:
            raise ValueError('incomplete_gripper_floor_geometry')
        hands.extend(tools)
    return ~(((first == floor) & np.isin(model.geom_bodyid[second], hands)) |
             ((second == floor) & np.isin(model.geom_bodyid[first], hands)))


def retained_practice_pairs(model, first, second):
    """Keep MuJoCo contacts and omit only intended practice contact from holds."""
    prop = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'handoff_baton_contact')
    if prop < 0:
        return np.ones(first.shape, dtype=bool)
    support = [model.geom(name).id for name in ('floor', 'handoff_pedestal', 'handoff_stand_base')]
    tips = [[model.body(f'tool_{side}_tip_{jaw}').id for jaw in ('left', 'right')]
            for side in ('left', 'right')]
    left_body, right_body = model.geom_bodyid[first], model.geom_bodyid[second]
    prop_body = model.geom_bodyid[prop]
    left_contacts = np.isin(left_body, tips[0] + tips[1]) | np.isin(first, support)
    right_contacts = np.isin(right_body, tips[0] + tips[1]) | np.isin(second, support)
    fingertip_contact = ((np.isin(left_body, tips[0]) & np.isin(right_body, tips[1])) |
                         (np.isin(left_body, tips[1]) & np.isin(right_body, tips[0])))
    return ~(((left_body == prop_body) & right_contacts) |
             ((right_body == prop_body) & left_contacts) | fingertip_contact)


def directional_practice_enabled(model):
    policy = model.profile.raw.get('practice_directional_collision')
    if policy is None:
        return False
    if policy != 'self_only_v1' or mujoco.mj_name2id(
            model.mj, mujoco.mjtObj.mjOBJ_GEOM, 'handoff_baton_contact') < 0:
        raise ValueError('explicit_directional_practice_scene_required')
    return True


def robot_self_pairs(model, first, second):
    """World, stand and prop contacts still belong to the physics solver."""
    robot = int(model.jnt_bodyid[model.joint('root').id])
    onboard = np.zeros(model.nbody, dtype=bool)
    for body in range(1, model.nbody):
        onboard[body] = body == robot or onboard[model.body_parentid[body]]
    return onboard[model.geom_bodyid[first]] & onboard[model.geom_bodyid[second]]
