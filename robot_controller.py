import pybullet as p

RED_BOX_POS = [0.5, 0.5, 0.22]
BLUE_BOX_POS = [0.5, -0.5, 0.22]
kuka_arm_idx = 6

robot_id = None
item_ids_by_type = {}


def init_robot_controller(robot_body_id, spawned_item_ids_by_type):
    global robot_id, item_ids_by_type
    robot_id = robot_body_id
    item_ids_by_type = spawned_item_ids_by_type

def move_robot_to(target_position):
    if robot_id is None:
        raise RuntimeError("Не вызван init_robot_controller")

    joint_positions = p.calculateInverseKinematics(robot_id, kuka_arm_idx, target_position)
    for i in range(len(joint_positions)):
        p.setJointMotorControl2(bodyIndex=robot_id,
                                jointIndex=i,
                                controlMode=p.POSITION_CONTROL,
                                targetPosition=joint_positions[i],
                                force=500)

def get_item_position(item_id):
    position, _ = p.getBasePositionAndOrientation(item_id)
    return position

def find_closest_item(target_position, target_type):
    candidates = item_ids_by_type.get(target_type, [])
    if not candidates:
        return None

    target_x, target_y, _ = target_position
    closest_item_id = None
    closest_distance = float("inf")

    for item_id in candidates:
        item_x, item_y, _ = get_item_position(item_id)
        distance = ((item_x - target_x) ** 2 + (item_y - target_y) ** 2) ** 0.5
        if distance < closest_distance:
            closest_item_id = item_id
            closest_distance = distance

    if closest_distance > 0.15:
        return None

    return closest_item_id

def grip_object(target_position, target_type):
    if robot_id is None:
        raise RuntimeError("Не вызван init_robot_controller")

    item_id = find_closest_item(target_position, target_type)
    if item_id is None:
        return None

    constraint_id = p.createConstraint(robot_id,
                                       kuka_arm_idx,
                                       item_id,
                                       -1,
                                       p.JOINT_FIXED,
                                       [0, 0, 0],
                                       [0, 0, 0],
                                       [0, 0, 0])
    item_ids_by_type[target_type].remove(item_id)
    return constraint_id

def has_items():
    return any(item_ids for item_ids in item_ids_by_type.values())

def release_object(constraint_id):
    if constraint_id is not None:
        p.removeConstraint(constraint_id)
