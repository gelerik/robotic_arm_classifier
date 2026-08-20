import pybullet as p
import pybullet_data
import random

from robot_controller import init_robot_controller

# настройка сцены
def setup_environment():
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath()) # настройка пути поиска ресурсов 
    p.setGravity(0, 0, -9.81) # установка гравитации
    p.loadURDF("plane.urdf") # загрузка плоскости
    
# спавн робота Kuka 
def spawn_robot():
    start_pos = [0, 0, 0]
    start_orientation = p.getQuaternionFromEuler([0, 0, 0]) # преобразование углов Эйлера в кватернион
    robot_id = p.loadURDF("kuka_iiwa/model.urdf", start_pos, start_orientation, useFixedBase=True)
    return robot_id

# создание коробки
def create_box(position, color):
    x, y, z = position
    half_size = 0.1
    wall_thickness = 0.01
    floor_thickness = 0.01
    wall_height = 0.1

    box_parts = []

    def create_part(half_extents, part_position):
        col_id = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
        vis_id = p.createVisualShape(p.GEOM_BOX,
                                     halfExtents=half_extents,
                                     rgbaColor=color)
        part_id = p.createMultiBody(baseMass=0,
                                    baseCollisionShapeIndex=col_id,
                                    baseVisualShapeIndex=vis_id,
                                    basePosition=part_position)
        box_parts.append(part_id)

    create_part([half_size, half_size, floor_thickness / 2],
                [x, y, z - floor_thickness / 2])
    create_part([half_size, wall_thickness / 2, wall_height / 2],
                [x, y + half_size, z + wall_height / 2])
    create_part([half_size, wall_thickness / 2, wall_height / 2],
                [x, y - half_size, z + wall_height / 2])
    create_part([wall_thickness / 2, half_size, wall_height / 2],
                [x + half_size, y, z + wall_height / 2])
    create_part([wall_thickness / 2, half_size, wall_height / 2],
                [x - half_size, y, z + wall_height / 2])

    return box_parts

# создание границ рабочей области (чтобы детали не вылетали за пределы)
def create_workspace_borders():
    x_min = 0.2
    x_max = 0.9
    y_min = -0.6
    y_max = 0.6
    z = 0.04
    wall_height = 0.2
    wall_thickness = 0.002
    color = [0.45, 0.45, 0.45, 1]

    border_parts = []

    def create_border(half_extents, position):
        col_id = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
        vis_id = p.createVisualShape(p.GEOM_BOX,
                                     halfExtents=half_extents,
                                     rgbaColor=color)
        border_id = p.createMultiBody(baseMass=0,
                                      baseCollisionShapeIndex=col_id,
                                      baseVisualShapeIndex=vis_id,
                                      basePosition=position)
        border_parts.append(border_id)

    center_x = (x_min + x_max) / 2
    center_y = (y_min + y_max) / 2
    half_x = (x_max - x_min) / 2
    half_y = (y_max - y_min) / 2

    create_border([half_x, wall_thickness / 2, wall_height / 2],
                  [center_x, y_max, z])
    create_border([half_x, wall_thickness / 2, wall_height / 2],
                  [center_x, y_min, z])
    create_border([wall_thickness / 2, half_y, wall_height / 2],
                  [x_max, center_y, z])
    create_border([wall_thickness / 2, half_y, wall_height / 2],
                  [x_min, center_y, z])

    return border_parts


# россыпь деталей
def spawn_items(num_items, item_type):
    item_ids = []
    for _ in range(num_items):
        x = random.uniform(0.4, 0.7)
        y = random.uniform(-0.3, 0.3)
        z = 0.2 
        
        if item_type == "bolt":
            col_id = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.015, height=0.06)
            vis_id = p.createVisualShape(p.GEOM_CYLINDER, radius=0.015, length=0.06, rgbaColor=[0.6, 0.6, 0.6, 1])
        else:
            col_id = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.02, 0.02, 0.01])
            vis_id = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02, 0.02, 0.01], rgbaColor=[0.6, 0.6, 0.6, 1])
            
        item_id = p.createMultiBody(baseMass=0.05, baseCollisionShapeIndex=col_id, baseVisualShapeIndex=vis_id, basePosition=[x, y, z])
        item_ids.append(item_id)
        
    return item_ids


def setup_scene():
    setup_environment()
    robot_id = spawn_robot()

    create_box([0.5, 0.5, 0.01], [0.8, 0.2, 0.2, 1])
    create_box([0.5, -0.5, 0.01], [0.2, 0.2, 0.8, 1])
    create_workspace_borders()

    bolt_ids = spawn_items(10, "bolt")
    nut_ids = spawn_items(10, "nut")
    init_robot_controller(robot_id, {"БОЛТ": bolt_ids, "ГАЙКА": nut_ids})

    for _ in range(240):
        p.stepSimulation()
