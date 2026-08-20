import time
import cv2
import pybullet as p
from live_detection import DETECTION_INTERVAL, detect_target
from robot_controller import (BLUE_BOX_POS, RED_BOX_POS, grip_object,
                              move_robot_to, release_object)
from simulation import setup_scene

APPROACH_HEIGHT = 0.18
GRASP_HEIGHT = 0.06
BOX_HEIGHT = 0.28
HOME_POS = [0.5, 0.0, 0.5]

MOVE_TO_ITEM_STEPS = 240
LOWER_TO_ITEM_STEPS = 120
MOVE_TO_BOX_STEPS = 360

class PickAndPlaceSystem:
    def __init__(self):
        self.state = "FINDING_ITEM"
        self.grab_constraint = None
        self.timer = 0
        self.target_3d = None
        self.target_type = None
        self.camera_frame = None

    def start(self):
        self.target_3d, self.target_type, self.camera_frame = detect_target()
        if self.target_3d is not None:
            print(f"Захвачен объект - {self.target_type}. Координаты: {self.target_3d}")
        else:
            print("Объектов не найдено")

    def update_detection(self):
        new_target_3d, new_target_type, self.camera_frame = detect_target()
        if self.state in ["FINDING_ITEM", "MOVING_TO_ITEM"]:
            self.target_3d = new_target_3d
            self.target_type = new_target_type

    def update(self):
        self.timer += 1

        if self.timer % DETECTION_INTERVAL == 0:
            self.update_detection()

        if self.state == "FINDING_ITEM":
            self.find_item()
        elif self.state == "MOVING_TO_ITEM":
            self.move_to_item()
        elif self.state == "LOWERING_TO_ITEM":
            self.lower_to_item()
        elif self.state == "MOVING_TO_BOX":
            self.move_to_box()

    def find_item(self):
        if self.target_3d is None:
            move_robot_to(HOME_POS)
            return

        print(f"Беру объект {self.target_type}. Координаты: {self.target_3d}")
        self.state = "MOVING_TO_ITEM"
        self.timer = 0

    def move_to_item(self):
        move_robot_to([self.target_3d[0], self.target_3d[1], APPROACH_HEIGHT])
        if self.timer > MOVE_TO_ITEM_STEPS:
            self.state = "LOWERING_TO_ITEM"
            self.timer = 0

    def lower_to_item(self):
        move_robot_to([self.target_3d[0], self.target_3d[1], GRASP_HEIGHT])
        if self.timer <= LOWER_TO_ITEM_STEPS:
            return

        self.grab_constraint = grip_object(self.target_3d, self.target_type)
        if self.grab_constraint:
            print(f"Деталь {self.target_type} захвачена.")
            self.state = "MOVING_TO_BOX"
        else:
            self.state = "FINDING_ITEM"
        self.timer = 0

    def move_to_box(self):
        box_pos = RED_BOX_POS if self.target_type == "БОЛТ" else BLUE_BOX_POS
        move_robot_to([box_pos[0], box_pos[1], BOX_HEIGHT])
        if self.timer <= MOVE_TO_BOX_STEPS:
            return

        release_object(self.grab_constraint)
        print(f"Деталь {self.target_type} сброшена в коробку!")
        self.grab_constraint = None
        self.target_3d = None
        self.target_type = None
        self.state = "FINDING_ITEM"
        self.timer = 0

def run_pick_and_place():
    setup_scene()

    system = PickAndPlaceSystem()
    system.start()

    print("Запуск системы. Нажмите Q для выхода")
    while True:
        system.update()

        p.stepSimulation()
        cv2.imshow("Robot YOLOv8 vision", system.camera_frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
        time.sleep(1. / 240.)

    cv2.destroyAllWindows()
    p.disconnect()
