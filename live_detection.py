import time

import cv2
import pybullet as p
from ultralytics import YOLO

from camera import get_3d_from_2d_yolo, get_camera_image
from simulation import create_box, setup_environment, spawn_items, spawn_robot

model = YOLO('runs/detect/yolov8_bolt_nut/weights/best.pt')
DETECTION_INTERVAL = 10

def detect_target():
    img, _, _ = get_camera_image()
    results = model.predict(img, verbose=False, conf=0.15)
    detected_frame = results[0].plot()

    if len(results[0].boxes) == 0:
        return None, None, detected_frame

    first_obj = results[0].boxes[0]
    class_id = int(first_obj.cls[0])
    x_center, y_center, _, _ = first_obj.xywhn[0].tolist()
    target_position = get_3d_from_2d_yolo(x_center, y_center)
    target_name = "БОЛТ" if class_id == 0 else "ГАЙКА"

    return target_position, target_name, detected_frame


if __name__ == "__main__":
    setup_environment()
    spawn_robot()
    create_box([0.5, 0.5, 0.05], [0.8, 0.2, 0.2, 1])
    create_box([0.5, -0.5, 0.05], [0.2, 0.2, 0.8, 1])
    spawn_items(15, "bolt")
    spawn_items(10, "nut")

    for _ in range(240):
        p.stepSimulation()

    while True:
        _, _, predicted_frame = detect_target()
        cv2.imshow("Robot YOLOv8 vision", predicted_frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

        p.stepSimulation()
        time.sleep(1./240.)

    cv2.destroyAllWindows()
    p.disconnect()
