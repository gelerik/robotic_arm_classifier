import pybullet as p
import time
import cv2
import os

from simulation import setup_environment, spawn_robot, create_box, spawn_items
from camera import get_camera_image, get_2d_yolo_center

os.makedirs("dataset/train/images", exist_ok=True)
os.makedirs("dataset/val/images", exist_ok=True)
os.makedirs("dataset/train/labels", exist_ok=True)
os.makedirs("dataset/val/labels", exist_ok=True)

setup_environment()
spawn_robot()
create_box([0.5, 0.5, 0.05], [0.8, 0.2, 0.2, 1]) 
create_box([0.5, -0.5, 0.05], [0.2, 0.2, 0.8, 1])

NUM_IMAGES = 500
TRAIN_RATIO = 0.75  # 75% на обучение, 25% на валидацию
BOX_SIZE = 0.08

for i in range(NUM_IMAGES):
    split = "train" if i < int(NUM_IMAGES * TRAIN_RATIO) else "val"

    bolt_ids = spawn_items(5, "bolt")
    nut_ids = spawn_items(5, "nut")
    for _ in range(240):
        p.stepSimulation()
        
    # делаем снимок
    img, view_matrix, proj_matrix = get_camera_image()
    image_filename = f"dataset/{split}/images/frame_{i:04d}.jpg"
    label_filename = f"dataset/{split}/labels/frame_{i:04d}.txt"
    
    cv2.imwrite(image_filename, img)
    
    with open(label_filename, "w") as f:
        for bolt_id in bolt_ids:
            pos, _ = p.getBasePositionAndOrientation(bolt_id)
            x_center, y_center = get_2d_yolo_center(pos[0], pos[1], pos[2], view_matrix, proj_matrix)
            if x_center is not None:
                f.write(f"0 {x_center:.5f} {y_center:.5f} {BOX_SIZE} {BOX_SIZE}\n")
                
        for nut_id in nut_ids:
            pos, _ = p.getBasePositionAndOrientation(nut_id)
            x_center, y_center = get_2d_yolo_center(pos[0], pos[1], pos[2], view_matrix, proj_matrix)
            if x_center is not None:
                f.write(f"1 {x_center:.5f} {y_center:.5f} {BOX_SIZE} {BOX_SIZE}\n")
    
    # очистка сцены
    for item_id in bolt_ids + nut_ids:
        p.removeBody(item_id)
        
    print(f"[{split.upper()}] Кадр {i+1}/{NUM_IMAGES}")

print('Генерация датасета завершена')
p.disconnect()
