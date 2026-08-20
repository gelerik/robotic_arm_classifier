import pybullet as p
import numpy as np
import cv2

def get_camera_image():
    width = 640
    height = 640
    aspect = width / height
    
    view_matrix = p.computeViewMatrix(
        cameraEyePosition=[0.5, 0, 1.0],
        cameraTargetPosition=[0.5, 0, 0], 
        cameraUpVector=[1, 0, 0]
    )
    
    projection_matrix = p.computeProjectionMatrixFOV(
        fov=60, aspect=aspect, nearVal=0.1, farVal=3.1
    )
    
    w, h, rgb, depth, segment = p.getCameraImage(
        width=width, height=height,
        viewMatrix=view_matrix, projectionMatrix=projection_matrix
    )
    
    image = np.array(rgb, dtype=np.uint8).reshape((height, width, 4))
    bgr = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)

    return bgr, view_matrix, projection_matrix


def get_2d_yolo_center(x, y, z, view_matrix, proj_matrix):
    point_3d = np.array([x, y, z, 1.0])
    
    view_mat = np.array(view_matrix).reshape(4, 4).T
    proj_mat = np.array(proj_matrix).reshape(4, 4).T
    
    point_clip = proj_mat @ (view_mat @ point_3d)
    
    w = point_clip[3]
    if w == 0:
        return None, None
        
    x_ndc = point_clip[0] / w
    y_ndc = point_clip[1] / w
    
    x_center_yolo = (x_ndc + 1.0) * 0.5
    y_center_yolo = (1.0 - y_ndc) * 0.5
    
    return x_center_yolo, y_center_yolo

# границы стола, которые видит наша камера, вычелсенные эксперем (подходит только для стационарной камеры смотрящей строго вниз)
def get_3d_from_2d_yolo(yolo_x, yolo_y):
    x_min = 0.134
    x_max = 0.866
    y_min = 0.366
    y_max = -0.366 
    
    target_x = x_max - (yolo_y * (x_max - x_min))
    target_y = y_min + (yolo_x * (y_max - y_min))
    target_z = 0.02
    
    return [target_x, target_y, target_z]
