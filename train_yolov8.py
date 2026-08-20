from ultralytics import YOLO

model = YOLO("yolov8n.pt")
results = model.train(data="data.yaml",
                      epochs=50,
                      imgsz=640,
                      batch=4,
                      device='cpu',
                      name="yolov8_bolt_nut")