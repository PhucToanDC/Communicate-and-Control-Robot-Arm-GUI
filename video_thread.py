import cv2
import time
from PyQt5.QtCore import QThread, pyqtSignal, QMutex
from PyQt5.QtGui import QImage
from ultralytics import YOLO
import numpy as np
import pyrealsense2 as rs

class VideoThread(QThread):
    frameReady = pyqtSignal(QImage)
    
    def __init__(self):
        super().__init__()
        self.camRunning = True
        self.mutex = QMutex()  # For thread-safe operations
        self.model = YOLO('40 epoch 2/best.pt')

    def run(self):
        try:
            cap = cv2.VideoCapture(0)
            if not cap.isOpened():
                return
                    
            while True:
                self.mutex.lock()
                if not self.camRunning:
                    self.mutex.unlock()
                    break
                self.mutex.unlock()
                
                ret, frame = cap.read()
                if not ret:
                    break
                        
                # Run YOLO
                results = self.model.predict(source=frame, conf=0.7, imgsz=640, verbose=False)
                annotated_frame = results[0].plot()

                for i, box in enumerate(results[0].boxes):
                    coords = box.xyxy[0].tolist()
                    x1, y1, x2, y2 = map(int, coords)

                    # # Original coord
                    # x1 += zone_x1
                    # x2 += zone_x1
                    # y1 += zone_y1
                    # y2 += zone_y1

                    class_id = int(box.cls[0])
                    class_name = self.model.names[class_id]

                    roi = frame[y1:y2, x1:x2]

                    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
                    _, thresh = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)

                    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    if contours:
                        max_contour = max(contours, key=cv2.contourArea)

                    cv2.drawContours(roi, [max_contour], -1, (0,255,0), 3)        
                    
                    rect = cv2.minAreaRect(max_contour)
                    (center_x, center_y), (rect_width, rect_height), angle = rect
                    center = (int(center_x + x1), int(center_y + y1))  # Điều chỉnh tọa độ tâm

                    cv2.circle(annotated_frame, center, 5, (0, 0, 255), -1)

                    box = cv2.boxPoints(rect)
                    box = np.int64(box)
                    box[:, 0] += x1  # Cộng thêm x1 vào tọa độ x
                    box[:, 1] += y1  # Cộng thêm y1 vào tọa độ y
                    cv2.drawContours(annotated_frame, [box], 0, (0, 0, 255), 2)
                    text_position = (x2, y2 - 10 if y2 - 10 > 10 else y2 + 20)
                    angle_text = f"{round(angle)} deg"
                    cv2.putText(annotated_frame, angle_text, text_position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                
                # Convert to Qt Image format
                rgb = cv2.cvtColor(annotated_frame, cv2.COLOR_BGR2RGB)
                h, w, ch = rgb.shape
                bytes_per_line = ch * w
                img = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
                self.frameReady.emit(img)
                    
                # Small delay to prevent 100% CPU usage
                # time.sleep(0.03)  # ~30fps
        except Exception as e:
            print("Video Thread run error:", e)
        finally:
            cap.release()

    def stop(self):
        """Safe thread stopping"""
        self.mutex.lock()
        self.camRunning = False
        self.mutex.unlock()
        # Đợi thread kết thúc, timeout 500ms
        self.wait(500)

class CameraThread(QThread):
    frameReady = pyqtSignal(QImage)
    targetObject = pyqtSignal(object, int)
    
    def __init__(self):
        super().__init__()
        self.camRunning = True
        self.model = YOLO('40 epoch 2/best.pt')

        # Init Realsense pipeline
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

        self.Tcam_to_robot = np.array([
            [-0.020861,  0.988624, -0.148957, 309.951194],
            [ 0.998260,  0.028816,  0.051448,-212.257873],
            [ 0.055155, -0.147624, -0.987504, 396.247992],
            [0.       ,  0.      ,  0.      ,   1.      ]
        ])

        # Start camera
        try:
            self.pipeline.start(config)
        except Exception as e:
            print("Can't connect D435: ", e)
            self.camRunning = False

    def run(self):
        try:
            while self.camRunning:
                # Get frames from camera
                frames = self.pipeline.wait_for_frames()
                color_frame = frames.get_color_frame()

                if not color_frame:
                    continue

                depth_frame = frames.get_depth_frame()
                if not depth_frame:
                    continue

                # Convert to numpy array
                frame = np.asanyarray(color_frame.get_data())

                # Run YOLO in a specific zone
                zone_x1, zone_y1 = 150, 190
                zone_x2, zone_y2 = 540, 310
                zone = frame[zone_y1:zone_y2, zone_x1:zone_x2]
                        
                # Run YOLO
                results = self.model.predict(source=zone, conf=0.80, imgsz=640, verbose=False)
                # annotated_frame = results[0].plot()
                zone_annotated = results[0].plot()
                annotated_frame = frame.copy()
                annotated_frame[zone_y1:zone_y2, zone_x1:zone_x2] = zone_annotated

                target = None
                target_center = float(0)

                for i, box in enumerate(results[0].boxes):
                    coords = box.xyxy[0].tolist()
                    x1, y1, x2, y2 = map(int, coords)

                    # Original coord
                    x1 += zone_x1
                    x2 += zone_x1
                    y1 += zone_y1
                    y2 += zone_y1

                    class_id = int(box.cls[0])
                    class_name = self.model.names[class_id]

                    roi = frame[y1:y2, x1:x2]

                    roi = cv2.GaussianBlur(roi, (5,5), 0)
                    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

                    lower_green = np.array([75, 200, 60])
                    upper_green = np.array([80, 255, 85])
                    green_mask = cv2.inRange(hsv, lower_green, upper_green)

                    lower_black = np.array([0, 0, 0])
                    upper_black = np.array([180, 120, 50])
                    black_mask = cv2.inRange(hsv, lower_black, upper_black)
                    
                    final_mask = cv2.bitwise_and(black_mask, cv2.bitwise_not(green_mask))
                    
                    contours, _ = cv2.findContours(final_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                    # gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
                    # _, thresh = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
                    # contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    
                    if not contours:
                        continue
                    max_contour = max(contours, key=cv2.contourArea)

                    cv2.drawContours(roi, [max_contour], -1, (0,255,0), 3)        
                    
                    rect = cv2.minAreaRect(max_contour)
                    (center_x, center_y), (rect_width, rect_height), angle = rect
                    center = (int(center_x + x1), int(center_y + y1))  # Điều chỉnh tọa độ tâm

                    cv2.circle(annotated_frame, center, 5, (0, 0, 255), -1)

                    box = cv2.boxPoints(rect)
                    box = np.int64(box)
                    box[:, 0] += x1  # Cộng thêm x1 vào tọa độ x
                    box[:, 1] += y1  # Cộng thêm y1 vào tọa độ y
                    
                    def get_length(p1, p2):
                        return np.hypot(p2[0] - p1[0], p2[1] - p1[1])
                    
                    a = get_length(box[0], box[1])
                    b = get_length(box[0], box[3])
                    
                    vx = box[1,0] - box[0,0]
                    vy = box[1,1] - box[0,1]
                    if a<b:
                        vx = box[3,0] - box[0,0]
                        vy = box[3,1] - box[0,1]
                    
                    angle_rad = np.arctan2(vx, vy)
                    angle_deg = round(np.degrees(angle_rad))
                    
                    if angle_deg > 90:
                        angle_deg -= 180
                    elif angle_deg < -90:
                        angle_deg += 180

                    if class_id != 0:
                        if angle_deg < 0:
                            angle_deg += 90
                        elif angle_deg >= 0:
                            angle_deg -= 90

                    if class_id == 1:
                        if angle_deg < 0:
                            angle_deg += 45
                        elif angle_deg >= 0:
                            angle_deg -= 45

                    if center[0] > target_center:
                        target_center = center[0]
                        target = {
                            "box": box,
                            "coords": (x1, y1, x2, y2),
                            "center": center,
                            "class_id": class_id,
                            "class_name": class_name,
                            "angle": angle_deg
                        }

                    cv2.drawContours(annotated_frame, [box], 0, (0, 0, 255), 2)
                    text_position = (x2, y2 - 10 if y2 - 10 > 10 else y2 + 20)
                    angle_text = f"{round(angle_deg)} deg"
                    cv2.putText(annotated_frame, angle_text, text_position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                
                # Convert to Qt Image format and emit
                cv2.rectangle(annotated_frame, (zone_x1, zone_y1), (zone_x2, zone_y2), (0, 255, 0), 2)
                rgb = cv2.cvtColor(annotated_frame, cv2.COLOR_BGR2RGB)
                h, w, ch = rgb.shape
                bytes_per_line = ch * w
                img = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
                self.frameReady.emit(img)

                if target:
                    # print(f"Target: ")
                    # print(f"  Coordinates: {target['coords']}")
                    # print(f"  Center: {target['center']}")
                    # print(f"  Class ID: {target['class_id']}")
                    # print(f"  Class Name: {target['class_name']}")
                    target_center_x, target_center_y = map(int, target["center"])
                    # print(f"pixel: x = {target_center_x}, y = {target_center_y}")
                    # Get depth
                    depth = depth_frame.get_distance(target_center_x, target_center_y)
                    # depth = self.get_average_depth(depth_frame, target_center_x, target_center_y)
                    if depth == 0:
                        continue
                    # Get intrinsics
                    intr = depth_frame.profile.as_video_stream_profile().get_intrinsics()
                    # Camera 3D coord
                    x_c, y_c, z_c = rs.rs2_deproject_pixel_to_point(intr, [target_center_x, target_center_y], depth)
                    p_c = np.array([x_c*1000, y_c*1000, z_c*1000, 1.0])
                    # Convert to robot coord
                    p_r = self.Tcam_to_robot.dot(p_c)
                    x_r, y_r, z_r, _ = p_r
                    # x_r = 0.7660644866224554*target_center_y+64.35456208552505
                    x_r = 0.7426465221516693*target_center_y+67.10641559010237
                    # y_r = 0.7470474122257339*target_center_x-436.52398856004356
                    # y_r = 0.7543459760083696*target_center_x-438.96479854293943
                    y_r = 0.7567365380709153*target_center_x-441.19439476435133
                    # print(f"Target in robot frame: x={x_r:.3f}, y={y_r:.3f}, z={z_r:.3f}")
                    if y_r > -270:
                        self.targetObject.emit((x_r, y_r, z_r, 180, 0, target["angle"]), target["class_id"])
                else:
                    # print("No object detected")
                    a=0

        except Exception as e:
            print("Camera Realsense Thread Error: ", e)

        finally:
            self.pipeline.stop()

    def get_average_depth(self, depth_frame, x, y, size=1):
        depths = []
        width = depth_frame.get_width()
        height = depth_frame.get_height()
        for i in range(-size, size+1):
            for j in range(-size, size+1):
                px = int(x + i)
                py = int(y + j)
                if 0 <= px < width and 0 <= py < height:
                    try:
                        d = depth_frame.get_distance(px, py)
                        if d > 0:
                            depths.append(d)
                    except:
                        continue
        if len(depths) < 3:
            return 0
        return np.mean(depths)

    def stop(self):
        """Safe thread stopping"""
        self.camRunning = False
        # Đợi thread kết thúc, timeout 500ms
        self.wait(500)