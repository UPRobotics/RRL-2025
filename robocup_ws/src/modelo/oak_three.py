import depthai as dai
import cv2
import numpy as np
import socket
import json
import pyzbar.pyzbar as pyzbar
import threading
import time
import os

# Disable Qt logging to avoid GUI-related issues
os.environ["QT_LOGGING_RULES"] = "qt5ct.debug=false"

# Configuración de sockets
HOST = '0.0.0.0'
PORT_COLOR = 9999
PORT_VIDEO = 8487
PORT_JSON = 8486

# Configuración de YOLO
CLASSES = [
    'hydrant', 'aquatic_toxicity', 'fire_extinguisher', 'high_voltage',
    'exclamation_mark', 'healthy_hazard', 'biohazard', 'radioactive',
    'fire_hose_reel', 'stairway', 'emergency_exit', 'low_temp',
    'corrosive', 'non_flam_gas', 'magnetic_field', 'danger_of_death',
    'oxidizer', 'explosive', 'flammable', 'laser_radiation'
]
BLOB_PATH = "modelo.blob"
INPUT_SIZE = 640
CONF_THRESHOLD = 0.7
IOU_THRESHOLD = 0.3

# Variables compartidas
shared_frame = None
frame_lock = threading.Lock()
detections_lock = threading.Lock()
last_processed_detections = []
last_qr_infos = []

# Configuración de color para seguimiento (amarillo)
LOWER_YELLOW = np.array([0, 0, 200])
UPPER_YELLOW = np.array([179, 50, 255])

def iou(box1, box2):
    x1 = max(box1[0], box2[0])
    y1 = max(box1[1], box2[1])
    x2 = min(box1[2], box2[2])
    y2 = min(box1[3], box2[3])
    inter_area = max(0, x2 - x1) * max(0, y2 - y1)
    box1_area = (box1[2] - box1[0]) * (box1[3] - box1[1])
    box2_area = (box2[2] - box2[0]) * (box2[3] - box2[1])
    union_area = box1_area + box2_area - inter_area
    return inter_area / union_area if union_area > 0 else 0

def non_max_suppression(detections):
    detections = sorted(detections, key=lambda x: x['conf'], reverse=True)
    filtered = []
    while detections:
        best = detections.pop(0)
        filtered.append(best)
        detections = [
            d for d in detections
            if d['class_id'] != best['class_id'] or iou(d['bbox'], best['bbox']) < IOU_THRESHOLD
        ]
    return filtered

def dibujar_detecciones_y_qr(frame, detections, qr_infos):
    for det in detections:
        x1, y1, x2, y2 = det['bbox']
        class_name = CLASSES[det['class_id']]
        conf = det['conf']
        x1 = max(0, min(x1, INPUT_SIZE - 1))
        y1 = max(0, min(y1, INPUT_SIZE - 1))
        x2 = max(0, min(x2, INPUT_SIZE))
        y2 = max(0, min(y2, INPUT_SIZE))
        x1, x2 = min(x1, x2), max(x1, x2)
        y1, y2 = min(y1, y2), max(y1, y2)
        if x2 - x1 < 1 or y2 - y1 < 1:
            print(f"⚠️ Bbox demasiado pequeña para {class_name}: [{x1}, {y1}, {x2}, {y2}]")
            continue
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        label = f"{class_name}: {conf:.2f}"
        cv2.putText(frame, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    for qr in qr_infos:
        qr_data = qr['data']
        qrcodes = pyzbar.decode(frame)
        for qr_code in qrcodes:
            if qr_code.data.decode('utf-8') == qr_data:
                points = qr_code.polygon
                if len(points) > 4:
                    hull = cv2.convexHull(np.array([point for point in points], dtype=np.float32))
                    cv2.polylines(frame, [hull], True, (255, 0, 0), 2)
                else:
                    for i in range(len(points)):
                        cv2.line(frame, points[i], points[(i + 1) % len(points)], (255, 0, 0), 2)
                x, y = qr_code.rect.left, qr_code.rect.top
                cv2.putText(frame, qr_data, (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)

    return frame

def actualizar_frame(q_rgb):
    global shared_frame
    while True:
        try:
            in_rgb = q_rgb.get()
            if in_rgb is None:
                print("⚠️ No se recibió frame RGB")
                continue
            frame = in_rgb.getCvFrame()
            if frame is None or frame.size == 0:
                print("⚠️ Frame RGB inválido de la cámara")
                continue
            frame = cv2.rotate(frame, cv2.ROTATE_180)
            print(f"✅ Frame RGB recibido, tamaño: {frame.shape}, Mean pixel value: {np.mean(frame):.2f}")
            # Guardar frame de depuración
            cv2.imwrite(f"debug_server_frame_{int(time.time())}.jpg", frame)
            with frame_lock:
                shared_frame = frame
        except Exception as e:
            print(f"❌ Error en actualizar_frame: {e}")
            time.sleep(0.1)
    cv2.destroyAllWindows()

def manejar_cliente_video(conn, q_rgb):
    print("📺 Cliente de video conectado")
    frame_count = 0
    while True:
        try:
            with frame_lock:
                if shared_frame is None or shared_frame.size == 0:
                    print("⚠️ shared_frame está vacío, omitiendo envío")
                    time.sleep(0.01)
                    continue
                frame = shared_frame.copy()

            print(f"Frame shape: {frame.shape}, Mean pixel value: {np.mean(frame):.2f}")
            with detections_lock:
                detections = last_processed_detections
                qr_infos = last_qr_infos
            frame = dibujar_detecciones_y_qr(frame, detections, qr_infos)

            # Guardar frame si hay detecciones o QR
            if detections or qr_infos:
                timestamp = int(time.time())
                cv2.imwrite(f"detections_server_{timestamp}.jpg", frame)
                print(f"💾 Frame guardado: detections_server_{timestamp}.jpg")

            success, encoded = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if not success or encoded.size == 0:
                print("⚠️ Error codificando frame JPEG")
                continue

            frame_count += 1
            jpg_bytes = encoded.tobytes()
            print(f"📤 Enviando frame video, tamaño: {len(jpg_bytes)} bytes, shape: {frame.shape}")
            conn.sendall(len(jpg_bytes).to_bytes(4, 'big'))
            conn.sendall(jpg_bytes)
        except (BrokenPipeError, ConnectionResetError, OSError) as e:
            print(f"❌ Error enviando frame: {e}")
            break
        except Exception as e:
            print(f"⚠️ Error inesperado: {e}")
            continue

    conn.close()
    print("🛑 Cliente de video desconectado")

def manejar_cliente_json(conn, q_nn):
    print("🧠 Cliente de JSON conectado")
    global last_processed_detections, last_qr_infos
    last_qr_data = None
    last_final_url = None

    while True:
        in_nn = q_nn.get()
        detections = in_nn.detections
        processed_detections = []

        for det in detections:
            if det.confidence < CONF_THRESHOLD or det.label >= len(CLASSES):
                continue
            print(f"📍 Coordenadas YOLO crudas: label={CLASSES[det.label]}, conf={det.confidence:.2f}, "
                  f"xmin={det.xmin:.3f}, ymin={det.ymin:.3f}, xmax={det.xmax:.3f}, ymax={det.ymax:.3f}")
            if det.xmin < 0 or det.ymin < 0 or det.xmax > 1 or det.ymax > 1 or det.xmin >= det.xmax or det.ymin >= det.ymax:
                print(f"⚠️ Coordenadas YOLO inválidas para {CLASSES[det.label]}: "
                      f"[xmin={det.xmin:.3f}, ymin={det.ymin:.3f}, xmax={det.xmax:.3f}, ymax={det.ymax:.3f}]")
                continue
            x1 = int(det.xmin * INPUT_SIZE)
            y1 = int(det.ymin * INPUT_SIZE)
            x2 = int(det.xmax * INPUT_SIZE)
            y2 = int(det.ymax * INPUT_SIZE)
            processed_detections.append({
                'class_id': det.label,
                'conf': det.confidence,
                'bbox': [x1, y1, x2, y2]
            })

        processed_detections = non_max_suppression(processed_detections)

        with frame_lock:
            if shared_frame is None or shared_frame.size == 0:
                print("⚠️ shared_frame no disponible para QR")
                continue
            frame = shared_frame.copy()

        qrcodes = pyzbar.decode(frame)
        qr_infos = []
        for qr in qrcodes:
            qr_data = qr.data.decode('utf-8')
            qr_type = qr.type
            final_url = qr_data
            qr_infos.append({'data': qr_data, 'type': qr_type, 'final_url': final_url})

        with detections_lock:
            last_processed_detections = processed_detections
            last_qr_infos = qr_infos

        msg = {
            'symbols': [{
                'class': CLASSES[det['class_id']],
                'conf': float(det['conf']),
                'bbox': det['bbox']
            } for det in processed_detections],
            'qrcodes': qr_infos
        }

        try:
            json_msg = json.dumps(msg)
            print(f"📤 Enviando JSON, tamaño: {len(json_msg)} bytes")
            conn.sendall(json_msg.encode('utf-8'))
        except (BrokenPipeError, ConnectionResetError, OSError) as e:
            print(f"❌ Error enviando JSON: {e}")
            break
        except Exception as e:
            print(f"❌ Error inesperado enviando JSON: {e}")
            break

    conn.close()
    print("🛑 Cliente de JSON desconectado")

def manejar_cliente_color(conn, q_rgb):
    print("🌈 Cliente de seguimiento por color conectado")
    frame_count = 0
    while True:
        try:
            with frame_lock:
                if shared_frame is None or shared_frame.size == 0:
                    print("⚠️ shared_frame está vacío, omitiendo envío")
                    time.sleep(0.01)
                    continue
                frame = shared_frame.copy()

            print(f"Frame shape: {frame.shape}, Mean pixel value: {np.mean(frame):.2f}")
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, LOWER_YELLOW, UPPER_YELLOW)
            contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                largest_contour = max(contours, key=cv2.contourArea)
                if cv2.contourArea(largest_contour) > 100:
                    x, y, w, h = cv2.boundingRect(largest_contour)
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 3)
                    cv2.putText(frame, "Yellow Object", (x, y - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            success, buffer = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if not success or buffer.size == 0:
                print("⚠️ Error codificando frame JPEG")
                continue
            data = buffer.tobytes()
            frame_count += 1

            print(f"📤 Enviando frame color, tamaño: {len(data)} bytes")
            conn.sendall(len(data).to_bytes(4, byteorder='big'))
            conn.sendall(data)
        except (BrokenPipeError, ConnectionResetError, OSError) as e:
            print(f"❌ Error enviando frame de color: {e}")
            break
        except Exception as e:
            print(f"⚠️ Error inesperado en seguimiento por color: {e}")
            continue

    conn.close()
    print("🛑 Cliente de color desconectado")

def create_pipeline():
    pipeline = dai.Pipeline()
    cam_rgb = pipeline.create(dai.node.ColorCamera)
    cam_rgb.setPreviewSize(INPUT_SIZE, INPUT_SIZE)
    cam_rgb.setInterleaved(False)
    cam_rgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.RGB)
    cam_rgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    cam_rgb.setFps(10)

    control = dai.CameraControl()
    xin_control = pipeline.create(dai.node.XLinkIn)
    xin_control.setStreamName("control")
    xin_control.out.link(cam_rgb.inputControl)

    nn = pipeline.create(dai.node.YoloDetectionNetwork)
    nn.setBlobPath(BLOB_PATH)
    nn.setConfidenceThreshold(CONF_THRESHOLD)
    nn.setNumClasses(len(CLASSES))
    nn.setCoordinateSize(4)
    anchors = [10, 13, 16, 30, 33, 23, 30, 61, 62, 45, 59, 119, 116, 90, 156, 198, 373, 326]
    nn.setAnchors(anchors)
    nn.setAnchorMasks({"side80": [0, 1, 2], "side40": [3, 4, 5], "side20": [6, 7, 8]})
    nn.setIouThreshold(IOU_THRESHOLD)
    cam_rgb.preview.link(nn.input)

    xout_rgb = pipeline.create(dai.node.XLinkOut)
    xout_rgb.setStreamName("rgb")
    cam_rgb.preview.link(xout_rgb.input)

    xout_nn = pipeline.create(dai.node.XLinkOut)
    xout_nn.setStreamName("nn")
    nn.out.link(xout_nn.input)

    return pipeline, control

def main():
    pipeline, control = create_pipeline()
    with dai.Device(pipeline) as device:
        control_queue = device.getInputQueue("control")
        control_queue.send(control)
        q_rgb = device.getOutputQueue("rgb", maxSize=4, blocking=False)
        q_nn = device.getOutputQueue("nn", maxSize=8, blocking=False)

        s_color = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s_color.bind((HOST, PORT_COLOR))
        s_color.listen(1)
        print(f"🟢 Esperando cliente de color en puerto {PORT_COLOR}...")
        conn_color, addr_color = s_color.accept()
        print(f"Cliente de color conectado desde {addr_color}")

        s_video = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s_video.bind((HOST, PORT_VIDEO))
        s_video.listen(1)
        print(f"🟢 Esperando cliente de video en puerto {PORT_VIDEO}...")
        conn_video, addr_video = s_video.accept()
        print(f"Cliente de video conectado desde {addr_video}")

        s_json = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s_json.bind((HOST, PORT_JSON))
        s_json.listen(1)
        print(f"🟢 Esperando cliente de JSON en puerto {PORT_JSON}...")
        conn_json, addr_json = s_json.accept()
        print(f"Cliente de JSON conectado desde {addr_json}")

        threading.Thread(target=actualizar_frame, args=(q_rgb,), daemon=True).start()
        threading.Thread(target=manejar_cliente_color, args=(conn_color, q_rgb), daemon=True).start()
        threading.Thread(target=manejar_cliente_video, args=(conn_video, q_rgb), daemon=True).start()
        threading.Thread(target=manejar_cliente_json, args=(conn_json, q_nn), daemon=True).start()

        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print("\n🛑 Servidor detenido")

        conn_color.close()
        s_color.close()
        conn_video.close()
        s_video.close()
        conn_json.close()
        s_json.close()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
