import cv2
import torch
from ultralytics import YOLO
from depth_anything_v2.dpt import DepthAnythingV2  # make sure repo is in PYTHONPATH
import urllib.request
import os

MODEL_URL = "https://huggingface.co/depth-anything/Depth-Anything-V2-Small/resolve/main/depth_anything_v2_vits.pth"
MODEL_PATH = "depth_anything_v2_vits.pth"

device = "cuda" if torch.cuda.is_available() else "cpu"
# Load YOLO model
model = YOLO("yolov8n.pt")
model.to(device)
print(f"YOLO device={model.device}")

# Download if not exists
if not os.path.exists(MODEL_PATH):
    print(f"Downloading model to {MODEL_PATH}...")
    urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
    print("Download complete.")
# Load Depth Anything model

depth_model = DepthAnythingV2(encoder='vits',
                              features=64,
                              out_channels=[48, 96, 192, 384])
depth_model.load_state_dict(torch.load(MODEL_PATH, map_location=device))
depth_model.to(device)
depth_model.eval()

cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)

while True:
    ret, frame = cap.read()
    if not ret:
        break

    # YOLO detection
    results = model(frame, conf=0.4)
    annotated = results[0].plot()

    # Depth estimation
    depth = depth_model.infer_image(frame)  # HxW raw depth map
    # Optional: normalize for display
    depth_display = cv2.normalize(depth, None, 0, 255,
                                  cv2.NORM_MINMAX).astype("uint8")
    depth_display = cv2.applyColorMap(depth_display, cv2.COLORMAP_JET)

    # Combine YOLO + depth side by side
    combined = cv2.hconcat([annotated, depth_display])

    cv2.imshow("YOLO + DepthAnythingV2", combined)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
