from dataclasses import dataclass
import cv2
import torch
from ultralytics import YOLO
from depth_anything_v2.dpt import DepthAnythingV2  # make sure repo is in PYTHONPATH
import urllib.request
import os
import numpy as np
import threading
from queue import Queue
from fastapi import FastAPI, Request
import uvicorn
import time
from aiortc import RTCPeerConnection, RTCSessionDescription
from aiortc.contrib.media import MediaRelay
from starlette.responses import HTMLResponse
from transformers import SegformerImageProcessor, SegformerForSemanticSegmentation
from transformers import AutoImageProcessor, Mask2FormerForUniversalSegmentation
import torch.nn.functional as F

from engine.system import System
from engine.application import Application

MODEL_URL = "https://huggingface.co/depth-anything/Depth-Anything-V2-Small/resolve/main/depth_anything_v2_vits.pth"
MODEL_PATH = "depth_anything_v2_vits.pth"


def pixel_to_camera(u, v, depth, fx, fy, cx, cy):
    """
    Convert pixel (u, v, depth) to camera-space XYZ
    """
    z = depth
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    return x, y, z


def compute_3d_aabb(box, depth_map, fx, fy, cx, cy):
    """
    box: [x1, y1, x2, y2] in pixel coords
    depth_map: HxW depth map
    """
    x1, y1, x2, y2 = map(int, box)

    # Clamp to image
    h, w = depth_map.shape
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(w - 1, x2), min(h - 1, y2)

    points_3d = []

    # Sample depth inside box (stride to reduce noise)
    stride = 4
    for v in range(y1, y2, stride):
        for u in range(x1, x2, stride):
            d = depth_map[v, u]
            if d <= 0:
                continue
            points_3d.append(pixel_to_camera(u, v, d, fx, fy, cx, cy))

    if len(points_3d) == 0:
        return None

    points_3d = np.array(points_3d)

    # AABB
    min_xyz = points_3d.min(axis=0)
    max_xyz = points_3d.max(axis=0)

    return min_xyz, max_xyz


@dataclass
class VisionFrame:
    image: np.ndarray
    time_stamp: float


class VisionSystem(System):

    def __init__(self) -> None:
        super().__init__()
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        # Load YOLO model
        self.detect_model = YOLO("yolov8n.pt")
        self.detect_model.to(self.device)
        print(f"YOLO device={self.detect_model.device}")

        # Download if not exists
        if not os.path.exists(MODEL_PATH):
            print(f"Downloading model to {MODEL_PATH}...")
            urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
            print("Download complete.")
        # Load Depth Anything model

        self.depth_model = DepthAnythingV2(encoder='vits',
                                           features=64,
                                           out_channels=[48, 96, 192, 384])
        self.depth_model.load_state_dict(
            torch.load(MODEL_PATH, map_location=self.device))
        self.depth_model.to(self.device)
        self.depth_model.eval()
        # ---------------- SegFormer ----------------
        # self.seg_processor = SegformerImageProcessor.from_pretrained(
        #     "nvidia/segformer-b0-finetuned-ade-512-512")
        # self.seg_model = SegformerForSemanticSegmentation.from_pretrained(
        #     "nvidia/segformer-b0-finetuned-ade-512-512")
        # self.seg_model.to(self.device)
        # self.seg_model.eval()
        # Load pretrained Mask2Former for ADE20K
        self.seg_processor = AutoImageProcessor.from_pretrained(
            "facebook/mask2former-swin-large-ade-semantic")
        self.seg_model = Mask2FormerForUniversalSegmentation.from_pretrained(
            "facebook/mask2former-swin-large-ade-semantic").to(
                self.device).eval()
        # semantic labels
        self.seg_id2label = self.seg_model.config.id2label
        # for cls_id, cls_name in self.detect_model.names.items():
        #     print(f"yolo id={cls_id}, label={cls_name}")
        # for k, v in self.seg_id2label.items():
        #     print(f"id={k},label={v}")
        # self.seg_processor = AutoImageProcessor.from_pretrained(
        #     "facebook/mask2former-swin-large-ade-semantic")
        # self.seg_model = Mask2FormerForUniversalSegmentation.from_pretrained(
        #     "facebook/mask2former-swin-large-ade-semantic").to(
        #         self.device).eval()
        # self.seg_id2label = self.seg_model.config.id2label

        self.road_img = cv2.imread(
            os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         "workspace.jpg"))
        self.road_frame = VisionFrame(self.road_img, 0)
        self.num_classes = len(self.seg_id2label)
        np.random.seed(42)
        self.seg_color_map = np.random.randint(0,
                                               255,
                                               size=(self.num_classes, 3),
                                               dtype=np.uint8)
        self.frames = Queue()

    def infer_segmentation(self, frame_bgr):
        """
        Returns:
            semantic_map: HxW int tensor (class id per pixel)
        """
        # BGR → RGB
        frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)

        inputs = self.seg_processor(images=frame_rgb,
                                    return_tensors="pt").to(self.device)

        # with torch.no_grad():
        #     outputs = self.seg_model(**inputs)
        #     logits = outputs.logits  # [1, C, h, w]

        # # Upsample to original resolution
        # logits = F.interpolate(logits,
        #                        size=frame_bgr.shape[:2],
        #                        mode="bilinear",
        #                        align_corners=False)

        # semantic_map = logits.argmax(dim=1)[0]  # [H, W]
        # return semantic_map
        with torch.no_grad():
            outputs = self.seg_model(**inputs)

        # Convert outputs to per-pixel class map
        semantic_map = self.seg_processor.post_process_semantic_segmentation(
            outputs, target_sizes=[frame_rgb.shape[:2]])[0]

        return semantic_map  #.cpu().numpy().astype(np.int32)

    def semantic_to_color(self, semantic_map):
        """
        semantic_map: torch.Tensor [H, W]
        returns: np.ndarray [H, W, 3] (BGR)
        """
        sem = semantic_map.cpu().numpy().astype(np.int32)
        color = self.seg_color_map[sem]
        return color

    def draw_semantic_labels(self, vis_img, semantic_map):
        h, w = semantic_map.shape
        unique_ids = torch.unique(semantic_map)

        for cid in unique_ids.tolist():
            if cid >= self.num_classes:
                continue

            mask = (semantic_map == cid).cpu().numpy().astype("uint8")
            ys, xs = np.where(mask)

            if len(xs) < 200:  # skip tiny regions
                continue

            x = int(xs.mean())
            y = int(ys.mean())

            label = self.seg_id2label[cid]
            cv2.putText(
                vis_img,
                label,
                (x, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 0),
                1,
                cv2.LINE_AA,
            )

    def push_frame(self, frame):
        self.frames.put(frame)

    def update(self):
        # YOLO detection
        while not self.frames.empty():
            begin = time.time()
            frame = self.frames.get()
            frame = self.road_frame
            results = self.detect_model(frame.image, conf=0.4)
            semantic_map = self.infer_segmentation(frame.image)
            print("Semantic map shape:", semantic_map.shape)
            print("dtype:", semantic_map.dtype)
            # # Depth estimation
            # depth = self.depth_model.infer_image(
            #     frame.image)  # HxW raw depth map

            # annotated = results[0].plot()
            # Optional: normalize for display
            # depth_display = cv2.normalize(depth, None, 0, 255,
            #                               cv2.NORM_MINMAX).astype("uint8")
            # depth_display = cv2.applyColorMap(depth_display, cv2.COLORMAP_JET)

            # # Combine YOLO + depth side by side
            # combined = cv2.hconcat([annotated, depth_display])

            # cv2.imshow("YOLO + DepthAnythingV2", combined)

            # if cv2.waitKey(1) & 0xFF == ord('q'):
            #     break
            # Camera intrinsics (update per frame size)
            # fx = frame.camera.fx
            # fy = frame.camera.fy
            # cx = frame.image.shape[0]
            # cy = frame.image.shape[1]

            # # Iterate detections
            # for box in results[0].boxes.xyxy.cpu().numpy():
            #     aabb = compute_3d_aabb(box, depth, fx, fy, cx, cy)
            #     if aabb is None:
            #         continue

            #     min_xyz, max_xyz = aabb

            #     # Debug print
            #     print("3D AABB:")
            #     print("  min:", min_xyz)
            #     print("  max:", max_xyz)
            #     print(f"object={results[0]}")
            end = time.time()
            gap_ms = (end - begin) * 1000
            print(f"frame ts={frame.time_stamp*1000:.3f} ms")
            print(f"begin time={begin*1000:.3f} ms")


class WebRTCServer:
    HTML_PAGE = """
    <!DOCTYPE html>
    <html>
    <body>
    <video id="video" autoplay playsinline></video>
    <script>
    async function start() {
      const pc = new RTCPeerConnection();
      const stream = await navigator.mediaDevices.getUserMedia({ video: true });
      stream.getTracks().forEach(track => pc.addTrack(track, stream));

      pc.ontrack = ev => {
        document.getElementById("video").srcObject = ev.streams[0];
      };

      const offer = await pc.createOffer();
      await pc.setLocalDescription(offer);

      const res = await fetch("/offer", {
        method: "POST",
        body: JSON.stringify(pc.localDescription),
        headers: { "Content-Type": "application/json" }
      });

      const answer = await res.json();
      await pc.setRemoteDescription(answer);
    }

    start();
    </script>
    </body>
    </html>
    """

    def __init__(self, vision_system, host="0.0.0.0", port=8000):
        self.host = host
        self.port = port
        self.vision_system = vision_system
        self.app = FastAPI()
        self.pcs = set()
        self.relay = MediaRelay()

        self._register_routes()

    def _register_routes(self):

        @self.app.get("/")
        async def index():
            return HTMLResponse(self.HTML_PAGE)

        @self.app.post("/offer")
        async def offer(offer: dict):
            pc = RTCPeerConnection()
            self.pcs.add(pc)

            @pc.on("track")
            async def on_track(track):
                try:
                    while True:
                        frame = await track.recv()
                        img = frame.to_ndarray(format="bgr24")
                        # push frame into VisionSystem queue
                        self.vision_system.push_frame(
                            VisionFrame(img, time.time()))
                except Exception as e:
                    print("Track closed:", e)

            await pc.setRemoteDescription(RTCSessionDescription(**offer))
            answer = await pc.createAnswer()
            await pc.setLocalDescription(answer)
            return pc.localDescription

    def start(self):
        uvicorn.run(self.app, host=self.host, port=self.port, reload=False)


class ServerApp(Application):

    def __init__(self):
        super().__init__()
        vison_system = VisionSystem()
        self._rtc_server = WebRTCServer(vison_system)
        web_thread = threading.Thread(target=self._rtc_server.start,
                                      daemon=True)
        web_thread.start()
        id = self.add_system(system=vison_system)
        print(f"system id={id}")


def display_segment():
    sys = VisionSystem()
    img = sys.road_img  # BGR image (H,W,3)
    # segment
    semantic_map = sys.infer_segmentation(img)
    color_seg = sys.semantic_to_color(semantic_map)
    sys.draw_semantic_labels(color_seg, semantic_map)

    overlay = cv2.addWeighted(img, 0.4, color_seg, 0.6, 0)
    # object detect
    results = sys.detect_model(img, conf=0.4)
    annotated = results[0].plot()
    # depth
    depth = sys.depth_model.infer_image(img)  # HxW raw depth map

    depth_display = cv2.normalize(depth, None, 0, 255,
                                  cv2.NORM_MINMAX).astype("uint8")
    depth_display = cv2.applyColorMap(depth_display, cv2.COLORMAP_JET)

    scale = 0.4  # 50%
    depth_h, depth_w = depth_display.shape[:2]

    depth_resized = cv2.resize(depth_display,
                               (int(depth_w * scale), int(depth_h * scale)),
                               interpolation=cv2.INTER_AREA)
    overlay_h, overlay_w = overlay.shape[:2]

    overlay_resized = cv2.resize(
        overlay, (int(overlay_w * scale), int(overlay_h * scale)),
        interpolation=cv2.INTER_AREA)
    combined = cv2.hconcat([overlay_resized, depth_resized])
    print(
        f"depth_w={depth_w}, depth_h={depth_h}, overlay_w={overlay_w}, overlay_h={overlay_h}"
    )
    cv2.imshow("Semantic Segmentation", combined)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == '__main__':
    display_segment()
    # with ServerApp() as app:
    #     app.run()
