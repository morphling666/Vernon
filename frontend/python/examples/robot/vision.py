from dataclasses import dataclass
import cv2
import torch
from depth_anything_v2.dpt import (
    DepthAnythingV2,
)  # make sure repo is in PYTHONPATH
from depth_anything_3.api import DepthAnything3
import urllib.request
import os
import numpy as np
import threading
from queue import Queue
from fastapi import FastAPI, Request
import uvicorn
import time
import math
from aiortc import RTCPeerConnection, RTCSessionDescription
from aiortc.contrib.media import MediaRelay
from starlette.responses import HTMLResponse
from transformers import (
    AutoImageProcessor,
    Mask2FormerForUniversalSegmentation,
    AutoModelForDepthEstimation,
)
from engine.render.camera import CVCamera
from engine.utils.transform import Transform3D
from engine.scene.landscape import Points, PointsCloud
from engine.scene.planet import Anchor, GlobalPosition, Planet
from engine.system import System
from engine.application import Application

MODEL_URL = "https://huggingface.co/depth-anything/Depth-Anything-V2-Small/resolve/main/depth_anything_v2_vits.pth"
MODEL_PATH = "depth_anything_v2_vits.pth"
EARTH_RADIUS = 6371000


@dataclass
class VisionFrame:
    image: np.ndarray
    camera: CVCamera
    anchor: GlobalPosition
    time_stamp: float


def fake_camera_param(width, height):
    fov_y_deg = 60  # approximate vertical FOV
    fov_y_rad = math.radians(fov_y_deg)

    fy = height / (2 * math.tan(fov_y_rad / 2))
    fx = fy  # assume square pixels
    cx = width / 2
    cy = height / 2
    return CVCamera(fx, fy, cx, cy, Transform3D())


class VisionSystem(System):

    def __init__(self) -> None:
        super().__init__()
        self.device = "cuda" if torch.cuda.is_available() else "cpu"

        # Download if not exists
        if not os.path.exists(MODEL_PATH):
            print(f"Downloading model to {MODEL_PATH}...")
            urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
            print("Download complete.")
        # Load Depth Anything model
        # depth_model = DepthAnything3.from_pretrained(
        #     "depth-anything/DA3Metric-Large")
        # self.depth_model = depth_model.to(self.device)
        # self.depth_model.eval()
        # metric3d_vit_small, metric3d_vit_large, metric3d_vit_giant2
        depth_model = torch.hub.load(
            "yvanyin/metric3d", "metric3d_vit_small", pretrain=True
        )
        self.depth_model = depth_model.to(self.device)
        self.depth_model.eval()
        # self.depth_model = DepthAnythingV2(encoder='vits',
        #                                    features=64,
        #                                    out_channels=[48, 96, 192, 384])
        # self.depth_model.load_state_dict(
        #     torch.load(MODEL_PATH, map_location=self.device))
        # self.depth_model.to(self.device)
        # self.depth_model.eval()
        # ---------------- SegFormer ----------------

        # Load pretrained Mask2Former for ADE20K
        self.seg_processor = AutoImageProcessor.from_pretrained(
            "facebook/mask2former-swin-large-ade-panoptic"
        )
        self.seg_model = (
            Mask2FormerForUniversalSegmentation.from_pretrained(
                "facebook/mask2former-swin-large-ade-panoptic"
            )
            .to(self.device)
            .eval()
        )
        # semantic labels
        self.seg_id2label = self.seg_model.config.id2label
        # for cls_id, cls_name in self.detect_model.names.items():
        #     print(f"yolo id={cls_id}, label={cls_name}")
        # for k, v in self.seg_id2label.items():
        #     print(f"id={k},label={v}")

        self.road_img = cv2.imread(
            os.path.join(
                os.path.dirname(os.path.abspath(__file__)), "river_road.jpg"
            )
        )

        self.planet = Planet(EARTH_RADIUS)
        # instance name(seg id), terrian position, aabb, transform
        self.objects = []
        self.num_classes = len(self.seg_id2label)
        np.random.seed(42)
        self.seg_color_map = np.random.randint(
            0, 255, size=(self.num_classes, 3), dtype=np.uint8
        )
        self.frames = Queue()
        # fake input
        self.frames.put(
            VisionFrame(
                self.road_img,
                fake_camera_param(
                    self.road_img.shape[1], self.road_img.shape[0]
                ),
                GlobalPosition(0, 0, 0),
                0,
            )
        )
        self.terrians = Queue()

    # def start(self):
    #     # load builtin assets
    #     self.scene.load_builtin_assets()
    #     # load chunks near camera pos
    #     self.scene.load_landscape()

    def infer_depth(self, frame, extrinsics=None, intrinsics=None):
        # 2. Resize (simple & robust)
        h, w = frame.shape[:2]
        target = 640
        scale = target / max(h, w)
        rgb = cv2.resize(frame, (int(w * scale), int(h * scale)))

        # 3. To tensor
        rgb = torch.from_numpy(rgb).float().permute(2, 0, 1)

        # 4. Normalize (ImageNet-like, simpler than official)
        rgb = rgb / 255.0
        mean = torch.tensor([0.485, 0.456, 0.406])[:, None, None]
        std = torch.tensor([0.229, 0.224, 0.225])[:, None, None]
        rgb = (rgb - mean) / std

        rgb = rgb.unsqueeze(0).to(self.device)

        # 5. Inference
        with torch.no_grad():
            pred_depth, confidence, _ = self.depth_model.inference(
                {"input": rgb}
            )

        # 6. Output (meters)
        depth = pred_depth[0, 0].cpu().numpy()
        confidence = confidence[0, 0].cpu().numpy()
        print(f"confidence={confidence.shape}")
        print(f"depth={depth.shape}")
        return depth, confidence
        # return depth, confidence[0, 0].cpu().numpy()

    def infer_panoptic(self, frame_bgr):
        frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)

        inputs = self.seg_processor(images=frame_rgb, return_tensors="pt").to(
            self.device
        )

        with torch.no_grad():
            outputs = self.seg_model(**inputs)

        panoptic_result = self.seg_processor.post_process_panoptic_segmentation(
            outputs, target_sizes=[frame_rgb.shape[:2]]
        )[0]

        return panoptic_result["segmentation"], panoptic_result["segments_info"]

    def extract_building_aabbs(self, segmentation, segments_info):
        aabbs = []

        for seg in segments_info:
            label_id = seg["label_id"]
            label_name = self.seg_model.config.id2label[label_id]

            if label_name != "building":
                continue

            seg_id = seg["id"]
            mask = (segmentation == seg_id).cpu().numpy()

            ys, xs = np.where(mask)
            if len(xs) < 200:
                continue

            x1, x2 = xs.min(), xs.max()
            y1, y2 = ys.min(), ys.max()

            aabbs.append(
                {
                    "label": label_name,
                    "bbox": (x1, y1, x2, y2),
                    "score": seg.get("score", 1.0),
                }
            )

        return aabbs

    def draw_panoptic_boxes(self, img, aabbs):
        for obj in aabbs:
            x1, y1, x2, y2 = obj["bbox"]
            label = obj["label"]

            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(
                img,
                label,
                (x1, y1 - 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )

    def panoptic_to_color(self, segmentation, segments_info, color_map=None):
        """
        segmentation: HxW tensor of instance IDs
        segments_info: list of segment metadata
        color_map: optional dict {segment_id: color}, otherwise random
        """
        H, W = segmentation.shape
        canvas = np.zeros((H, W, 3), dtype=np.uint8)

        if color_map is None:
            color_map = {}
            for seg in segments_info:
                seg_id = seg["id"]
                color_map[seg_id] = np.random.randint(0, 255, size=3)

        for seg in segments_info:
            seg_id = seg["id"]
            mask = (segmentation == seg_id).cpu().numpy()
            canvas[mask] = color_map[seg_id]

        return canvas, color_map

    def draw_panoptic_labels(self, img, segmentation, segments_info):
        for seg in segments_info:
            seg_id = seg["id"]
            label_id = seg["label_id"]
            label_name = self.seg_id2label[label_id]

            # optional: only show buildings
            # if label_name != "building":
            #     continue

            mask = (segmentation == seg_id).cpu().numpy()
            ys, xs = np.where(mask)
            if len(xs) == 0:
                continue

            # center of segment
            x = int(xs.mean())
            y = int(ys.mean())

            # draw label
            cv2.putText(
                img,
                label_name,
                (x, y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 0, 0),
                2,
                cv2.LINE_AA,
            )

            # optional: draw bounding box
            x1, x2 = xs.min(), xs.max()
            y1, y2 = ys.min(), ys.max()
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)

    def push_frame(self, frame):
        self.frames.put(frame)

    def update(self):
        # generate data for each frame
        while not self.frames.empty():
            begin = time.time()
            frame = self.frames.get()
            segmentation, segments_info = self.infer_panoptic(frame.image)

            # Depth estimation
            depth, confidence = self.infer_depth(
                cv2.cvtColor(frame.image, cv2.COLOR_BGR2RGB)
            )  # HxW raw depth map
            infer = time.time()
            image_h, image_w = frame.image.shape[:2]
            camera = frame.camera

            H_d, W_d = depth.shape
            # {type: {label_name: [pos, confidence]}}
            points_cloud = PointsCloud()
            for seg in segments_info:
                label_id = seg["label_id"]
                label_name = self.seg_id2label[label_id]

                target = (
                    points_cloud.terrain
                    if label_name in ["road", "bridge", "floor", "earth"]
                    else points_cloud.objects
                )
                if label_name in ["water", "sky", "river", "people"]:
                    continue
                seg_id = seg["id"]

                mask = (segmentation == seg_id).cpu().numpy()
                # (v,u) coordinates in segmentation resolution
                vs_s, us_s = np.where(mask)

                # map to depth resolution
                us_d = (us_s / image_w * W_d).astype(int)
                vs_d = (vs_s / image_h * H_d).astype(int)

                # clamp to valid range
                us_d = np.clip(us_d, 0, W_d - 1)
                vs_d = np.clip(vs_d, 0, H_d - 1)

                # get depth values
                depths = depth[vs_d, us_d]
                confs = confidence[vs_d, us_d]
                target[label_name] = Points(
                    camera.ndc_to_world(us_s, vs_s, depths), confs, label_name
                )

            terrain_data, mesh_data = self.planet.generate_chunk(
                points_cloud, Anchor(frame.anchor, camera.transform.rotation)
            )

            # tile_queue.put(tile_info)
            end = time.time()
            gap_ms = (end - begin) * 1000
            infer_ms = (infer - begin) * 1000
            # print(f"frame ts={frame.time_stamp*1000:.3f} ms")
            print(f"infer time={infer_ms:.3f} ms,elapse time={gap_ms:.3f} ms")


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
                            VisionFrame(img, time.time())
                        )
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
        web_thread = threading.Thread(
            target=self._rtc_server.start, daemon=True
        )
        web_thread.start()
        id = self.add_system(system=vison_system)
        print(f"system id={id}")


def display_segment():
    sys = VisionSystem()
    sys.update()
    # img = sys.road_img  # BGR image (H,W,3)
    # # segment
    # print(f"img shape={img.shape}")
    # segmentation, segments_info = sys.infer_panoptic(img)
    # color_seg, color_map = sys.panoptic_to_color(segmentation, segments_info)
    # overlay = cv2.addWeighted(img, 0.4, color_seg, 0.6, 0)
    # sys.draw_panoptic_labels(overlay, segmentation, segments_info)

    # # depth
    # depth, confidence = sys.infer_depth(
    #     cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    # )  # HxW raw depth map

    # # Option 1: percentile-based clipping (recommended)
    # vmin = np.percentile(depth, 5)
    # vmax = np.percentile(depth, 95)
    # depth_clip = np.clip(depth, vmin, vmax)

    # # Option 2: log scaling (good for wide range)
    # depth_log = np.log1p(depth_clip)

    # # Normalize 0-255
    # depth_display = (
    #     255
    #     * (depth_log - depth_log.min())
    #     / (depth_log.max() - depth_log.min())
    # )
    # depth_display = depth_display.astype(np.uint8)

    # # Apply colormap
    # depth_display = cv2.applyColorMap(depth_display, cv2.COLORMAP_JET)

    # scale = 0.4  # 50%
    # depth_h, depth_w = depth_display.shape[:2]

    # depth_resized = cv2.resize(
    #     depth_display,
    #     (int(depth_w * scale), int(depth_h * scale)),
    #     interpolation=cv2.INTER_AREA,
    # )
    # overlay_h, overlay_w = overlay.shape[:2]

    # overlay_resized = cv2.resize(
    #     overlay,
    #     (int(overlay_w * scale), int(overlay_h * scale)),
    #     interpolation=cv2.INTER_AREA,
    # )
    # # combined = cv2.hconcat([overlay_resized, depth_resized])
    # camera = fake_camera_param(overlay_w, overlay_h)
    # H_d, W_d = depth.shape
    # world_pos = []
    # for seg in segments_info:
    #     label_id = seg["label_id"]
    #     label_name = sys.seg_model.config.id2label[label_id]

    #     if label_name not in ["plant", "road", "bridge"]:
    #         continue
    #     seg_id = seg["id"]

    #     mask = (segmentation == seg_id).cpu().numpy()
    #     # (v,u) coordinates in segmentation resolution
    #     vs_s, us_s = np.where(mask)

    #     # map to depth resolution
    #     us_d = (us_s / overlay_w * W_d).astype(int)
    #     vs_d = (vs_s / overlay_h * H_d).astype(int)

    #     # clamp to valid range
    #     us_d = np.clip(us_d, 0, W_d - 1)
    #     vs_d = np.clip(vs_d, 0, H_d - 1)

    #     # get depth values
    #     depths = depth[vs_d, us_d]
    #     print(
    #         f"u shape={us_s.shape} v shape={vs_s.shape}, depth shape={depths.shape}"
    #     )
    #     world_pos.append(camera.ndc_to_world(us_s, vs_s, depths))
    #     # for u, v, z in zip(us_s, vs_s, depths):
    #     #     world_pos.append(camera.ndc_to_world(u, v, z))
    # print(f"world_pos={len(world_pos)}")
    # # Combine all 3D points into a single array
    # # all_points = np.vstack(world_pos)  # shape: (N, 3)
    # all_points = np.hstack(world_pos)  # shape: (3, N)
    # print(f"all_points={all_points.shape}")
    # # Write to text file
    # output_file = "points_3d.txt"
    # with open(output_file, "w") as f:
    #     for pt in all_points.T:
    #         f.write(f"{pt[0]} {pt[1]} {pt[2]}\n")

    # print(f"Saved {all_points.shape[0]} 3D points to {output_file}")
    # print(
    #     f"depth_w={depth_w}, depth_h={depth_h}, overlay_w={overlay_w}, overlay_h={overlay_h}"
    # )
    # cv2.imshow("Semantic Segmentation", overlay_resized)
    # cv2.waitKey(0)
    # cv2.destroyAllWindows()


if __name__ == "__main__":
    display_segment()
    # with ServerApp() as app:
    #     app.run()
