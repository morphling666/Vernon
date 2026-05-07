import argparse
import json
import math
import multiprocessing as mp
import os
import struct
import subprocess
import sys
import time
from dataclasses import dataclass
from queue import Empty, Full

import cv2
import numpy as np
import torch
import uvicorn
from engine.application import Application
from engine.render.camera import CVCamera
from engine.scene.landscape import PointsCloud
from engine.scene.planet import GlobalPosition, Planet
from engine.system import System
from engine.utils.transform import Transform3D
from fastapi import FastAPI, HTTPException, Request, Response
from transformers import (
    AutoImageProcessor,
    Mask2FormerForUniversalSegmentation,
)

EARTH_RADIUS = 6371000
DEBUG_OUTPUT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "vision_debug"
)
TERRAIN_OUTPUT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "terrain_data"
)


def chunk_file_path(
    user_id: str, fid: int, lod: int, u_idx: int, v_idx: int
) -> str:
    # Single source of truth for the on-disk layout. Producer and consumer
    # MUST agree on this; if you change the layout, update both sides.
    # return os.path.join(
    #     TERRAIN_OUTPUT_DIR,
    #     str(user_id),
    #     f"face{fid}",
    #     f"lod{lod}_u{u_idx}_v{v_idx}.bin",
    # )
    return os.path.join(
        TERRAIN_OUTPUT_DIR,
        f"face{fid}",
        f"lod{lod}_u{u_idx}_v{v_idx}.bin",
    )


@dataclass
class VisionFrame:
    image: np.ndarray
    camera: CVCamera
    anchor: GlobalPosition
    timestamp: float


def try_push(q: mp.Queue, item) -> bool:
    try:
        q.put_nowait(item)
        return True
    except Full:
        return False


def to_jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, tuple):
        return [to_jsonable(item) for item in value]
    if isinstance(value, list):
        return [to_jsonable(item) for item in value]
    if isinstance(value, dict):
        return {key: to_jsonable(item) for key, item in value.items()}
    return value


def save_debug_packet(timestamp: float, packet: dict, image_file: str) -> None:
    """Dump packet metadata to JSON for offline replay.

    The image bytes themselves are NOT inlined — they're saved separately by
    save_debug_image() to keep the JSON human-readable and the picture
    viewable in any image tool. The JSON stores the image filename so
    load_debug_packet() can reattach the bytes.

    Pair this call with save_debug_image() using the same `timestamp`.
    """
    os.makedirs(DEBUG_OUTPUT_DIR, exist_ok=True)

    metadata = {
        "image_file": image_file,
        "timestamp": packet["timestamp"],
        "latitude": packet["latitude"],
        "longitude": packet["longitude"],
        "altitude": packet["altitude"],
        "fx": packet["fx"],
        "fy": packet["fy"],
        "cx": packet["cx"],
        "cy": packet["cy"],
        "rotation": packet["rotation"],
        "translation": packet["translation"],
    }

    json_path = os.path.join(
        DEBUG_OUTPUT_DIR, f"packet_{int(timestamp * 1000)}.json"
    )
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(metadata, f, indent=2)


def load_debug_frame(json_path: str) -> "VisionFrame | None":
    """Reload a debug capture as a VisionFrame ready for process_frame().

    Reads `packet_<ms>.json` plus its sidecar image, decodes the bytes, and
    rebuilds the same VisionFrame `_frame_from_packet` would produce live.
    Returns None if the image can't be decoded (matches the live contract).
    """
    with open(json_path, "r", encoding="utf-8") as f:
        meta = json.load(f)

    image_path = os.path.join(os.path.dirname(json_path), meta["image_file"])
    img = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if img is None:
        print(f"[vision] WARN failed to read {image_path!r}")
        return None

    transform = Transform3D(
        translate=np.array(meta["translation"], dtype=float),
        rotation=np.array(meta["rotation"], dtype=np.float32),
    )
    camera = CVCamera(meta["fx"], meta["fy"], meta["cx"], meta["cy"], transform)
    anchor = GlobalPosition(
        latitude=meta["latitude"],
        longitude=meta["longitude"],
        altitude=meta["altitude"],
    )
    return VisionFrame(img, camera, anchor, meta["timestamp"])


def save_debug_image(timestamp: float, image) -> str:
    """Save an uploaded frame to the debug dir, preserving original format.

    Accepts either:
      - raw encoded bytes (PNG or JPEG) — written straight to disk, no
        re-encoding, so PNG stays lossless and JPEG doesn't lose quality.
      - a decoded BGR ndarray — saved as JPEG (legacy fallback path).
    """
    os.makedirs(DEBUG_OUTPUT_DIR, exist_ok=True)
    stem = os.path.join(DEBUG_OUTPUT_DIR, f"frame_{int(timestamp * 1000)}")
    image_file = f"{stem}.jpg"
    if isinstance(image, (bytes, bytearray, memoryview)):
        data = bytes(image)
        if data.startswith(b"\x89PNG\r\n\x1a\n"):
            ext = "png"
        elif data.startswith(b"\xff\xd8\xff"):
            ext = "jpg"
        else:
            # Unknown magic: dump as .bin so the bytes aren't lost, but make
            # it obvious in the filename that decoding will need a sniff.
            ext = "bin"
        image_file = f"{stem}.{ext}"
        with open(image_file, "wb") as f:
            f.write(data)
        return image_file

    cv2.imwrite(image_file, image)
    return image_file


def save_debug_depth(timestamp: float, depth: np.ndarray) -> None:
    os.makedirs(DEBUG_OUTPUT_DIR, exist_ok=True)
    stem = os.path.join(DEBUG_OUTPUT_DIR, f"depth_{int(timestamp * 1000)}")

    finite = depth[np.isfinite(depth)]
    if finite.size == 0:
        return

    vmin, vmax = np.percentile(finite, [1, 99])
    if vmax <= vmin:
        preview = np.zeros(depth.shape, dtype=np.uint8)
    else:
        preview = np.clip((depth - vmin) / (vmax - vmin), 0.0, 1.0)
        preview = (preview * 255).astype(np.uint8)
    cv2.imwrite(stem + ".png", preview)


def save_debug_segment(
    timestamp: float,
    image: np.ndarray,
    segmentation,
    segments_info: list,
    id2label: dict,
    color_map: np.ndarray,
    alpha: float = 0.5,
) -> None:
    """Save a panoptic-segmentation overlay with per-class color + label text.

    image:         BGR frame the segmentation was computed on (HxWx3 uint8).
    segmentation:  HxW tensor of segment IDs (matches `segments_info`).
    segments_info: list of {"id", "label_id", ...} dicts from the panoptic head.
    id2label:      {label_id: label_name} mapping.
    color_map:     (num_classes, 3) uint8 array indexed by label_id.
    alpha:         blend weight of the color mask over the original image.
    """
    os.makedirs(DEBUG_OUTPUT_DIR, exist_ok=True)
    path = os.path.join(DEBUG_OUTPUT_DIR, f"seg_{int(timestamp * 1000)}.jpg")

    if hasattr(segmentation, "cpu"):
        seg_np = segmentation.cpu().numpy()
    else:
        seg_np = np.asarray(segmentation)

    H, W = seg_np.shape[:2]
    if image.shape[:2] != (H, W):
        base = cv2.resize(image, (W, H), interpolation=cv2.INTER_LINEAR)
    else:
        base = image.copy()

    color_canvas = np.zeros((H, W, 3), dtype=np.uint8)
    for seg in segments_info:
        seg_id = seg["id"]
        label_id = seg["label_id"]
        mask = seg_np == seg_id
        if not mask.any():
            continue
        color_canvas[mask] = color_map[label_id]

    overlay = cv2.addWeighted(base, 1.0 - alpha, color_canvas, alpha, 0.0)

    # Scale font with image size so labels are legible at 720p and 4K alike.
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = max(0.7, min(W, H) / 720.0)
    thickness = max(2, int(round(font_scale * 2)))
    pad = max(2, int(round(font_scale * 4)))

    for seg in segments_info:
        seg_id = seg["id"]
        label_id = seg["label_id"]
        label_name = id2label.get(label_id, str(label_id))

        mask = seg_np == seg_id
        ys, xs = np.where(mask)
        if xs.size == 0:
            continue

        cx = int(xs.mean())
        cy = int(ys.mean())

        (tw, th), baseline = cv2.getTextSize(
            label_name, font, font_scale, thickness
        )

        # Center text on the centroid, then clamp inside the image so labels
        # touching the border stay fully visible.
        x = int(np.clip(cx - tw // 2, pad, W - tw - pad))
        y = int(np.clip(cy + th // 2, th + pad, H - baseline - pad))

        # Filled background plate keeps text readable on any mask color.
        cv2.rectangle(
            overlay,
            (x - pad, y - th - pad),
            (x + tw + pad, y + baseline + pad),
            (0, 0, 0),
            cv2.FILLED,
        )
        cv2.putText(
            overlay,
            label_name,
            (x, y),
            font,
            font_scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA,
        )

    cv2.imwrite(path, overlay)


def fake_camera_param(width, height):
    fov_y_deg = 60  # approximate vertical FOV
    fov_y_rad = math.radians(fov_y_deg)

    fy = height / (2 * math.tan(fov_y_rad / 2))
    fx = fy  # assume square pixels
    cx = width / 2
    cy = height / 2
    return CVCamera(fx, fy, cx, cy, Transform3D())


class VisionSystem(System):
    def __init__(self, frame_queue: mp.Queue) -> None:
        super().__init__()
        self.device = "cuda" if torch.cuda.is_available() else "cpu"

        # Download if not exists
        # if not os.path.exists(MODEL_PATH):
        #     print(f"Downloading model to {MODEL_PATH}...")
        #     urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
        #     print("Download complete.")
        # Load Depth Anything model
        # depth_model = DepthAnything3.from_pretrained(
        #     "depth-anything/DA3Metric-Large")
        # self.depth_model = depth_model.to(self.device)
        # self.depth_model.eval()
        # metric3d_vit_small, metric3d_vit_large, metric3d_vit_giant2
        depth_model = torch.hub.load(
            "yvanyin/metric3d", "metric3d_vit_giant2", pretrain=True
        )
        self.depth_model = depth_model.to(self.device)
        self.depth_model.eval()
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
        self.terrain_label = [
            "floor",
            "road",
            "sidewalk",
            "runway",
            "bridge",
            "earth",
            "dirt track",
            "path",
            "land",
            "grass",
            "field",
            "sand",
            "water",
            "sea",
            "river",
            "lake",
            "swimming pool",
        ]
        self.skip_label = [
            "water",
            "sky",
            "people",
            "ceiling",
            "waterfall",
            "pier",
        ]
        # for cls_id, cls_name in self.detect_model.names.items():
        #     print(f"yolo id={cls_id}, label={cls_name}")
        # for k, v in self.seg_id2label.items():
        #     print(f"id={k},label={v}")

        self.planet = Planet(EARTH_RADIUS, 17, 8, TERRAIN_OUTPUT_DIR)
        # instance name(seg id), terrian position, aabb, transform
        self.objects = []
        self.num_classes = len(self.seg_id2label)
        np.random.seed(42)
        self.seg_color_map = np.random.randint(
            0, 255, size=(self.num_classes, 3), dtype=np.uint8
        )

        self.frame_queue = frame_queue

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

    def _frame_from_packet(self, packet: dict) -> VisionFrame | None:
        encoded = np.frombuffer(packet["image_data"], dtype=np.uint8)
        img = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if img is None:
            print("[vision] WARN failed to decode uploaded image")
            return None
        if False:
            # Pass the raw bytes (not the decoded ndarray) so the on-disk file
            # keeps the client's original format — PNG stays lossless, and JPEG
            # avoids a second round of generation-loss compression.
            image_file = save_debug_image(
                packet["timestamp"], packet["image_data"]
            )
            # Sidecar JSON with intrinsics/extrinsics/anchor lets us re-run the
            # whole pipeline offline without the UE client. See iter_debug_packets.
            save_debug_packet(packet["timestamp"], packet, image_file)

        transform = Transform3D(
            translate=np.array(packet["translation"], dtype=float),
            rotation=np.array(packet["rotation"], dtype=np.float32),
        )
        camera = CVCamera(
            packet["fx"],
            packet["fy"],
            packet["cx"],
            packet["cy"],
            transform,
        )
        anchor = GlobalPosition(
            latitude=packet["latitude"],
            longitude=packet["longitude"],
            altitude=packet["altitude"],
        )
        print(
            f"lat={anchor.latitude}, ",
            f"lon={anchor.longitude}, ",
            f"alt={anchor.altitude}",
        )
        print(f"fx={camera.fx}, fy={camera.fy}, cx={camera.cx}, cy={camera.cy}")
        print(
            f"rotation={camera.transform.rotation}, "
            f"translation={camera.transform.translate}"
        )
        return VisionFrame(img, camera, anchor, packet["timestamp"])

    def process_frame(self, frame: VisionFrame):
        segmentation, segments_info = self.infer_panoptic(frame.image)

        # Depth estimation
        depth, confidence = self.infer_depth(
            cv2.cvtColor(frame.image, cv2.COLOR_BGR2RGB)
        )  # HxW raw depth map
        # save_debug_depth(frame.timestamp, depth)
        # save_debug_segment(
        #     frame.timestamp,
        #     frame.image,
        #     segmentation,
        #     segments_info,
        #     self.seg_id2label,
        #     self.seg_color_map,
        # )

        image_h, image_w = frame.image.shape[:2]
        camera = frame.camera

        H_d, W_d = depth.shape
        # {type: {label_name: [pos, confidence]}}
        points_cloud = PointsCloud()
        for seg in segments_info:
            label_id = seg["label_id"]
            label_name = self.seg_id2label[label_id]

            if label_name in self.skip_label:
                continue
            is_terrain = label_name in self.terrain_label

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
            world_pos = camera.ndc_to_world(us_s, vs_s, depths)
            if is_terrain:
                points_cloud.add_terrain_points(label_name, world_pos, confs)
            else:
                points_cloud.add_object_points(label_name, world_pos, confs)

        return self.planet.generate_chunk(points_cloud, frame.anchor)

    def update(self):
        try:
            packet = self.frame_queue.get_nowait()
        except Empty:
            return

        begin = time.time()
        frame = self._frame_from_packet(packet)
        if frame is None:
            return

        self.process_frame(frame)

        end = time.time()
        gap_ms = (end - begin) * 1000
        print(f"elapse time={gap_ms:.3f} ms")


class Server:
    # Chat / LLM / TTS live in a SEPARATE process (chat_server_standalone.py
    # on port 8080) because Vernon's C++ engine dispatches System callbacks
    # into Python every tick, holding the GIL long enough that any Python
    # code in this process (funasr glue, TTS wrappers, etc.) gets starved.
    # Fix: physical isolation. The engine runs here, ASR runs there. This
    # process reverse-proxies the chat endpoints so the external client
    # (and ngrok) only sees a single URL.
    CHAT_UPSTREAM = "http://127.0.0.1:8080"
    # Routes currently registered in chat_server.py. Add to this tuple
    # when ChatServer grows more endpoints.
    #   - exact = only this path, no /{rest:path} suffix (safe for "/")
    #   - prefix = exact + /{rest:path} variant (e.g. /llm/chat works once
    #     ChatServer grows an /llm/* family)
    CHAT_PROXY_EXACT_PATHS = (
        "/",
        "/process_audio_with_voice_stream",
    )
    CHAT_PROXY_PREFIX_PATHS = ()

    def __init__(
        self,
        frame_queue: mp.Queue,
        host="0.0.0.0",
        port=8000,
    ):
        self.frame_queue = frame_queue
        self.host = host
        self.port = port
        self.app = FastAPI()
        self._register_routes()
        self._register_chat_proxy()

    def _register_routes(self):
        # UE5.7 with LWC: FRotator and FVector are 3 doubles each, but the wire
        # format the client now sends does NOT use those types — it ships an
        # OpenCV-convention pose computed on-device:
        #
        #   double Anchor.Lat / Lon / Alt        (24)
        #   uint8  Mode                           (1)   0=GPSPreferred, 1=SlamFallback
        #   float  Intrinsics.Fx / Fy / Cx / Cy  (16)  (already rotated to match image)
        #   float  R[9]   row-major, camera->world (36)  proper rotation, det=+1
        #   float  t[3]   meters                    (12)  camera origin in ENU world
        #   uint32 ImageBytes                       (4)
        #   uint8 * ImageBytes                      JPEG OR PNG bytes
        # Header total = 93 bytes.
        #
        # Conventions baked into R, t (must match ARTrackerActor.cpp::ComputeOpenCVCameraPose):
        #   - CV camera (after the upright image rotation): +X right, +Y down, +Z forward.
        #   - ENU world: +X east, +Y north, +Z up.
        #   - Pose is camera-to-world: P_world = R @ P_cam + t  (t in meters).
        _ARTRACKER_FMT = "<dddBffff9f3fI"
        _ARTRACKER_HEADER_SIZE = struct.calcsize(_ARTRACKER_FMT)

        @self.app.head("/upload")
        async def upload_head():
            # UE client prewarms the TCP+TLS socket with a HEAD on BeginPlay.
            return None

        @self.app.post("/upload")
        async def upload(request: Request):
            try:
                body = await request.body()
            except Exception as exc:
                print(f"[upload] invalid body: {exc!r}", flush=True)
                return {"result": False, "message": "Invalid body"}

            if len(body) < _ARTRACKER_HEADER_SIZE:
                raise HTTPException(
                    400,
                    f"payload too small: {len(body)} < {_ARTRACKER_HEADER_SIZE}",
                )
            fields = struct.unpack(
                _ARTRACKER_FMT, body[:_ARTRACKER_HEADER_SIZE]
            )
            (
                lat,
                lon,
                alt,
                mode,
                fx,
                fy,
                cx,
                cy,
                r00,
                r01,
                r02,
                r10,
                r11,
                r12,
                r20,
                r21,
                r22,
                tx,
                ty,
                tz,
                image_bytes,
            ) = fields
            expected = _ARTRACKER_HEADER_SIZE + image_bytes
            if len(body) != expected:
                raise HTTPException(
                    400,
                    f"length mismatch: got {len(body)}, "
                    f"header says {_ARTRACKER_HEADER_SIZE}+{image_bytes}={expected}",
                )
            image_data = body[_ARTRACKER_HEADER_SIZE:]
            if image_bytes > 0:
                # Sniff the magic header. Both PNG (\x89PNG\r\n\x1a\n) and JPEG
                # (\xff\xd8\xff) are accepted; the client picks based on the
                # bUsePngLossless UPROPERTY. Reject anything else loudly so a
                # corrupted/misframed payload doesn't silently get saved as ".jpg".
                if not (
                    image_data.startswith(b"\xff\xd8\xff")
                    or image_data.startswith(b"\x89PNG\r\n\x1a\n")
                ):
                    raise HTTPException(
                        400,
                        f"unknown image format (first 8 bytes: {image_data[:8]!r})",
                    )
                packet = {
                    "image_data": image_data,
                    "latitude": lat,
                    "longitude": lon,
                    "altitude": alt,
                    "fx": fx,
                    "fy": fy,
                    "cx": cx,
                    "cy": cy,
                    "rotation": [
                        [r00, r01, r02],
                        [r10, r11, r12],
                        [r20, r21, r22],
                    ],
                    "translation": [tx, ty, tz],
                    "timestamp": time.time(),
                }
                result = try_push(self.frame_queue, packet)
                message = "Upload success" if result else "Frame queue is full"
                return {"result": result, "message": message}

            return {"result": False, "message": "No image data"}

        @self.app.post("/get_chunks")
        async def get_chunks(request: Request):
            try:
                payload = await request.json()
            except Exception as exc:
                print(f"[get_chunks] invalid json body: {exc!r}", flush=True)
                return Response(
                    struct.pack("<I", 0), media_type="application/octet-stream"
                )
            # make user_id exist now
            user_id = payload.get("user_id", 0)
            if user_id is None:
                print("[get_chunks] missing user_id in payload", flush=True)
                return Response(
                    struct.pack("<I", 0), media_type="application/octet-stream"
                )
            visible_set = payload.get("visible_set", [])
            print(
                f"get_chunks user={user_id} "
                f"requested {len(visible_set)} chunks",
                flush=True,
            )

            # Read each .bin straight off disk. Missing files are skipped
            # silently — the client just won't get that chunk this round
            # and will re-request later. No DB needed: the filename IS the
            # primary key.
            chunks = []
            for item in visible_set:
                fid = int(item["fid"])
                lod = int(item["lod"])
                u_idx = int(item["u_idx"])
                v_idx = int(item["v_idx"])
                path = chunk_file_path(user_id, fid, lod, u_idx, v_idx)
                try:
                    with open(path, "rb") as f:
                        data = f.read()
                except FileNotFoundError:
                    continue
                except OSError as exc:
                    print(
                        f"[get_chunks] cannot read {path!r}: {exc!r}",
                        flush=True,
                    )
                    continue
                chunks.append((fid, lod, u_idx, v_idx, data))

            body = bytearray()
            body += struct.pack("<I", len(chunks))
            for fid, lod, u_idx, v_idx, data in chunks:
                body += struct.pack("<IIIII", fid, lod, u_idx, v_idx, len(data))
                print(
                    f"send back data chunk fid={fid}, lod={lod}, "
                    f"u_idx={u_idx}, v_idx={v_idx}, data_len={len(data)}"
                )
                body += data
            return Response(bytes(body), media_type="application/octet-stream")

    def _register_chat_proxy(self):
        # Forward chat endpoints to the standalone chat server process.
        # Streaming is critical: /process_audio_with_voice_stream emits PCM
        # chunks progressively, so we proxy bidirectionally in streaming mode
        # and never buffer the body.
        import httpx
        from fastapi import Request as _Req
        from starlette.responses import StreamingResponse

        upstream = self.CHAT_UPSTREAM
        # Shared client with keep-alive so every request doesn't pay for a
        # fresh TCP handshake to localhost.
        client = httpx.AsyncClient(timeout=httpx.Timeout(300.0, connect=5.0))

        async def _proxy(request: _Req):
            target_url = upstream + request.url.path
            if request.url.query:
                target_url += "?" + request.url.query

            # Drop hop-by-hop headers; forward everything else so X-Preset,
            # ngrok-skip-browser-warning, etc. reach the chat server.
            hop = {"host", "content-length", "transfer-encoding", "connection"}
            fwd_headers = {
                k: v for k, v in request.headers.items() if k.lower() not in hop
            }

            body = await request.body()
            upstream_req = client.build_request(
                request.method,
                target_url,
                headers=fwd_headers,
                content=body,
            )
            resp = await client.send(upstream_req, stream=True)

            # Pass-through streaming body; bytes go straight from upstream
            # to the external client without landing in our GIL-sensitive
            # Python code.
            async def _body_iter():
                try:
                    async for chunk in resp.aiter_raw():
                        yield chunk
                finally:
                    await resp.aclose()

            resp_headers = {
                k: v for k, v in resp.headers.items() if k.lower() not in hop
            }
            return StreamingResponse(
                _body_iter(),
                status_code=resp.status_code,
                headers=resp_headers,
                media_type=resp.headers.get("content-type"),
            )

        methods = ["GET", "POST", "PUT", "DELETE", "PATCH", "OPTIONS"]
        for path in self.CHAT_PROXY_EXACT_PATHS:
            self.app.add_api_route(path, _proxy, methods=methods)
        for path in self.CHAT_PROXY_PREFIX_PATHS:
            self.app.add_api_route(path, _proxy, methods=methods)
            self.app.add_api_route(
                path + "/{rest:path}",
                _proxy,
                methods=methods,
            )

    def start(self):
        uvicorn.run(
            self.app,
            host=self.host,
            port=self.port,
            reload=False,
        )


class ServerApp(Application):
    def __init__(self, frame_queue: mp.Queue):
        super().__init__()
        vison_system = VisionSystem(frame_queue)
        id = self.add_system(system=vison_system)
        print(f"system id={id}")


def spawn_chat_server():
    # Run chat / ASR / LLM / TTS in its own Python process so it does not
    # share the GIL with Vernon's main-thread tick loop.
    here = os.path.dirname(os.path.abspath(__file__))
    target = os.path.join(here, "chat_server.py")
    if not os.path.isfile(target):
        print(
            f"chat_server.py not found at {target}; "
            f"chat endpoints will return 502 until you start it manually."
        )
        return None

    creationflags = 0
    if os.name == "nt":
        creationflags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
    proc = subprocess.Popen(
        [sys.executable, target], creationflags=creationflags
    )
    print(
        f"Spawned chat server subprocess pid={proc.pid} "
        f"(listening on :8080, proxied via :8000)"
    )
    return proc


def terminate_subprocess(proc, name: str) -> None:
    if proc is None or proc.poll() is not None:
        return
    print(f"Terminating {name} pid={proc.pid}")
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)


def terminate_mp_process(proc: mp.Process, name: str) -> None:
    if proc is None or not proc.is_alive():
        return
    print(f"Terminating {name} pid={proc.pid}")
    proc.terminate()
    proc.join(timeout=5)
    if proc.is_alive():
        proc.kill()
        proc.join(timeout=5)


def run_fastapi_process(frame_queue):
    server = Server(frame_queue, host="0.0.0.0", port=8000)
    server.start()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Vernon vision pipeline")
    parser.add_argument(
        "--replay",
        type=str,
        default=None,
        metavar="PACKET_JSON",
        help=(
            "Path to a packet_*.json saved by save_debug_packet. When set, "
            "skip the chat/FastAPI servers and the engine tick loop and "
            "instead run the captured frame once through process_frame for "
            "offline heightmap/segmentation debugging."
        ),
    )
    args = parser.parse_args()

    ctx = mp.get_context("spawn")
    frame_queue = ctx.Queue(maxsize=2)

    if args.replay is not None:
        # Offline replay path: VisionSystem still needs a queue handle for
        # its constructor signature, but nothing actually puts to it — we
        # feed the loaded VisionFrame directly into process_frame.
        frame = load_debug_frame(args.replay)
        if frame is None:
            print(f"[vision] failed to load replay {args.replay!r}")
            sys.exit(1)
        vision_system = VisionSystem(frame_queue)
        vision_system.process_frame(frame)
        sys.exit(0)

    chat_proc = spawn_chat_server()
    api_proc = ctx.Process(
        target=run_fastapi_process,
        args=(frame_queue,),
        daemon=False,
    )
    api_proc.start()
    try:
        # run worker app
        with ServerApp(frame_queue) as app:
            app.run()
    except KeyboardInterrupt:
        print("Shutdown requested")
    finally:
        terminate_mp_process(api_proc, "FastAPI server")
        terminate_subprocess(chat_proc, "chat server")
        frame_queue.close()
        frame_queue.join_thread()
