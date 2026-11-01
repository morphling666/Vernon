import argparse
import json
import math
import multiprocessing as mp
import os
import struct
import subprocess
import sys
import time
from collections import OrderedDict
from dataclasses import dataclass
from pathlib import Path
from queue import Empty, Full

import cv2
import numpy as np
import torch
import uvicorn
from engine import api, application
from engine.location.local_frame import EARTH_RADIUS_M
from engine.location.osm_gis import GlobalPosition
from engine.location.placement import field_kernels, ground_kernels
from engine.location.region_cache import (
    DEFAULT_OSM_DATABASE_URL,
    OsmRegionDbService,
    redact_database_url,
)
from engine.pcg.bake import bake_partition
from engine.pcg.domains.planet import PlanetDomain
from engine.render.camera import CVCamera
from engine.scene.landscape import PointsCloud
from engine.scene.planet import Planet, TileIndex
from engine.scene.tile_sink import TileSink, partition_of
from engine.system import Clock, System
from engine.utils.transform import Transform3D
from fastapi import FastAPI, HTTPException, Request, Response
from transformers import (
    AutoImageProcessor,
    DepthProForDepthEstimation,
    DepthProImageProcessor,
    Mask2FormerForUniversalSegmentation,
)

from game_runtime import GameplayOrchestrator, placement_config
from pcg import EARTH_WORLD, load_sites, load_world_config

DEBUG_OUTPUT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "vision_debug"
)
TERRAIN_OUTPUT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "terrain_data"
)
# Coarse terrain-tile LOD whose lat/lon bbox defines the OSM interest region
# (and the cache key). lod13 tiles are ~1 km at Earth scale — small enough
# for one Overpass query, coarse enough to seed a base layer for lod16 leaves.
COARSE_OSM_LOD = 13
OSM_DATABASE_URL = os.environ.get(
    "VERNON_OSM_DATABASE_URL", DEFAULT_OSM_DATABASE_URL
)


def engine_build() -> str:
    """Git sha recorded in bake manifests; a recompute mismatch on the same
    build is a determinism bug."""
    override = os.environ.get("VERNON_ENGINE_BUILD")
    if override:
        return override
    try:
        out = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=os.path.dirname(os.path.abspath(__file__)),
            capture_output=True,
            text=True,
            check=True,
            timeout=5,
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    return out.stdout.strip()


def tile_file_path(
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
        f"lod{lod}_u{u_idx}_v{v_idx}.data.bin",
    )


def spawn_fields_folder_path() -> str:
    return os.path.join(TERRAIN_OUTPUT_DIR, "spawn_fields")


def spawn_field_file_path(field_id: int) -> str:
    return os.path.join(spawn_fields_folder_path(), f"{field_id:016d}.bin")


# Persistent "this coarse region has been baked & flushed" markers: the pcg
# `BakeManifest` of the tile's partition. Base terrain is shared by all users,
# so markers live in a global (non-per-user) folder. A marker's existence lets
# a later run/restart skip the re-bake: the tile .bin files are loaded lazily
# from disk by the engine. It is written LAST, so a crash mid-bake leaves no
# marker and the next visit re-bakes. Re-bake by wiping TERRAIN_OUTPUT_DIR
# (native tiles cannot be re-committed into the same storage).
def bake_marker_path(tile: TileIndex) -> str:
    return os.path.join(
        TERRAIN_OUTPUT_DIR,
        "pcg_manifests",
        f"face{tile.fid}",
        f"lod{tile.lod}_u{tile.u_idx}_v{tile.v_idx}.json",
    )


@dataclass
class VisionFrame:
    image: np.ndarray
    camera: CVCamera
    anchor: GlobalPosition
    timestamp: float


def _backproject_mask(
    mask: np.ndarray,
    depth: np.ndarray,
    confidence: np.ndarray,
    camera: CVCamera,
    image_h: int,
    image_w: int,
    *,
    erode_px: int = 0,
    min_depth: float = 0.3,
    max_depth: float | None = None,
    min_conf: float = 0.3,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Sample depth+confidence under `mask`, gate bad pixels, back-project.

    Returns (world_pos[3,N], confs[N], depths[N]) all aligned; N may be 0.

    `erode_px` and `max_depth` are caller knobs on purpose: terrain wants
    a 2 px erosion to kill the mixed-pixel ring at segment boundaries
    (biggest single source of monocular-depth noise) plus a far cap where
    metric depth becomes unreliable, while small object components can be
    only a few pixels wide and may legitimately sit far past that cap, so
    both default to off.
    """
    if erode_px > 0:
        k = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * erode_px + 1, 2 * erode_px + 1)
        )
        mask = cv2.erode(mask.astype(np.uint8), k).astype(bool)
    else:
        mask = np.asarray(mask, dtype=bool)

    empty = (
        np.empty((3, 0), dtype=np.float64),
        np.empty(0, dtype=np.float32),
        np.empty(0, dtype=np.float32),
    )
    if not mask.any():
        return empty

    h_d, w_d = depth.shape
    vs_s, us_s = np.where(mask)
    us_d = np.clip((us_s / image_w * w_d).astype(int), 0, w_d - 1)
    vs_d = np.clip((vs_s / image_h * h_d).astype(int), 0, h_d - 1)

    depths = depth[vs_d, us_d]
    confs = confidence[vs_d, us_d]

    good = np.isfinite(depths) & (depths > min_depth) & (confs > min_conf)
    if max_depth is not None:
        good &= depths < max_depth
    if not good.any():
        return empty

    us_s, vs_s = us_s[good], vs_s[good]
    depths, confs = depths[good], confs[good]
    world_pos = camera.ndc_to_world(us_s, vs_s, depths)
    return world_pos, confs, depths


# Half-weight depth for the 1/Z^2 heteroscedastic confidence weighting in
# the terrain branch. Monocular metric depth has roughly constant AbsRel
# (~5% for Metric3D ViT-G), so absolute height noise grows linearly with
# distance and variance grows with Z^2. Z0 = 10 m means a 10 m point gets
# half-weight, 30 m gets 1/10, 100 m gets 1/100 — far-field still
# contributes when there's nothing closer but never dominates the fit.
TERRAIN_DEPTH_WEIGHT_Z0 = 10.0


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


def _debug_dir(timestamp: float) -> str:
    """Per-frame debug folder: vision_debug/<timestamp_ms>/.

    All four debug artifacts (image / depth / segment / packet) for one
    frame go in here so they stay grouped on disk and can be inspected
    or pruned as a unit. Layout is fixed:

        vision_debug/<ts_ms>/
            image.<jpg|png|bin>   raw uploaded bytes, original format
            depth.jpg             8-bit normalized preview of metric depth
            segment.jpg           panoptic overlay with labels
            packet.json           intrinsics + extrinsics + anchor metadata

    `image.<ext>` keeps the source extension so PNG uploads stay lossless
    and JPEG uploads don't pay a second round of generation loss. The
    other two are previews and are always JPEG.
    """
    path = os.path.join(DEBUG_OUTPUT_DIR, str(int(timestamp * 1000)))
    os.makedirs(path, exist_ok=True)
    return path


def save_debug_packet(timestamp: float, packet: dict, image_file: str) -> None:
    """Dump packet metadata to JSON for offline replay.

    The image bytes themselves are NOT inlined — they're saved separately by
    save_debug_image() to keep the JSON human-readable and the picture
    viewable in any image tool. The JSON stores the image filename so
    load_debug_packet() can reattach the bytes.

    Pair this call with save_debug_image() using the same `timestamp`.
    """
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

    json_path = os.path.join(_debug_dir(timestamp), "packet.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(metadata, f, indent=2)


def load_debug_frame(json_path: str) -> "VisionFrame | None":
    """Reload a debug capture as a VisionFrame ready for process_frame().

    Reads `<ts>/packet.json` plus its sidecar image, decodes the bytes,
    and rebuilds the same VisionFrame `_frame_from_packet` would produce
    live. Returns None if the image can't be decoded (matches the live
    contract).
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
    """Save an uploaded frame to its per-frame debug dir, preserving format.

    Accepts either:
      - raw encoded bytes (PNG or JPEG) — written straight to disk, no
        re-encoding, so PNG stays lossless and JPEG doesn't lose quality.
      - a decoded BGR ndarray — saved as JPEG (legacy fallback path).

    Returns the file's basename only (e.g. "image.jpg") so packet.json can
    store a stable relative pointer that `load_debug_frame` resolves
    against the json's own directory.
    """
    folder = _debug_dir(timestamp)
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
        image_file = f"image.{ext}"
        with open(os.path.join(folder, image_file), "wb") as f:
            f.write(data)
        return image_file

    image_file = "image.jpg"
    cv2.imwrite(os.path.join(folder, image_file), image)
    return image_file


def save_debug_depth(timestamp: float, depth: np.ndarray) -> None:
    folder = _debug_dir(timestamp)

    finite = depth[np.isfinite(depth)]
    if finite.size == 0:
        return

    # 1st/99th percentile stretch beats min/max because a single bad
    # pixel (sky-misclassified Inf, or one floater) doesn't crush the
    # dynamic range of the preview.
    vmin, vmax = np.percentile(finite, [1, 99])
    if vmax <= vmin:
        preview = np.zeros(depth.shape, dtype=np.uint8)
    else:
        preview = np.clip((depth - vmin) / (vmax - vmin), 0.0, 1.0)
        preview = (preview * 255).astype(np.uint8)
    cv2.imwrite(os.path.join(folder, "depth.jpg"), preview)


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
    path = os.path.join(_debug_dir(timestamp), "segment.jpg")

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


# How long a user's reported visible_set is considered "active". After this
# many seconds of silence the entry is dropped, so disconnected clients stop
# pinning ancestor-bake work on the engine tick. Tuned to be long enough to
# survive a network hiccup but short enough that ghost users clear quickly.
VISIBLE_SET_TTL_SECONDS = 5.0

# The engine tick is an unthrottled C++ loop and every visible_state read is a
# Manager IPC round trip, so client bake demand is polled at this period.
BAKE_DEMAND_POLL_SECONDS = 1.0


@dataclass
class SharedStates:
    frame_queue: mp.Queue
    visible_state = None
    event_queue = None


class VisionSystem(System):
    def __init__(
        self,
        frame_queue: mp.Queue,
        visible_state=None,
    ) -> None:
        super().__init__()
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        # Shared Manager dict: { user_id: {"visible": [(fid, lod, u, v), ...],
        # "ts": float} }. Written by the FastAPI process on every /get_tiles
        # poll, read here at the top of run() to decide which ancestor LOD
        # tiles need rebaking. None means "no demand channel wired" — the
        # engine then only refreshes leaves (matches the pre-IPC behavior).
        self.visible_state = visible_state

        # Apple Depth Pro: zero-shot metric depth with the sharpest
        # boundaries currently available, ~0.3 s/frame on a 3090 at fp16.
        # Picked over Metric3D ViT-G because Metric3D's ~5% AbsRel turns
        # into multi-meter vertical noise past 20-30 m in our heightmap
        # (see TERRAIN_DEPTH_WEIGHT_Z0 / max_depth comments below) and
        # Depth Pro both shrinks that floor and produces crisper segment
        # boundaries, which matters for the per-segment plane fit.
        #
        # use_fov_model=False: the AR client already ships intrinsics, so
        # paying for Depth Pro's focal-length predictor is wasted memory.
        #
        # If Depth Pro turns out to be too slow / VRAM-hungry on a given
        # box, swap back to Metric3D by uncommenting the block below.
        # depth_model = torch.hub.load(
        #     "yvanyin/metric3d", "metric3d_vit_giant2", pretrain=True
        # )
        # self.depth_model = depth_model.to(self.device).eval()
        self.depth_processor = DepthProImageProcessor.from_pretrained(
            "apple/DepthPro-hf",
            local_files_only=True,
        )
        self.depth_model = (
            DepthProForDepthEstimation.from_pretrained(
                "apple/DepthPro-hf",
                use_fov_model=False,
                local_files_only=True,
            )
            .to(self.device)
            .eval()
        )
        # ---------------- SegFormer ----------------

        # Load pretrained Mask2Former for ADE20K
        self.seg_processor = AutoImageProcessor.from_pretrained(
            "facebook/mask2former-swin-large-ade-panoptic",
            local_files_only=True,
        )
        self.seg_model = (
            Mask2FormerForUniversalSegmentation.from_pretrained(
                "facebook/mask2former-swin-large-ade-panoptic",
                local_files_only=True,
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

        self.pending_tiles: OrderedDict[TileIndex, None] = OrderedDict()
        # Partitions known to have a bake marker, so demand polling does not
        # stat the same marker files every second.
        self.baked_partitions: set[TileIndex] = set()
        self.next_demand_poll = 0.0
        # for cls_id, cls_name in self.detect_model.names.items():
        #     print(f"yolo id={cls_id}, label={cls_name}")
        # for k, v in self.seg_id2label.items():
        #     print(f"id={k},label={v}")

        self.planet = Planet(EARTH_RADIUS_M, 17, 8, TERRAIN_OUTPUT_DIR)

        # OSM-driven placement. Meshes (trees/bushes/flowers) and ground
        # layer classes come from OSM regions. The per-frame image pipeline
        # only contributes the depth-derived heightmap + ground layers — it no
        # longer reconstructs object meshes (that looked bad in the real
        # world).
        self.osm_service = OsmRegionDbService.connect(OSM_DATABASE_URL)
        print(
            f"[osm] using postgres cache "
            f"{redact_database_url(OSM_DATABASE_URL)}"
        )
        # The OSM interest region is the coarse terrain tile the GPS lives in
        # (lod ~13, ~1 km), not an arbitrary radius. That tile is the natural
        # cache key and gives a coarse base layer for its lod16 children.
        self.coarse_osm_lod = COARSE_OSM_LOD

        # Service sites (pcg). The world's partitions are the coarse OSM
        # tiles, so one tile bake is one partition bake.
        self.pcg_world = load_world_config(
            EARTH_WORLD, database_url=OSM_DATABASE_URL
        )
        self.pcg_world.check_engine_domain(PlanetDomain(EARTH_RADIUS_M, 17))
        if self.pcg_world.partition_lod != COARSE_OSM_LOD:
            raise ValueError(
                f"pcg partition_lod {self.pcg_world.partition_lod} != "
                f"COARSE_OSM_LOD {COARSE_OSM_LOD}"
            )
        self.sites = load_sites(
            self.pcg_world,
            memo_dir=Path(TERRAIN_OUTPUT_DIR) / "pcg_memo",
        )
        self.engine_build = engine_build()
        self.placement_config = placement_config()

        # instance name(seg id), terrian position, aabb, transform
        self.num_classes = len(self.seg_id2label)
        np.random.seed(42)
        self.seg_color_map = np.random.randint(
            0, 255, size=(self.num_classes, 3), dtype=np.uint8
        )

        self.frame_queue = frame_queue

        self.orchestrator = GameplayOrchestrator(self.planet, self.osm_service)

    def close(self):
        if getattr(self, "osm_service", None) is not None:
            self.osm_service.close()
            self.osm_service = None

    def infer_depth(self, frame, camera: CVCamera):
        """Depth Pro forward pass with caller-supplied intrinsics.

        `frame` is an HxWx3 RGB uint8 ndarray. Returns (depth_m, conf)
        both of shape (H, W) — same contract the rest of the pipeline
        expects, so the seg-pixel -> depth-pixel mapping in
        `_backproject_mask` keeps working unchanged.

        Depth Pro predicts canonical inverse depth and recovers metric
        scale via `depth_m = fx / (w * canonical_inv_depth)`. The HF
        post-processor pulls fx from `outputs.field_of_view`, which is
        None when `use_fov_model=False` and would otherwise come from
        Depth Pro's focal-length predictor head (typically wrong by a
        few percent — and that error propagates 1:1 into depth). The AR
        client ships calibrated `fx` per frame, so we override
        `field_of_view` with the truth and never run the FOV head.

        Depth Pro doesn't emit a confidence map. We synthesize one from
        the local relative depth gradient: high inside smooth regions,
        low across depth discontinuities where monocular networks have
        the largest error (mixed pixels at object silhouettes). Paired
        with the 1/Z^2 distance weighting in `process_frame`, this keeps
        the downstream confidence-weighted aggregator statistically
        meaningful — flat road interiors are trusted, edges aren't.
        """
        h, w = frame.shape[:2]

        inputs = self.depth_processor(images=frame, return_tensors="pt").to(
            self.device
        )
        with torch.no_grad():
            outputs = self.depth_model(**inputs)

        # Inject the true horizontal FOV computed from the client's fx so
        # the HF post-processor's `depth *= width / focal_length` step
        # uses our calibrated focal length instead of None (which silently
        # disables the metric calibration entirely) or the FOV head's
        # noisier estimate. Formula: fov = 2 * atan(0.5 * w / fx) in deg.
        fov_deg = math.degrees(2.0 * math.atan(0.5 * w / float(camera.fx)))
        outputs.field_of_view = torch.tensor(
            [fov_deg],
            device=outputs.predicted_depth.device,
            dtype=torch.float32,
        )

        post = self.depth_processor.post_process_depth_estimation(
            outputs, target_sizes=[(h, w)]
        )[0]
        depth = (
            post["predicted_depth"].detach().cpu().numpy().astype(np.float32)
        )

        # Relative-gradient confidence. k=0.05 puts the half-confidence
        # contour at a 5% local depth jump, which is roughly the AbsRel
        # of Depth Pro on outdoor scenes — i.e. real surface tilt stays
        # high-confidence, mixed-pixel edges collapse to ~0.
        dx = cv2.Sobel(depth, cv2.CV_32F, 1, 0, ksize=3)
        dy = cv2.Sobel(depth, cv2.CV_32F, 0, 1, ksize=3)
        grad_rel = np.sqrt(dx * dx + dy * dy) / np.maximum(depth, 0.1)
        confidence = np.exp(-grad_rel / 0.05).astype(np.float32)

        return depth, confidence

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
        if True:
            # Pass the raw bytes (not the decoded ndarray) so the on-disk file
            # keeps the client's original format — PNG stays lossless, and JPEG
            # avoids a second round of generation-loss compression.
            image_file = save_debug_image(
                packet["timestamp"], packet["image_data"]
            )
            # Sidecar JSON with intrinsics/extrinsics/anchor lets us re-run
            # offline without the UE client. See iter_debug_packets.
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
        # altitude is not trustable, use relative pos
        # anchor.altitude = 0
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

    def bake_osm_tile(self, tile: TileIndex, force_bake: bool = False) -> list:
        cache_key = f"face{tile.fid}_lod{tile.lod}_u{tile.u_idx}_v{tile.v_idx}"
        marker = bake_marker_path(tile)
        if not force_bake and os.path.exists(marker):
            self.baked_partitions.add(tile)
            return []

        result = self.osm_service.features_for_tile(cache_key)
        print(
            f"[osm] tile {cache_key} -> {len(result.features)} features "
            f"({'cached' if result.was_cached else 'fetched'})"
        )
        sink = TileSink(
            self.planet,
            self.pcg_world.domain,
            result.features,
            config=self.placement_config,
            manifest_path=Path(marker),
            context=self.osm_service.road_context_for_tile(cache_key),
        )
        bake = bake_partition(
            self.sites.runner,
            partition_of(tile),
            sink,
            self.sites.realizers,
            engine_build=self.engine_build,
        )
        print(
            f"[pcg] tile {cache_key} -> {len(bake.sites.owned)} sites, "
            f"{len(bake.meshes)} meshes "
            f"({bake.sites.timing_ms['total']:.0f} ms)"
        )
        self.baked_partitions.add(tile)
        return sink.tiles

    def bake_osm_region(
        self,
        anchor: GlobalPosition,
        include_neighbors: bool = False,
    ) -> list:
        """Fetch (or load cached) OSM for the coarse tile at `anchor`, bake it.

        The interest region is the coarse terrain tile (lod ~13) the GPS
        lives in, not a radius. Its deterministic tile id is the DB cache key.
        Idempotent per tile: a tile whose on-disk bake marker exists is
        skipped, so a stream of uploads inside one tile triggers a single
        fetch+bake, and the skip survives process restarts (the baked tile
        `.bin` files are loaded lazily from disk). `include_neighbors=True`
        generates features for the adjacent tiles.

        Runs on the engine process (it owns `self.planet`); the network fetch
        only happens on a cache miss, so the per-upload lazy path stays cheap.

        OSM features are precomputed in Postgres, so runtime lookup does not
        need lat/lon bbox arguments or direct PBF/Overpass access.
        """
        tile_index = Planet.get_tile_index(anchor, self.coarse_osm_lod)
        tiles = [tile_index]
        if include_neighbors:
            tiles.extend(Planet.get_neighbor_tile_indices(tile_index))
        for tile in tiles:
            if tile not in self.baked_partitions:
                self.pending_tiles.setdefault(tile, None)
        return tiles

    def queue_visible_partitions(
        self, visible: list[tuple[int, int, int, int]]
    ) -> None:
        """Queue the coarse partitions under the clients' reported view.

        Direct-mode clients send neither frames nor GPS logins, so their
        visible set is the only bake demand they produce. Entries coarser
        than a partition are skipped: those tiles are ancestor bakes.
        """
        lod = self.coarse_osm_lod
        for fid, tile_lod, u_idx, v_idx in visible:
            if tile_lod < lod:
                continue
            shift = tile_lod - lod
            tile = TileIndex(fid, lod, u_idx >> shift, v_idx >> shift, 0)
            if tile in self.baked_partitions or tile in self.pending_tiles:
                continue
            if os.path.exists(bake_marker_path(tile)):
                self.baked_partitions.add(tile)
                continue
            self.pending_tiles[tile] = None

    def process_frame(self, frame: VisionFrame):
        segmentation, segments_info = self.infer_panoptic(frame.image)

        # Depth estimation
        depth, confidence = self.infer_depth(
            cv2.cvtColor(frame.image, cv2.COLOR_BGR2RGB),
            frame.camera,
        )  # HxW raw depth map

        save_debug_depth(frame.timestamp, depth)
        save_debug_segment(
            frame.timestamp,
            frame.image,
            segmentation,
            segments_info,
            self.seg_id2label,
            self.seg_color_map,
        )

        image_h, image_w = frame.image.shape[:2]
        camera = frame.camera

        points_cloud = PointsCloud()
        for seg in segments_info:
            label_id = seg["label_id"]
            label_name = self.seg_id2label[label_id]

            if label_name not in self.terrain_label:
                continue

            seg_id = seg["id"]

            mask = (segmentation == seg_id).cpu().numpy()
            # erode_px=2 strips the mixed-pixel ring at segment edges
            # where monocular depth blends fg/bg into a phantom slope.
            # max_depth=30 is a hard cliff: past ~30 m, Metric3D's
            # ~5% AbsRel turns into ±1.5 m+ of vertical noise per
            # pixel which no downstream filter can rescue. The 1/Z^2
            # weighting below handles the soft falloff inside the cap.
            world_pos, confs, depths_kept = _backproject_mask(
                mask,
                depth,
                confidence,
                camera,
                image_h,
                image_w,
                erode_px=2,
                max_depth=30.0,
            )
            if world_pos.shape[1] < 16:
                continue

            # Heteroscedastic weighting: monocular depth noise grows
            # ~linearly with Z, so variance grows with Z^2 and the
            # statistically correct weight is 1/Z^2. This makes the
            # downstream weighted-median in C++ trust nearby points
            # while still letting far points contribute when they're
            # the only data in a cell. Far cells with only distant
            # points end up with low confidence too, which is exactly
            # what the renderer's confidence-aware blending wants.
            dist_weight = 1.0 / (
                1.0 + (depths_kept / TERRAIN_DEPTH_WEIGHT_Z0) ** 2
            )
            confs = (confs.astype(np.float64) * dist_weight).astype(np.float32)

            # MAD on world Z catches mis-segmented pixels (e.g. a car
            # bumper inside the "road" mask) — they survive depth
            # gating but stick out vertically. Using world Z, not raw
            # depth, so a road that legitimately stretches deep into
            # the frame isn't clipped at its far end.
            z = world_pos[2]
            med = np.median(z)
            mad = np.median(np.abs(z - med)) + 1e-6
            keep = np.abs(z - med) <= 3.5 * 1.4826 * mad
            if keep.sum() < 16:
                continue

            points_cloud.add_terrain_points(
                label_name, world_pos[:, keep], confs[keep]
            )

        # Lazy OSM bake when a frame enters a tile we haven't covered yet.
        # No-op (and no network) once the tile around this anchor is baked;
        # walking into a neighbour is a cache hit thanks to the prefetch below.
        self.bake_osm_region(
            GlobalPosition(frame.anchor.latitude, frame.anchor.longitude, 0),
            include_neighbors=True,
        )
        return None
        # return self.planet.generate_tiles(points_cloud, frame.anchor)

    def _collect_visible_union(self) -> list[tuple[int, int, int, int]]:
        """Read latest per-user visible_sets from the shared Manager dict.

        Drops entries older than VISIBLE_SET_TTL_SECONDS in place so dead
        clients stop pinning bake work. Returns the deduped union across
        all live users as a list of (fid, lod, u, v) tuples.
        """
        if self.visible_state is None:
            return []
        now = time.time()
        # Snapshot the keys first; Manager().dict() iteration over the live
        # proxy is racy with del while iterating.
        user_ids = list(self.visible_state.keys())
        union: set[tuple[int, int, int, int]] = set()
        for user_id in user_ids:
            try:
                entry = self.visible_state[user_id]
            except KeyError:
                continue
            if now - float(entry.get("ts", 0.0)) > VISIBLE_SET_TTL_SECONDS:
                try:
                    del self.visible_state[user_id]
                except KeyError:
                    pass
                continue
            for item in entry.get("visible", ()):
                # item may arrive as list (from JSON) or tuple — normalize.
                fid, lod, u_idx, v_idx = item
                union.add((int(fid), int(lod), int(u_idx), int(v_idx)))
        return list(union)

    def run(self, access, clock: Clock) -> None:
        tiles_changed = self._handle_packet()

        # One partition per tick keeps frames and demand polls flowing
        # between multi-second bakes.
        if self.pending_tiles:
            tile, _ = self.pending_tiles.popitem(last=False)
            tiles_changed |= bool(self.bake_osm_tile(tile, force_bake=False))

        now = time.time()
        if not tiles_changed and now < self.next_demand_poll:
            return
        self.next_demand_poll = now + BAKE_DEMAND_POLL_SECONDS
        visible_union = self._collect_visible_union()
        self.queue_visible_partitions(visible_union)

        # Ancestor LOD bake runs synchronously here (not in /get_tiles) so
        # the HTTP handler stays a dumb file reader and the client never
        # pays bake latency on its poll. The C++ side uses per-tile version
        # numbers to skip ancestors whose source children haven't changed,
        # so this is cheap when nothing relevant moved.
        if tiles_changed and visible_union:
            baked = self.planet.bake_ancestors(visible_union)
            if baked:
                print(
                    f"baked {len(baked)} ancestor tiles "
                    f"for {len(visible_union)} visible entries"
                )

    def _handle_packet(self) -> bool:
        """Consume one queued packet; True when a vision frame was processed."""
        try:
            packet = self.frame_queue.get_nowait()
        except Empty:
            return False

        # Vision frames (/upload) are the only untyped packets. Typed ones
        # carry no image, and an unhandled type must not take the engine
        # process down.
        kind = packet.get("type")
        if kind == "login":
            # Region-entry GPS fix: queue the OSM region for baking.
            anchor = GlobalPosition(
                latitude=packet["latitude"],
                longitude=packet["longitude"],
                altitude=packet.get("altitude", 0.0),
            )
            self.bake_osm_region(anchor, include_neighbors=False)
            return False
        if kind is not None:
            payload = packet.get("payload")
            sub = payload.get("type") if isinstance(payload, dict) else None
            print(f"[engine] dropped unhandled packet {kind}/{sub}")
            return False

        frame = self._frame_from_packet(packet)
        if frame is None:
            return False
        begin = time.time()
        self.process_frame(frame)
        print(f"frame elapse time={(time.time() - begin) * 1000:.3f} ms")
        return True

    def dispatch(self, event):
        self.orchestrator.sync_states(event)


class Server:
    def __init__(
        self,
        frame_queue: mp.Queue,
        visible_state=None,
        host="0.0.0.0",
        port=8000,
    ):
        self.frame_queue = frame_queue
        # states shared with the engine process. /get_tiles pokes
        # the caller's latest visible_set into it; the engine reads it on the
        # next tick to decide which ancestor LODs to rebake. May be None when
        # running the FastAPI server standalone — ancestor bakes are then a
        # no-op and only leaf tiles get refreshed.
        self.visible_state = visible_state
        self.host = host
        self.port = port
        self.app = FastAPI()
        self._register_routes()

    def _register_routes(self):
        # UE5.7 with LWC: FRotator and FVector are 3 doubles each, but the wire
        # format the client now sends does NOT use those types — it ships an
        # OpenCV-convention pose computed on-device:
        #
        #   double Anchor.Lat / Lon / Alt        (24)
        #   uint8  Mode                           (1)
        #     0=GPSPreferred, 1=SlamFallback
        #   float  Intrinsics.Fx / Fy / Cx / Cy  (16)
        #     already rotated to match image
        #   float  R[9]   row-major, camera->world (36)
        #     proper rotation, det=+1
        #   float  t[3]   meters                    (12)
        #     camera origin in ENU world
        #   uint32 ImageBytes                       (4)
        #   uint8 * ImageBytes                      JPEG OR PNG bytes
        # Header total = 93 bytes.
        #
        # Conventions baked into R, t:
        #   - Must match ARTrackerActor.cpp::ComputeOpenCVCameraPose.
        #   - CV camera after upright rotation: +X right, +Y down, +Z forward.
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
                    f"payload too small: {len(body)} "
                    f"< {_ARTRACKER_HEADER_SIZE}",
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
                    f"header says {_ARTRACKER_HEADER_SIZE}+{image_bytes}"
                    f"={expected}",
                )
            image_data = body[_ARTRACKER_HEADER_SIZE:]
            if image_bytes > 0:
                # Sniff the magic header. Both PNG (\x89PNG\r\n\x1a\n) and JPEG
                # (\xff\xd8\xff) are accepted; the client picks based on the
                # bUsePngLossless UPROPERTY. Reject anything else loudly so a
                # corrupted/misframed payload does not silently save as ".jpg".
                if not (
                    image_data.startswith(b"\xff\xd8\xff")
                    or image_data.startswith(b"\x89PNG\r\n\x1a\n")
                ):
                    raise HTTPException(
                        400,
                        "unknown image format "
                        f"(first 8 bytes: {image_data[:8]!r})",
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

        @self.app.post("/login")
        async def login(request: Request):
            # Login: the client sends just its GPS fix. We
            # enqueue an OSM bake request for the engine process, which
            # fetches (or loads from disk) the surrounding OSM region and
            # places meshes + ground layers before the first /get_tiles poll.
            # JSON body: {"latitude":.., "longitude":.., "altitude":..}.
            try:
                payload = await request.json()
            except Exception as exc:
                print(f"[login] invalid json body: {exc!r}", flush=True)
                return {"result": False, "message": "Invalid body"}
            try:
                packet = {
                    "type": "login",
                    "latitude": float(payload["latitude"]),
                    "longitude": float(payload["longitude"]),
                    "altitude": float(payload.get("altitude", 0.0)),
                    "timestamp": time.time(),
                }
            except (KeyError, TypeError, ValueError) as exc:
                print(f"[login] bad payload: {exc!r}", flush=True)
                return {
                    "result": False,
                    "message": "latitude/longitude required",
                }
            result = False  # try_push(self.frame_queue, packet)
            message = "Region queued" if result else "Frame queue is full"
            return {"result": result, "message": message}

        @self.app.post("/get_tiles")
        async def get_tiles(request: Request):
            try:
                payload = await request.json()
            except Exception as exc:
                print(f"[get_tiles] invalid json body: {exc!r}", flush=True)
                return Response(
                    struct.pack("<I", 0), media_type="application/octet-stream"
                )
            # make user_id exist now
            user_id = payload.get("user_id", 0)
            if user_id is None:
                print("[get_tiles] missing user_id in payload", flush=True)
                return Response(
                    struct.pack("<I", 0), media_type="application/octet-stream"
                )
            visible_set = payload.get("visible_set", [])
            print(
                f"get_tiles user={user_id} requested {len(visible_set)} tiles"
            )

            # Forward the latest visible_set to the engine process so
            # bake_ancestors() on the vision tick knows which ancestor LOD
            # tiles this client wants. Latest-wins per user_id, never
            # blocking — if the dict is None (engine not wired) we just
            # serve files and skip the bake plumbing entirely.
            if self.visible_state is not None:
                normalized = []
                for item in visible_set:
                    try:
                        normalized.append(
                            (
                                int(item["fid"]),
                                int(item["lod"]),
                                int(item["u_idx"]),
                                int(item["v_idx"]),
                            )
                        )
                    except (KeyError, TypeError, ValueError):
                        continue
                try:
                    self.visible_state[user_id] = {
                        "visible": normalized,
                        "ts": time.time(),
                    }
                except Exception as exc:
                    # Manager IPC can race on shutdown; never let it kill
                    # the request — the read side tolerates a missing entry.
                    print(
                        f"[get_tiles] failed to publish visible_set "
                        f"for user={user_id}: {exc!r}",
                        flush=True,
                    )

            # Read each .bin straight off disk. Missing files are skipped
            # silently — the client just won't get that tile this round
            # and will re-request later. No DB needed: the filename IS the
            # primary key.
            tiles = []
            for item in visible_set:
                fid = int(item["fid"])
                lod = int(item["lod"])
                u_idx = int(item["u_idx"])
                v_idx = int(item["v_idx"])
                client_version = int(item.get("version", 0))
                path = tile_file_path(user_id, fid, lod, u_idx, v_idx)
                try:
                    with open(path, "rb") as f:
                        header_bytes = f.read(12)
                        if len(header_bytes) != 12:
                            continue
                        version_bytes = f.read(4)
                        if len(version_bytes) != 4:
                            continue
                        (tile_version,) = struct.unpack("<I", version_bytes)

                        if client_version >= tile_version:
                            continue
                        f.seek(0)
                        data = f.read()
                except FileNotFoundError:
                    continue
                except OSError as exc:
                    print(
                        f"[get_tiles] cannot read {path!r}: {exc!r}",
                        flush=True,
                    )
                    continue
                tiles.append((fid, lod, u_idx, v_idx, data))

            body = bytearray()
            body += struct.pack("<I", len(tiles))
            for fid, lod, u_idx, v_idx, data in tiles:
                body += struct.pack("<IIIII", fid, lod, u_idx, v_idx, len(data))
                print(
                    f"send back data tile fid={fid}, lod={lod}, "
                    f"u_idx={u_idx}, v_idx={v_idx}, data_len={len(data)}"
                )
                body += data

            return Response(bytes(body), media_type="application/octet-stream")

        @self.app.post("/get_spawn_fields")
        async def get_spawn_fields(request: Request):
            try:
                payload = await request.json()
            except Exception as exc:
                print(
                    f"[get_spawn_fields] invalid json body: {exc!r}",
                    flush=True,
                )
                return Response(
                    struct.pack("<I", 0), media_type="application/octet-stream"
                )
            field_ids = payload.get("field_ids", [])
            fields = []
            for raw_field_id in field_ids:
                try:
                    field_id = int(raw_field_id)
                except (TypeError, ValueError):
                    continue
                if field_id <= 0:
                    continue
                path = spawn_field_file_path(field_id)
                try:
                    with open(path, "rb") as f:
                        data = f.read()
                except FileNotFoundError:
                    continue
                except OSError as exc:
                    print(
                        f"[get_spawn_fields] cannot read {path!r}: {exc!r}",
                        flush=True,
                    )
                    continue
                fields.append((field_id, data))

            body = bytearray()
            body += struct.pack("<I", len(fields))
            for field_id, data in fields:
                body += struct.pack("<QI", field_id, len(data))
                body += data
            return Response(bytes(body), media_type="application/octet-stream")

        @self.app.post("/sync_states")
        async def sync_states(request: Request):
            try:
                data = await request.json()
            except Exception as exc:
                print(f"[sync_states] invalid json body: {exc!r}", flush=True)
                return Response(
                    struct.pack("<I", 0), media_type="application/octet-stream"
                )
            payload = data.get("payload", {})
            packet = {
                "type": "sync_states",
                "payload": payload,
                "timestamp": time.time(),
            }
            result = try_push(self.frame_queue, packet)
            return {"result": result, "message": "States synced"}

    def start(self):
        uvicorn.run(
            self.app,
            host=self.host,
            port=self.port,
            reload=False,
        )


class ServerApp:
    """The engine process: a windowless application ticking the vision
    system until interrupted."""

    def __init__(self, frame_queue: mp.Queue, visible_state=None):
        self.app = api.Application.create()
        self.vision_system = VisionSystem(
            frame_queue, visible_state=visible_state
        )
        id = application.add_system(self.app, None, self.vision_system)
        print(f"system id={id}")

    def run(self):
        while True:
            self.app.update()

    def close(self):
        self.app.destroy()
        self.vision_system.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()


def terminate_mp_process(proc: mp.Process, name: str) -> None:
    if proc is None or not proc.is_alive():
        return
    print(f"Terminating {name} pid={proc.pid}")
    proc.terminate()
    proc.join(timeout=5)
    if proc.is_alive():
        proc.kill()
        proc.join(timeout=5)


def run_fastapi_process(frame_queue, visible_state):
    server = Server(
        frame_queue,
        visible_state=visible_state,
        host="0.0.0.0",
        port=8000,
    )
    server.start()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Vernon vision pipeline")
    parser.add_argument(
        "--replay",
        type=str,
        default=None,
        metavar="PACKET_JSON",
        help=(
            "Path to a vision_debug/<ts_ms>/packet.json saved by "
            "save_debug_packet. When set, skip the FastAPI server "
            "and the engine tick loop and instead run the captured frame "
            "once through process_frame for "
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
        vision_system = None
        try:
            frame = load_debug_frame(args.replay)
            if frame is None:
                print(f"[vision] failed to load replay {args.replay!r}")
                sys.exit(1)
            vision_system = VisionSystem(frame_queue)
            vision_system.process_frame(frame)
            sys.exit(0)
        finally:
            if vision_system is not None:
                vision_system.close()
            frame_queue.close()
            frame_queue.join_thread()

    # Cross-process channel for client visibility demand. The FastAPI process
    # writes the latest visible_set per user on every /get_tiles poll; the
    # engine process reads it on each vision tick to decide which ancestor
    # LOD tiles to rebake. Manager().dict() gives us latest-wins semantics
    # per user_id and survives across both processes without us hand-rolling
    # a queue with drain logic.
    manager = mp.Manager()
    visible_state = manager.dict()

    api_proc = ctx.Process(
        target=run_fastapi_process,
        args=(frame_queue, visible_state),
        daemon=False,
    )
    api_proc.start()
    # The bake kernels compile now rather than with the first tile a client
    # streams.
    field_kernels.warm()
    ground_kernels.warm()
    try:
        # run worker app
        with ServerApp(frame_queue, visible_state=visible_state) as app:
            app.run()
    except KeyboardInterrupt:
        print("Shutdown requested")
    finally:
        terminate_mp_process(api_proc, "FastAPI server")
        frame_queue.close()
        frame_queue.join_thread()
        manager.shutdown()
