#!/usr/bin/env python3
"""
CSI Camera Viewer for Jetson Nano — OpenCV only, no extra dependencies.

Controls:
    j         — save a photo (JPEG)
    r         — toggle resolution (720p / 1080p / full)
    +/-       — zoom in/out the display window
    f         — toggle fullscreen
    q / ESC   — quit

Usage:
    python3 camera_viewer.py
    python3 camera_viewer.py --usb 0          # USB webcam
    python3 camera_viewer.py --width 1920 --height 1080
"""

import argparse
import os
import time

import cv2

RESOLUTIONS = [
    (1280, 720, 30, "720p"),
    (1920, 1080, 30, "1080p"),
    (3264, 2464, 21, "Full (3264x2464)"),
]


def build_csi_pipeline(cap_w, cap_h, fps, disp_w, disp_h):
    return (
        f"nvarguscamerasrc sensor-id=0 ! "
        f"video/x-raw(memory:NVMM),width={cap_w},height={cap_h},framerate={fps}/1 ! "
        f"nvvidconv ! video/x-raw,width={disp_w},height={disp_h},format=BGRx ! "
        f"videoconvert ! video/x-raw,format=BGR ! "
        f"appsink drop=1"
    )


def open_csi(cap_w, cap_h, fps, disp_w, disp_h):
    pipeline = build_csi_pipeline(cap_w, cap_h, fps, disp_w, disp_h)
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    return cap


def main():
    parser = argparse.ArgumentParser(description="Jetson Nano Camera Viewer")
    parser.add_argument("--usb", type=int, default=None, help="USB webcam ID")
    parser.add_argument("--width", type=int, default=1280, help="Capture width")
    parser.add_argument(
        "--height", type=int, default=720, help="Capture height"
    )
    parser.add_argument("--fps", type=int, default=30, help="Capture FPS")
    parser.add_argument(
        "--save-dir", type=str, default=".", help="Directory for saved photos"
    )
    args = parser.parse_args()

    os.makedirs(args.save_dir, exist_ok=True)

    win_name = "Jetson Camera"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win_name, 640, 480)

    disp_w, disp_h = 640, 480
    zoom_level = 0
    zoom_steps = [0.5, 0.75, 1.0, 1.5, 2.0]
    zoom_idx = 2
    is_fullscreen = False

    res_idx = 0
    cap_w, cap_h, fps = args.width, args.height, args.fps

    if args.usb is not None:
        cap = cv2.VideoCapture(args.usb)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cap_w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cap_h)
        cam_type = f"USB /dev/video{args.usb}"
    else:
        cap = open_csi(cap_w, cap_h, fps, disp_w, disp_h)
        cam_type = "CSI"

    if not cap.isOpened():
        print("[ERROR] Cannot open camera")
        return

    print(f"[INFO] Camera: {cam_type}  Capture: {cap_w}x{cap_h} @ {fps}fps")
    print(f"[INFO] Window: {disp_w}x{disp_h}")
    print()
    print("Controls:")
    print("  j       — save photo")
    print("  r       — cycle resolution (CSI only)")
    print("  +/-     — zoom window in/out")
    print("  f       — toggle fullscreen")
    print("  q/ESC   — quit")
    print()

    photo_count = 0
    prev_time = time.time()

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[WARN] Frame grab failed")
            continue

        now = time.time()
        fps_display = 1.0 / (now - prev_time) if (now - prev_time) > 0 else 0
        prev_time = now

        info = f"{cap_w}x{cap_h} | {fps_display:.1f} FPS | zoom: {zoom_steps[zoom_idx]:.1f}x | Photos: {photo_count}"
        cv2.putText(
            frame, info, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2
        )
        cv2.putText(
            frame,
            "j:photo  r:resolution  +/-:zoom  f:fullscreen  q:quit",
            (10, frame.shape[0] - 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (200, 200, 200),
            1,
        )

        cv2.imshow(win_name, frame)
        key = cv2.waitKey(1) & 0xFF

        if key == ord("q") or key == 27:
            break

        elif key == ord("j"):
            timestamp = time.strftime("%Y%m%d_%H%M%S")
            filename = os.path.join(args.save_dir, f"photo_{timestamp}.jpg")
            # re-grab a clean frame without the overlay text
            ret2, clean_frame = cap.read()
            if ret2:
                cv2.imwrite(filename, clean_frame)
            else:
                cv2.imwrite(filename, frame)
            photo_count += 1
            print(f"[SAVED] {filename}")

        elif key == ord("r") and args.usb is None:
            res_idx = (res_idx + 1) % len(RESOLUTIONS)
            cap_w, cap_h, fps, label = RESOLUTIONS[res_idx]
            cap.release()
            cap = open_csi(cap_w, cap_h, fps, disp_w, disp_h)
            if not cap.isOpened():
                print(f"[ERROR] Failed to open at {label}, falling back")
                res_idx = 0
                cap_w, cap_h, fps, label = RESOLUTIONS[0]
                cap = open_csi(cap_w, cap_h, fps, disp_w, disp_h)
            print(f"[INFO] Switched to {label} ({cap_w}x{cap_h} @ {fps}fps)")

        elif key == ord("+") or key == ord("="):
            zoom_idx = min(zoom_idx + 1, len(zoom_steps) - 1)
            new_w = int(640 * zoom_steps[zoom_idx])
            new_h = int(480 * zoom_steps[zoom_idx])
            cv2.resizeWindow(win_name, new_w, new_h)
            print(
                f"[INFO] Window: {new_w}x{new_h} (zoom {zoom_steps[zoom_idx]:.1f}x)"
            )

        elif key == ord("-"):
            zoom_idx = max(zoom_idx - 1, 0)
            new_w = int(640 * zoom_steps[zoom_idx])
            new_h = int(480 * zoom_steps[zoom_idx])
            cv2.resizeWindow(win_name, new_w, new_h)
            print(
                f"[INFO] Window: {new_w}x{new_h} (zoom {zoom_steps[zoom_idx]:.1f}x)"
            )

        elif key == ord("f"):
            is_fullscreen = not is_fullscreen
            if is_fullscreen:
                cv2.setWindowProperty(
                    win_name, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN
                )
            else:
                cv2.setWindowProperty(
                    win_name, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_NORMAL
                )
                new_w = int(640 * zoom_steps[zoom_idx])
                new_h = int(480 * zoom_steps[zoom_idx])
                cv2.resizeWindow(win_name, new_w, new_h)

    cap.release()
    cv2.destroyAllWindows()
    print(f"[INFO] Done. {photo_count} photo(s) saved.")


if __name__ == "__main__":
    main()
