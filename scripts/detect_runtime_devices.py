from __future__ import annotations

import argparse
import json
import platform
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = ROOT / "detected_runtime_devices.json"
DEFAULT_ENV_OUTPUT = ROOT / "detected_runtime_devices.env"
DEFAULT_RUN_SCRIPT = ROOT / "run_detected_devices.ps1"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Detect camera index and serial port candidates for "
            "track_and_approach_single.py without sending motor commands."
        )
    )
    parser.add_argument("--max-camera-index", type=int, default=6)
    parser.add_argument(
        "--preferred-camera-index",
        type=int,
        default=0,
        help="Prefer this readable camera index. Set -1 to disable preference.",
    )
    parser.add_argument(
        "--camera-backend",
        choices=("auto", "dshow", "msmf", "default"),
        default="auto",
    )
    parser.add_argument("--skip-camera", action="store_true")
    parser.add_argument("--skip-serial", action="store_true")
    parser.add_argument("--expected-lidar-port", default="COM8")
    parser.add_argument("--expected-motor-port", default="COM3")
    parser.add_argument("--lidar-baud", type=int, default=128000)
    parser.add_argument("--motor-baud", type=int, default=115200)
    parser.add_argument(
        "--probe-serial-open",
        action="store_true",
        help="Open serial ports briefly without writing bytes. This can reset Arduino boards.",
    )
    parser.add_argument("--probe-timeout", type=float, default=0.25)
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    parser.add_argument("--write-env", action="store_true")
    parser.add_argument("--write-run-script", action="store_true")
    parser.add_argument("--json-only", action="store_true")
    return parser.parse_args()


def import_serial_modules() -> tuple[Any | None, Any | None, str | None]:
    try:
        import serial  # type: ignore
        from serial.tools import list_ports  # type: ignore
    except Exception as exc:  # pragma: no cover - depends on local install
        return None, None, str(exc)
    return serial, list_ports, None


def import_cv2() -> tuple[Any | None, str | None]:
    try:
        import cv2  # type: ignore
    except Exception as exc:  # pragma: no cover - depends on local install
        return None, str(exc)
    return cv2, None


def norm_port_name(value: str | None) -> str:
    return (value or "").strip().upper()


def serial_score(port: Any, expected_lidar: str, expected_motor: str) -> dict[str, Any]:
    device = str(getattr(port, "device", "") or "")
    desc = str(getattr(port, "description", "") or "")
    hwid = str(getattr(port, "hwid", "") or "")
    manufacturer = str(getattr(port, "manufacturer", "") or "")
    product = str(getattr(port, "product", "") or "")
    serial_number = str(getattr(port, "serial_number", "") or "")
    vid = getattr(port, "vid", None)
    pid = getattr(port, "pid", None)

    text = " ".join((device, desc, hwid, manufacturer, product, serial_number)).lower()
    lidar_score = 0
    motor_score = 0
    lidar_reasons: list[str] = []
    motor_reasons: list[str] = []

    if norm_port_name(device) == norm_port_name(expected_lidar):
        lidar_score += 100
        lidar_reasons.append(f"matches expected lidar port {expected_lidar}")
    if norm_port_name(device) == norm_port_name(expected_motor):
        motor_score += 100
        motor_reasons.append(f"matches expected motor port {expected_motor}")

    lidar_keywords = (
        ("ydlidar", 80),
        ("lidar", 60),
        ("silicon labs", 20),
        ("cp210", 20),
        ("usb serial", 10),
        ("usb-serial", 10),
        ("ch340", 8),
        ("wch", 8),
    )
    motor_keywords = (
        ("arduino", 80),
        ("mega", 40),
        ("ch340", 25),
        ("wch", 25),
        ("usb serial", 15),
        ("usb-serial", 15),
        ("cp210", 8),
        ("ftdi", 8),
    )

    for keyword, points in lidar_keywords:
        if keyword in text:
            lidar_score += points
            lidar_reasons.append(f"contains '{keyword}'")
    for keyword, points in motor_keywords:
        if keyword in text:
            motor_score += points
            motor_reasons.append(f"contains '{keyword}'")

    return {
        "device": device,
        "description": desc,
        "hwid": hwid,
        "manufacturer": manufacturer or None,
        "product": product or None,
        "serial_number": serial_number or None,
        "vid": f"{vid:04X}" if isinstance(vid, int) else None,
        "pid": f"{pid:04X}" if isinstance(pid, int) else None,
        "lidar_score": lidar_score,
        "motor_score": motor_score,
        "lidar_reasons": lidar_reasons,
        "motor_reasons": motor_reasons,
    }


def probe_serial_open(
    serial_module: Any,
    device: str,
    baud_rates: list[int],
    timeout: float,
) -> list[dict[str, Any]]:
    results: list[dict[str, Any]] = []
    for baud in sorted(set(baud_rates)):
        item: dict[str, Any] = {"baud": baud, "open_ok": False, "bytes_waiting": 0}
        try:
            with serial_module.Serial(
                device,
                baudrate=baud,
                timeout=timeout,
                write_timeout=timeout,
            ) as ser:
                time.sleep(min(max(timeout, 0.05), 0.5))
                waiting = int(getattr(ser, "in_waiting", 0) or 0)
                sample = ser.read(min(waiting, 32)) if waiting else b""
                item.update(
                    {
                        "open_ok": True,
                        "bytes_waiting": waiting,
                        "sample_hex": sample.hex(),
                    }
                )
        except Exception as exc:
            item["error"] = str(exc)
        results.append(item)
    return results


def scan_serial_ports(args: argparse.Namespace) -> dict[str, Any]:
    serial_module, list_ports, import_error = import_serial_modules()
    if import_error:
        return {"error": f"pyserial import failed: {import_error}", "ports": []}

    candidates = [
        serial_score(port, args.expected_lidar_port, args.expected_motor_port)
        for port in list_ports.comports()
    ]

    if args.probe_serial_open:
        for candidate in candidates:
            candidate["open_probe"] = probe_serial_open(
                serial_module,
                candidate["device"],
                [args.lidar_baud, args.motor_baud],
                args.probe_timeout,
            )

    return {"ports": candidates}


def choose_serial(ports: list[dict[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {
        "lidar_port": None,
        "motor_port": None,
        "notes": [],
    }
    if not ports:
        result["notes"].append("no serial ports found")
        return result

    lidar_candidates = sorted(ports, key=lambda p: p.get("lidar_score", 0), reverse=True)
    motor_candidates = sorted(ports, key=lambda p: p.get("motor_score", 0), reverse=True)

    if lidar_candidates and lidar_candidates[0].get("lidar_score", 0) > 0:
        result["lidar_port"] = lidar_candidates[0]["device"]
        result["lidar_score"] = lidar_candidates[0]["lidar_score"]
        result["lidar_reasons"] = lidar_candidates[0].get("lidar_reasons", [])

    motor_pick = None
    for candidate in motor_candidates:
        if candidate.get("motor_score", 0) <= 0:
            continue
        if result["lidar_port"] and candidate["device"] == result["lidar_port"] and len(ports) > 1:
            continue
        motor_pick = candidate
        break
    if motor_pick is None and motor_candidates and motor_candidates[0].get("motor_score", 0) > 0:
        motor_pick = motor_candidates[0]

    if motor_pick:
        result["motor_port"] = motor_pick["device"]
        result["motor_score"] = motor_pick["motor_score"]
        result["motor_reasons"] = motor_pick.get("motor_reasons", [])

    if result.get("lidar_port") == result.get("motor_port") and result.get("lidar_port"):
        motor_expected = any("matches expected motor port" in reason for reason in result.get("motor_reasons", []))
        lidar_expected = any("matches expected lidar port" in reason for reason in result.get("lidar_reasons", []))
        if motor_expected and not lidar_expected:
            same = result["lidar_port"]
            result["lidar_port"] = None
            result.pop("lidar_score", None)
            result.pop("lidar_reasons", None)
            result["notes"].append(f"{same} matches the expected motor port, so lidar was left unset")
        elif lidar_expected and not motor_expected:
            same = result["motor_port"]
            result["motor_port"] = None
            result.pop("motor_score", None)
            result.pop("motor_reasons", None)
            result["notes"].append(f"{same} matches the expected lidar port, so motor was left unset")
        else:
            result["notes"].append("same port is best candidate for lidar and motor; check cabling manually")
    if not result.get("lidar_port"):
        result["notes"].append("lidar port could not be inferred")
    if not result.get("motor_port"):
        result["notes"].append("motor port could not be inferred")
    return result


def camera_backend_value(cv2: Any, backend: str) -> int | None:
    if backend == "default":
        return None
    if backend == "dshow":
        return int(cv2.CAP_DSHOW)
    if backend == "msmf":
        return int(cv2.CAP_MSMF)
    if platform.system().lower() == "windows":
        return int(cv2.CAP_DSHOW)
    return None


def fourcc_to_string(value: float) -> str | None:
    code = int(value or 0)
    if code <= 0:
        return None
    chars = "".join(chr((code >> (8 * i)) & 0xFF) for i in range(4))
    if not all(32 <= ord(ch) <= 126 for ch in chars):
        return None
    return chars


def scan_camera(index: int, cv2: Any, backend: int | None) -> dict[str, Any]:
    if backend is None:
        cap = cv2.VideoCapture(index)
    else:
        cap = cv2.VideoCapture(index, backend)

    item: dict[str, Any] = {
        "index": index,
        "opened": bool(cap.isOpened()),
        "frame_ok": False,
        "score": 0,
    }
    if not item["opened"]:
        cap.release()
        return item

    item["score"] += 20
    time.sleep(0.12)
    good_frames = []
    errors = 0
    for _ in range(6):
        ok, frame = cap.read()
        if ok and frame is not None and getattr(frame, "size", 0):
            good_frames.append(frame)
        else:
            errors += 1
        time.sleep(0.03)

    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
    fourcc = fourcc_to_string(cap.get(cv2.CAP_PROP_FOURCC) or 0)
    cap.release()

    item.update({"width": width, "height": height, "fps": fps, "fourcc": fourcc})
    if good_frames:
        frame = good_frames[-1]
        item["frame_ok"] = True
        item["score"] += 70
        item["frame_shape"] = list(frame.shape)
        mean_value = float(frame.mean())
        std_value = float(frame.std())
        item["mean_brightness"] = round(mean_value, 2)
        item["std_brightness"] = round(std_value, 2)
        item["read_success_count"] = len(good_frames)
        item["read_error_count"] = errors
        if width >= 640 and height >= 480:
            item["score"] += 8
        if std_value >= 5.0:
            item["score"] += 7
    else:
        item["read_success_count"] = 0
        item["read_error_count"] = errors
    return item


def scan_cameras(args: argparse.Namespace) -> dict[str, Any]:
    cv2, import_error = import_cv2()
    if import_error:
        return {"error": f"opencv import failed: {import_error}", "cameras": []}
    backend = camera_backend_value(cv2, args.camera_backend)
    cameras = [scan_camera(index, cv2, backend) for index in range(args.max_camera_index + 1)]
    return {
        "backend": args.camera_backend,
        "backend_value": backend,
        "cameras": cameras,
    }


def choose_camera(cameras: list[dict[str, Any]], preferred_index: int) -> dict[str, Any]:
    usable = [cam for cam in cameras if cam.get("frame_ok")]
    if not usable:
        return {"camera_index": None, "notes": ["no readable camera found"]}

    if preferred_index >= 0:
        for cam in usable:
            if cam.get("index") == preferred_index:
                return {
                    "camera_index": cam["index"],
                    "camera_score": cam.get("score", 0),
                    "camera_preferred": True,
                    "width": cam.get("width"),
                    "height": cam.get("height"),
                    "fps": cam.get("fps"),
                }

    pick = sorted(usable, key=lambda cam: cam.get("score", 0), reverse=True)[0]
    return {
        "camera_index": pick["index"],
        "camera_score": pick.get("score", 0),
        "camera_preferred": False,
        "width": pick.get("width"),
        "height": pick.get("height"),
        "fps": pick.get("fps"),
    }


def write_env_file(path: Path, recommended: dict[str, Any]) -> None:
    lines = [
        f"CAM_INDEX={recommended.get('camera_index') if recommended.get('camera_index') is not None else ''}",
        f"LIDAR_PORT={recommended.get('lidar_port') or ''}",
        f"MOTOR_PORT={recommended.get('motor_port') or ''}",
    ]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_run_script(path: Path, recommended: dict[str, Any]) -> bool:
    cam = recommended.get("camera_index")
    lidar = recommended.get("lidar_port")
    motor = recommended.get("motor_port")
    if cam is None or not lidar or not motor:
        return False
    if norm_port_name(str(lidar)) == norm_port_name(str(motor)):
        return False
    content = f'''$ErrorActionPreference = "Stop"
Set-Location -LiteralPath $PSScriptRoot

py -3.13 visualization\track_and_approach_single.py `
  --detect yolo `
  --device auto `
  --cam-index {cam} `
  --port {lidar} `
  --motor-port {motor}
'''
    path.write_text(content, encoding="utf-8")
    return True


def build_result(args: argparse.Namespace) -> dict[str, Any]:
    result: dict[str, Any] = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "root": str(ROOT),
        "safety": {
            "motor_commands_sent": False,
            "serial_ports_opened": bool(args.probe_serial_open),
            "serial_probe_note": "No bytes are written even when --probe-serial-open is used.",
        },
        "recommended": {},
        "serial": {"ports": []},
        "camera": {"cameras": []},
    }

    if args.skip_serial:
        result["serial"] = {"skipped": True, "ports": []}
        serial_pick = {"lidar_port": None, "motor_port": None, "notes": ["serial scan skipped"]}
    else:
        result["serial"] = scan_serial_ports(args)
        serial_pick = choose_serial(result["serial"].get("ports", []))

    if args.skip_camera:
        result["camera"] = {"skipped": True, "cameras": []}
        camera_pick = {"camera_index": None, "notes": ["camera scan skipped"]}
    else:
        result["camera"] = scan_cameras(args)
        camera_pick = choose_camera(result["camera"].get("cameras", []), args.preferred_camera_index)

    result["recommended"] = {**serial_pick, **camera_pick}
    return result


def print_summary(result: dict[str, Any]) -> None:
    recommended = result.get("recommended", {})
    print("== Recommended ==")
    print(f"camera_index: {recommended.get('camera_index')}")
    print(f"lidar_port:   {recommended.get('lidar_port')}")
    print(f"motor_port:   {recommended.get('motor_port')}")

    notes = recommended.get("notes") or []
    if notes:
        print("notes:")
        for note in notes:
            print(f"- {note}")

    print("\n== Serial ports ==")
    ports = result.get("serial", {}).get("ports", [])
    if not ports:
        print("(none)")
    for port in ports:
        print(
            f"{port.get('device')}: lidar_score={port.get('lidar_score')} "
            f"motor_score={port.get('motor_score')} desc={port.get('description')}"
        )

    print("\n== Cameras ==")
    cameras = result.get("camera", {}).get("cameras", [])
    if not cameras:
        print("(none)")
    for cam in cameras:
        print(
            f"index={cam.get('index')} opened={cam.get('opened')} "
            f"frame_ok={cam.get('frame_ok')} score={cam.get('score')} "
            f"size={cam.get('width')}x{cam.get('height')}"
        )


def main() -> int:
    args = parse_args()
    result = build_result(args)

    output_path = Path(args.output).resolve()
    output_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    result["output"] = str(output_path)

    if args.write_env:
        write_env_file(DEFAULT_ENV_OUTPUT, result["recommended"])
        result["env_output"] = str(DEFAULT_ENV_OUTPUT)

    run_script_written = False
    if args.write_run_script:
        run_script_written = write_run_script(DEFAULT_RUN_SCRIPT, result["recommended"])
        result["run_script_output"] = str(DEFAULT_RUN_SCRIPT) if run_script_written else None

    output_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    if args.json_only:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print_summary(result)
        print(f"\njson_output: {output_path}")
        if args.write_env:
            print(f"env_output:  {DEFAULT_ENV_OUTPUT}")
        if args.write_run_script:
            if run_script_written:
                print(f"run_script:  {DEFAULT_RUN_SCRIPT}")
            else:
                print("run_script:  not written because camera/lidar/motor were not all inferred")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())




