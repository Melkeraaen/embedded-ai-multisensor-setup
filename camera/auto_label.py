# Teller personer med YOLOv8 på Hailo-8 og lagrer medianen hvert sekund i SQLite og CSV.

import argparse
import csv
import json
import secrets
import signal
import sqlite3
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
from picamera2.devices import Hailo

from counting import HysteresisTracker, median_count


CAMERA_INDEX = 0
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30

# Kameraet glemmer motlyskompensasjonen når strømmen går.
BACKLIGHT_COMPENSATION = 2

# Svake treff holder et spor i live når personen er delvis skjult.
CONFIDENCE = 0.50
LOW_CONFIDENCE = 0.25
TRACK_MIN_IOU = 0.3
TRACK_MAX_AGE = 1.0
TRACK_MIN_HITS = 1

# Snittet over flere bilder hindrer at en jakke på en stol blir telt.
CONFIRM_WINDOW = 3.0
CONFIRM_SCORE = 0.60
FAST_WINDOW = 0.5
FAST_SCORE = 0.80
DROP_SCORE = 0.30
KEEP_WINDOW = 60.0
KEEP_SCORE = 0.55
COUNT_METHOD = "track_score_median"

IMAGE_SIZE = 640
# Samme kantfarge som ved trening av YOLO.
PAD_COLOR = (114, 114, 114)

LOG_INTERVAL = 1

ROOT = Path(__file__).resolve().parents[1]
WINDOW_NAME = "YOLOv8 (Hailo) - Persondeteksjon"

# YOLOv8m fant delvis skjulte personer oftere enn YOLOv8s.
MODEL_NAME = "yolov8m_h8"
MODEL_PATH = ROOT / "runtime" / "hailo-models" / f"{MODEL_NAME}.hef"

# Klasse 0 i COCO-modellen er person
PERSON_CLASS = 0

DATABASE = ROOT / "data" / "database" / "presence.sqlite3"
DEVICE_ID = "picam01"
SENSOR_ID = "camera01"
TOPIC = f"presence/camera/{SENSOR_ID}"

CSV_DIR = ROOT / "data" / "labels" / "camera"


def capture_loop(cap, state, lock, stop_event):
    while not stop_event.is_set():
        success, frame = cap.read()

        if not success:
            time.sleep(0.01)
            continue

        captured_at = datetime.now().astimezone()

        # Bildet og tidspunktet må høre sammen.
        with lock:
            state["frame"] = frame
            state["captured_at"] = captured_at


def letterbox(frame, width, height):
    # Fyll kantene så personene beholder proporsjonene.
    frame_h, frame_w = frame.shape[:2]
    scale = min(width / frame_w, height / frame_h)
    new_w = round(frame_w * scale)
    new_h = round(frame_h * scale)
    left = (width - new_w) // 2
    top = (height - new_h) // 2

    image = cv2.copyMakeBorder(
        cv2.resize(frame, (new_w, new_h)),
        top, height - new_h - top,
        left, width - new_w - left,
        cv2.BORDER_CONSTANT,
        value=PAD_COLOR,
    )
    return image, scale, left, top


def to_camera(box, model_w, model_h, left, top, scale):
    y0, x0, y1, x1 = box[:4]
    return (
        (int((x0 * model_w - left) / scale), int((y0 * model_h - top) / scale)),
        (int((x1 * model_w - left) / scale), int((y1 * model_h - top) / scale)),
    )


def person_detections(output):
    # Sporingen trenger også bokser under CONFIDENCE.
    return [[float(value) for value in box] for box in output[PERSON_CLASS]]


def open_database():
    # Loggeren oppretter tabellen før kameraet starter.
    database = sqlite3.connect(DATABASE, timeout=10)
    database.execute("PRAGMA synchronous=FULL")

    found = database.execute(
        "SELECT 1 FROM sqlite_master"
        " WHERE type='table' AND name='messages'"
    ).fetchone()

    if found is None:
        raise RuntimeError(
            f"Fant ikke tabellen messages i {DATABASE}."
            " Start loggeren med bash p4.sh start."
        )

    return database


def save_count(database, boot_id, seq, captured_at, person_count,
               frame_median, frames, inference_ms, model_name, count_params,
               backlight):
    received_at = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
    measured_at = captured_at.astimezone(timezone.utc).isoformat(timespec="milliseconds")
    uptime_ms = int(time.monotonic() * 1000)

    payload = {
        "type": "measurement",
        "device_id": DEVICE_ID,
        "sensor_id": SENSOR_ID,
        "boot_id": boot_id,
        "seq": seq,
        "uptime_ms": uptime_ms,
        "measured_at_utc": measured_at,
        "data_stage": "collection",
        "unit": "persons",
        "model": model_name,
        "confidence": CONFIDENCE,
        "image_size": IMAGE_SIZE,
        # Lest tilbake fra kameraet. Mangler før 2026-11-17 (da 0).
        "backlight_compensation": backlight,
        "count_method": COUNT_METHOD,
        "count_params": count_params,
        # Den gamle metoden for samme sekund, for sammenligning
        "frame_median": frame_median,
        "frames": frames,
        "inference_ms": round(inference_ms, 1),
        "value": person_count,
    }

    with database:
        database.execute(
            """INSERT INTO messages (
                received_at_utc, topic, device_id,
                boot_id, seq, uptime_ms,
                measured_at_utc, sensor_id,
                value_json, unit, payload_json
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
            (
                received_at,
                TOPIC,
                DEVICE_ID,
                boot_id,
                seq,
                uptime_ms,
                measured_at,
                SENSOR_ID,
                json.dumps(person_count),
                "persons",
                json.dumps(payload, ensure_ascii=False),
            ),
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--show",
        action="store_true",
        help="Vis videovindu med deteksjonsbokser",
    )
    parser.add_argument(
        "--model",
        type=Path,
        default=MODEL_PATH,
        metavar="HEF",
        help=f"Modellfil (standard: {MODEL_PATH})",
    )
    args = parser.parse_args()

    # La systemd og Ctrl+C bruke samme opprydding.
    signal.signal(signal.SIGTERM, signal.default_int_handler)

    boot_id = secrets.randbits(31)
    seq = 0

    database = open_database()

    model_name = args.model.stem
    if not args.model.exists():
        raise SystemExit(
            f"Fant ikke modellfila {args.model}. Se README.md for hvor"
            " den hentes."
        )
    hailo = Hailo(str(args.model))

    tracker = HysteresisTracker(
        high=CONFIDENCE,
        low=LOW_CONFIDENCE,
        min_iou=TRACK_MIN_IOU,
        max_age=TRACK_MAX_AGE,
        min_hits=TRACK_MIN_HITS,
        confirm_window=CONFIRM_WINDOW,
        confirm_score=CONFIRM_SCORE,
        fast_window=FAST_WINDOW,
        fast_score=FAST_SCORE,
        drop_score=DROP_SCORE,
        keep_window=KEEP_WINDOW,
        keep_score=KEEP_SCORE,
    )
    model_h, model_w, _ = hailo.get_input_shape()

    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)

    if not cap.isOpened():
        raise RuntimeError("Kunne ikke åpne kameraet.")

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)

    # Én ramme i buffer gir kortere forsinkelse.
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    cap.set(cv2.CAP_PROP_BACKLIGHT, BACKLIGHT_COMPENSATION)
    backlight = int(cap.get(cv2.CAP_PROP_BACKLIGHT))
    if backlight != BACKLIGHT_COMPENSATION:
        print(
            f"Advarsel: backlight_compensation er {backlight},"
            f" ikke {BACKLIGHT_COMPENSATION}",
            flush=True,
        )

    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    fourcc = "".join(chr((fourcc >> 8 * i) & 0xFF) for i in range(4))
    camera_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    camera_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    camera_fps = cap.get(cv2.CAP_PROP_FPS)

    print(f"Kamera: {camera_w} x {camera_h} {fourcc}")
    print(f"Kamerarate: {camera_fps:.0f} FPS")
    print(f"Kamerabuffer: {cap.get(cv2.CAP_PROP_BUFFERSIZE)}")
    print(f"Motlyskompensasjon: {backlight}")
    print(f"Modell: {args.model}")

    state = {"frame": None, "captured_at": None}
    lock = threading.Lock()
    stop_event = threading.Event()

    capture_thread = threading.Thread(
        target=capture_loop,
        args=(cap, state, lock, stop_event),
        daemon=True,
    )
    capture_thread.start()

    CSV_DIR.mkdir(parents=True, exist_ok=True)
    session = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
    out_path = CSV_DIR / f"person_count_{session}.csv"

    next_log = time.monotonic() + LOG_INTERVAL
    last_fps_time = time.perf_counter()

    box_counts = []
    track_counts = []
    person_count = None
    last_captured = None

    print(f"Database: {DATABASE} ({SENSOR_ID}, boot_id={boot_id})")
    print(f"CSV-fil: {out_path}")
    print(f"Logger hvert {LOG_INTERVAL}. sekund.")

    if args.show:
        print("Trykk Q i videovinduet for å avslutte.")

    try:
        # Skriv hver rad straks, så færrest mulig tellinger går tapt ved strømbrudd.
        with out_path.open("x", newline="", encoding="utf-8", buffering=1) as out_file:
            writer = csv.writer(out_file, delimiter=";")
            writer.writerow(["timestamp", "person_count", "frame_median"])

            while True:
                with lock:
                    frame = state["frame"]
                    captured_at = state["captured_at"]

                # Venter på et nytt bilde, så samme bilde ikke telles to ganger
                if frame is None or captured_at == last_captured:
                    time.sleep(0.005)
                    continue
                last_captured = captured_at

                # Kameraet leverer BGR, mens modellen forventer RGB.
                started = time.perf_counter()
                image, scale, left, top = letterbox(frame, model_w, model_h)
                image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                output = hailo.run(image)
                inference_ms = (time.perf_counter() - started) * 1000

                detections = person_detections(output)
                box_count = sum(box[4] >= CONFIDENCE for box in detections)
                # monotonic påvirkes ikke av endringer i systemtiden
                captured_tick = time.monotonic()

                tracks = tracker.update(captured_tick, detections)
                box_counts.append(box_count)
                track_counts.append(len(tracks))

                if captured_tick >= next_log:
                    person_count = median_count(track_counts)
                    frame_median = median_count(box_counts)
                    frames = len(box_counts)
                    box_counts.clear()
                    track_counts.clear()

                    # Raden får tidspunktet til siste bilde i sekundet
                    timestamp = captured_at.isoformat(timespec="milliseconds")

                    seq += 1
                    try:
                        save_count(
                            database, boot_id, seq, captured_at,
                            person_count, frame_median, frames,
                            inference_ms, model_name, tracker.params(),
                            backlight,
                        )
                    except sqlite3.OperationalError as error:
                        # Behold tellingen i CSV selv om databasen er låst.
                        if "locked" not in str(error):
                            raise
                        print(
                            f"{timestamp} | Databasen var låst, seq={seq}"
                            " ble ikke lagret",
                            flush=True,
                        )

                    writer.writerow([timestamp, person_count, frame_median])

                    print(
                        f"{timestamp} | Personer: {person_count}"
                        f" (gammel median: {frame_median})"
                        f" | Bilder: {frames}",
                        flush=True,
                    )

                    # Hopper over passerte intervaller hvis behandlingen er treg
                    skipped = int((captured_tick - next_log) // LOG_INTERVAL)
                    next_log += (skipped + 1) * LOG_INTERVAL

                if not args.show:
                    continue

                place = (model_w, model_h, left, top, scale)
                annotated = frame.copy()

                for detection in detections:
                    score = detection[4]
                    color = (0, 255, 0) if score >= CONFIDENCE else (0, 200, 255)
                    corner0, corner1 = to_camera(detection, *place)
                    cv2.rectangle(annotated, corner0, corner1, color, 1)
                    cv2.putText(
                        annotated,
                        f"{score:.2f}",
                        (corner0[0], min(corner1[1] + 15, annotated.shape[0] - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        color,
                        1,
                    )

                for track in tracks:
                    corner0, corner1 = to_camera(track.box, *place)
                    cv2.rectangle(annotated, corner0, corner1, (255, 128, 0), 3)
                    cv2.putText(
                        annotated,
                        f"ID {track.id} ({track.score:.2f})",
                        (corner0[0], max(corner0[1] - 6, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (255, 128, 0),
                        2,
                    )

                now = time.perf_counter()
                fps = 1.0 / max(now - last_fps_time, 1e-6)
                last_fps_time = now

                smoothed = "-" if person_count is None else person_count
                cv2.putText(
                    annotated,
                    f"I bildet: {box_count} | Spor: {len(tracks)}"
                    f" | Glattet: {smoothed} | FPS: {fps:.1f}",
                    (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.75,
                    (0, 255, 0),
                    2,
                )

                cv2.imshow(WINDOW_NAME, annotated)

                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

                try:
                    visible = cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE)
                except cv2.error:
                    break

                if visible < 1:
                    break

    except KeyboardInterrupt:
        print("\nLogging avsluttet.")

    finally:
        stop_event.set()
        capture_thread.join(timeout=2)
        cap.release()
        hailo.close()
        database.close()
        if args.show:
            cv2.destroyAllWindows()
        print(f"Loggfil: {out_path}")


if __name__ == "__main__":
    main()
