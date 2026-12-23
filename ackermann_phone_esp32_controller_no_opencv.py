"""Versao do ackermann_phone_esp32_controller.py SEM OpenCV.

Use esta versao se o Termux nao conseguir instalar opencv-python (comum:
compilar OpenCV do zero no celular e pesado e falha com frequencia). Aqui a
visao usa so Pillow + numpy, bem mais leve de instalar:

    pkg install python-numpy python-pillow -y

A matematica de deteccao de faixa e controle (detect_lane, controller,
calculate_motor_speeds) e EXATAMENTE a mesma do arquivo com OpenCV -- so a
parte de "pegar um frame da camera" e "transformar em preto e branco" muda.

Camera: em vez de abrir um stream de video, este script pede uma FOTO por
vez ao app IP Webcam (endpoint /shot.jpg), que devolve um JPEG. Funciona
igual para o algoritmo, só limita o FPS ao que o telefone conseguir gerar
foto a foto (normalmente ainda da pra rodar, 5-15 fps).

Testar ANTES de ir para o celular: mesma ideia do outro arquivo.
"""

import argparse
import socket
import sys
import time
import urllib.request
from collections import deque
from io import BytesIO

try:
    import numpy as np
    from PIL import Image
except Exception:
    np = None
    Image = None


SERVO_MIN_REAL = -0.50
SERVO_MAX_REAL = 1.00
SERVO_CENTRO = 0.25
SERVO_SMOOTHING = 0.30
SERVO_HISTORY = 5

VEL_BASE = 54
VEL_CURVA = 36
VEL_BUSCA = 12
VEL_MIN = 0
VEL_MAX = 80

ESP32_IP = "192.168.4.1"
ESP32_PORT = 4210

CAMERA_SNAPSHOT_URL = "http://127.0.0.1:8080/shot.jpg"
ROI_TOP = 0.42
LINHA_BRANCA_THRESH = 185

RIGHT_TARGET_PX = 42
KP_OFFSET = 1.0 / 76.0
KP_SLOPE = 1.05


def clamp(value, low, high):
    return max(low, min(high, value))


def fmt(value):
    return "None" if value is None else f"{value:.1f}"


def box_blur(gray):
    """Blur simples 3x3 via numpy, sem depender de cv2.GaussianBlur."""
    padded = np.pad(gray.astype(np.float32), 1, mode="edge")
    out = np.zeros_like(gray, dtype=np.float32)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            out += padded[1 + dy: 1 + dy + gray.shape[0], 1 + dx: 1 + dx + gray.shape[1]]
    return out / 9.0


def denoise_mask(mask):
    """Abertura+fechamento morfologico bem simples (3x3), sem cv2.morphologyEx."""
    def erode(m):
        p = np.pad(m, 1, mode="constant", constant_values=0)
        out = m.copy()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                out &= p[1 + dy: 1 + dy + m.shape[0], 1 + dx: 1 + dx + m.shape[1]]
        return out

    def dilate(m):
        p = np.pad(m, 1, mode="constant", constant_values=0)
        out = m.copy()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                out |= p[1 + dy: 1 + dy + m.shape[0], 1 + dx: 1 + dx + m.shape[1]]
        return out

    opened = dilate(erode(mask))
    closed = erode(dilate(opened))
    return closed


class AutonomousCar:
    def __init__(self, args):
        self.args = args
        self.dry_run = args.dry_run
        self.sock = None

        self.servo_history = deque(maxlen=SERVO_HISTORY)
        self.servo_atual = SERVO_CENTRO
        self.last_steer_cmd = 0.0
        self.last_right_offset = RIGHT_TARGET_PX
        self.frame_count = 0
        self.last_log = 0

        self.setup_network()
        self.check_camera()

    def setup_network(self):
        if self.dry_run:
            print("DRY-RUN: rede/ESP32 desativada (nada e enviado)")
            return
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.esp32_addr = (self.args.esp32_ip, self.args.esp32_port)
        print(f"Comandos serao enviados via UDP para {self.args.esp32_ip}:{self.args.esp32_port}")

    def send_command(self, left_pct, left_dir, right_pct, right_dir, servo_us):
        if self.dry_run or self.sock is None:
            return
        msg = f"L,{left_pct},{left_dir},{right_pct},{right_dir},{servo_us}\n"
        try:
            self.sock.sendto(msg.encode("ascii"), self.esp32_addr)
        except OSError as error:
            print(f"AVISO: falha ao enviar comando UDP: {error}")

    def stop_motors(self):
        self.send_command(0, 1, 0, 1, self.servo_pulse_us(SERVO_CENTRO))

    def check_camera(self):
        if np is None or Image is None:
            raise RuntimeError(
                "numpy/Pillow nao estao disponiveis. No Termux: "
                "pkg install python-numpy python-pillow"
            )
        frame = self.grab_frame()
        if frame is None:
            raise RuntimeError(
                f"Nao consegui buscar frame de '{self.args.camera_url}'. "
                "Confirme que o app IP Webcam esta com 'Start server' ativo."
            )
        print(f"Camera OK via snapshot HTTP: {self.args.camera_url}, frame={frame.shape[1]}x{frame.shape[0]}")

    def grab_frame(self):
        try:
            with urllib.request.urlopen(self.args.camera_url, timeout=1.5) as resp:
                data = resp.read()
            image = Image.open(BytesIO(data)).convert("RGB")
            # O IP Webcam manda a foto na resolucao nativa da camera do celular
            # (as vezes 2000px+ de largura). Toda a logica de deteccao (offsets
            # em pixels, janelas de 14-145px, etc.) foi calibrada para uma
            # largura pequena (~320px), entao redimensionamos aqui antes de
            # processar -- sem isso os offsets saem 5-10x maiores do que o
            # esperado e nada bate com as janelas de deteccao.
            if image.width > self.args.width:
                new_height = int(image.height * (self.args.width / image.width))
                image = image.resize((self.args.width, new_height), Image.BILINEAR)
            return np.array(image)
        except Exception as error:
            print(f"ERRO ao buscar frame: {error}")
            return None

    # ------------------------------------------------------------------
    def steer_to_servo_value(self, steer_cmd):
        steer_cmd = clamp(steer_cmd, -1.0, 1.0)
        if steer_cmd >= 0:
            return SERVO_CENTRO + steer_cmd * (SERVO_MAX_REAL - SERVO_CENTRO)
        return SERVO_CENTRO + abs(steer_cmd) * (SERVO_MIN_REAL - SERVO_CENTRO)

    def servo_pulse_us(self, value):
        min_us = self.args.servo_min_pulse * 1_000_000
        max_us = self.args.servo_max_pulse * 1_000_000
        value = clamp(value, -1.0, 1.0)
        return int(round(min_us + (value + 1.0) / 2.0 * (max_us - min_us)))

    def update_servo(self, steer_cmd):
        target = self.steer_to_servo_value(steer_cmd)
        self.servo_history.append(target)
        average = sum(self.servo_history) / len(self.servo_history)
        self.servo_atual = self.servo_atual * (1 - SERVO_SMOOTHING) + average * SERVO_SMOOTHING
        self.servo_atual = clamp(self.servo_atual, SERVO_MIN_REAL, SERVO_MAX_REAL)
        return self.servo_pulse_us(self.servo_atual)

    # ------------------------------------------------------------------
    # Visao: mesmo resultado do preprocess() com cv2 (ROI + cinza + blur +
    # threshold + abertura/fechamento), so que com numpy puro.
    # ------------------------------------------------------------------
    def preprocess(self, frame):
        roi_y = int(frame.shape[0] * ROI_TOP)
        roi = frame[roi_y:, :]
        gray = roi[:, :, 0] * 0.299 + roi[:, :, 1] * 0.587 + roi[:, :, 2] * 0.114
        blurred = box_blur(gray)
        mask = (blurred > self.args.white_threshold)
        mask = denoise_mask(mask)
        return mask, roi_y

    def scan_groups(self, mask, y):
        groups = []
        current = None
        width = mask.shape[1]
        center_x = width // 2

        for x in range(0, width, 2):
            offset = x - center_x
            white = bool(mask[y, x])
            if white:
                if current is None:
                    current = {"start": offset, "end": offset, "count": 0}
                current["end"] = offset
                current["count"] += 1
            elif current is not None:
                groups.append(self.to_group(current))
                current = None

        if current is not None:
            groups.append(self.to_group(current))

        return [g for g in groups if 2 <= g["width"] <= 38]

    @staticmethod
    def to_group(raw):
        return {
            "start": raw["start"],
            "end": raw["end"],
            "center": (raw["start"] + raw["end"]) / 2.0,
            "width": raw["end"] - raw["start"] + 2,
            "count": raw["count"],
        }

    @staticmethod
    def weighted_offset(items):
        if not items:
            return None
        total = sum(item["weight"] for item in items)
        return sum(item["offset"] * item["weight"] for item in items) / total

    @staticmethod
    def line_slope(items):
        if len(items) < 2:
            return 0.0
        ordered = sorted(items, key=lambda item: item["dist"])
        near = ordered[:3]
        far = ordered[-3:]
        near_offset = sum(item["offset"] for item in near) / len(near)
        far_offset = sum(item["offset"] for item in far) / len(far)
        span = max(1.0, far[-1]["dist"] - near[0]["dist"])
        return clamp((far_offset - near_offset) / span, -1.0, 1.0)

    @staticmethod
    def lane_target(right_offset, dash_offset):
        if right_offset is None or dash_offset is None:
            return None
        lane_width = right_offset - dash_offset
        if lane_width < 34 or lane_width > 120:
            return None
        return clamp(lane_width * 0.42, 30, 50)

    def detect_lane(self, frame):
        mask, roi_y = self.preprocess(frame)
        rows = [int(mask.shape[0] * p) for p in [0.86, 0.78, 0.69, 0.60, 0.50, 0.40, 0.31, 0.23]]
        usable_right = []
        usable_left = []
        usable_dash = []
        expected_right = clamp(self.last_right_offset, 28, 112)

        for i, y in enumerate(rows):
            dist = 18 + i * 22
            groups = self.scan_groups(mask, y)
            if len(groups) >= 7:
                continue

            right_candidates = [g for g in groups if 14 < g["center"] < 145]
            left_candidates = [g for g in groups if g["center"] < -30]
            dash_candidates = [g for g in groups if abs(g["center"]) <= 42]

            if right_candidates:
                best = sorted(
                    right_candidates,
                    key=lambda g: abs(g["center"] - expected_right) + max(0, g["width"] - 16) * 2,
                )[0]
                usable_right.append({
                    "offset": best["center"], "dist": dist,
                    "weight": clamp(2.2 - dist / 125.0, 0.45, 2.0), "row": y,
                })
            if left_candidates:
                best = sorted(left_candidates, key=lambda g: abs(g["center"] + 52))[0]
                usable_left.append({
                    "offset": best["center"], "dist": dist,
                    "weight": clamp(1.6 - dist / 175.0, 0.45, 1.45), "row": y,
                })
            if dash_candidates:
                best = sorted(dash_candidates, key=lambda g: abs(g["center"]))[0]
                usable_dash.append({"offset": best["center"], "dist": dist, "weight": 1.0, "row": y})

        right_offset = self.weighted_offset(usable_right)
        left_offset = self.weighted_offset(usable_left)
        dash_offset = self.weighted_offset(usable_dash)
        slope = self.line_slope(usable_right)
        target = self.lane_target(right_offset, dash_offset) or RIGHT_TARGET_PX
        confidence = clamp(len(usable_right) * 0.18, 0.0, 1.0)

        if right_offset is not None:
            self.last_right_offset = right_offset

        return {
            "right_offset": right_offset, "left_offset": left_offset, "dash_offset": dash_offset,
            "target": target, "slope": slope, "confidence": confidence,
        }

    def controller(self, lane):
        right = lane["right_offset"]
        left = lane["left_offset"]
        target = lane["target"]
        slope = lane["slope"]

        if right is None:
            steer = self.last_steer_cmd * 0.92 or self.args.search_steer
            speed = VEL_BUSCA
        else:
            steer = (right - target) * KP_OFFSET + slope * KP_SLOPE
            if left is not None and left > -50 and right > 44:
                steer += 0.34
            if lane["dash_offset"] is None and right > 78:
                steer += 0.16
            if lane["dash_offset"] is None and right > 98:
                steer += 0.26
            if right < 36:
                steer -= 0.22
            speed = VEL_CURVA if abs(steer) > 0.38 or lane["confidence"] < 0.55 else VEL_BASE

        steer = clamp(steer, -1.0, 1.0)
        speed = int(clamp(speed, 0, VEL_MAX))
        self.last_steer_cmd = steer
        return steer, speed

    def calculate_motor_speeds(self, speed, steer_cmd):
        turn = abs(steer_cmd)
        inner_factor = 1.0 - min(0.18, turn * 0.12)
        if steer_cmd < -0.05:
            return int(speed * inner_factor), speed
        if steer_cmd > 0.05:
            return speed, int(speed * inner_factor)
        return speed, speed

    def log_status(self, lane, steer_cmd, servo_us, speeds, fps):
        now = time.time()
        if now - self.last_log < self.args.log_interval:
            return
        self.last_log = now
        print(
            f"frame={self.frame_count} "
            f"right={fmt(lane['right_offset'])} left={fmt(lane['left_offset'])} "
            f"target={lane['target']:.1f} steer={steer_cmd:.2f} servo_us={servo_us} "
            f"motor={speeds[0]}/{speeds[1]} conf={lane['confidence']:.2f} fps={fps:.1f}"
        )

    def run(self):
        print("\n--- INICIANDO NAVEGACAO AUTONOMA (celular sem OpenCV + ESP32) ---")
        print("Use Ctrl+C para parar.")
        try:
            while True:
                start = time.time()
                frame = self.grab_frame()
                if frame is None:
                    self.stop_motors()
                    time.sleep(0.1)
                    continue

                self.frame_count += 1
                lane = self.detect_lane(frame)
                steer_cmd, speed = self.controller(lane)
                servo_us = self.update_servo(steer_cmd)
                speeds = self.calculate_motor_speeds(speed, steer_cmd)
                self.send_command(speeds[0], 1, speeds[1], 1, servo_us)

                fps = 1.0 / max(time.time() - start, 0.001)
                self.log_status(lane, steer_cmd, servo_us, speeds, fps)

        except KeyboardInterrupt:
            print("\nInterrompido pelo usuario")
        finally:
            self.cleanup()

    def cleanup(self):
        print("\n--- FINALIZANDO COM SEGURANCA ---")
        try:
            self.stop_motors()
            time.sleep(0.15)
            if self.sock is not None:
                self.sock.close()
        finally:
            print("Sistema finalizado")


def parse_args():
    parser = argparse.ArgumentParser(description="Carro autonomo Ackermann: celular sem OpenCV + ESP32")
    parser.add_argument("--camera-url", default=CAMERA_SNAPSHOT_URL, help="URL de snapshot do IP Webcam (/shot.jpg)")
    parser.add_argument("--width", type=int, default=320, help="Largura de trabalho (px) apos redimensionar o frame")
    parser.add_argument("--white-threshold", type=int, default=LINHA_BRANCA_THRESH)
    parser.add_argument("--search-steer", type=float, default=0.18)
    parser.add_argument("--servo-min-pulse", type=float, default=0.0005)
    parser.add_argument("--servo-max-pulse", type=float, default=0.0025)
    parser.add_argument("--esp32-ip", default=ESP32_IP)
    parser.add_argument("--esp32-port", type=int, default=ESP32_PORT)
    parser.add_argument("--log-interval", type=float, default=0.5)
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    args.camera_url = args.camera_url
    print("--- SISTEMA AUTONOMO ACKERMANN: CELULAR (SEM OPENCV) + ESP32 ---")
    car = None
    try:
        car = AutonomousCar(args)
        time.sleep(1.0)
        car.run()
    except Exception as error:
        print(f"ERRO FATAL: {error}")
        if car is not None:
            car.cleanup()
        sys.exit(1)
