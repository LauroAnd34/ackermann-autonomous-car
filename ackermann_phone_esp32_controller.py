"""Carro autonomo Ackermann: celular Android (camera) + ESP32 (ponte H + servo).

Este arquivo e uma adaptacao do ackermann_robot_right_lane_controller.py
(codigo original para Raspberry Pi + camera USB). A parte de visao e
controle (detect_lane, controller, calculate_motor_speeds) e EXATAMENTE
a mesma matematica ja validada no simulador web e no arquivo original --
so foi trocada a "ponta": em vez de GPIO/gpiozero da Raspberry Pi, este
script roda no celular (Termux) e manda os comandos ja calculados para
uma ESP32 via Wi-Fi (UDP), que so aciona motores e servo, sem tomar
nenhuma decisao sozinha.

Fluxo:
  camera do celular (app IP Webcam, http://127.0.0.1:8080/video)
    -> este script (Termux/Python) calcula steer e velocidade
    -> pacote UDP "L,<left_pct>,<left_dir>,<right_pct>,<right_dir>,<servo_us>"
    -> ESP32 (esp32_hbridge_wifi_controller.ino) aciona a ponte H e o servo

Testar ANTES de ir para o celular:
  1) Neste Mac/PC, com uma webcam ou video qualquer:
       python3 ackermann_phone_esp32_controller.py --dry-run --camera 0
     (--dry-run nunca abre socket UDP; so mostra janelas de debug)
  2) No celular (Termux), ainda com --dry-run, apontando para o IP Webcam:
       python3 ackermann_phone_esp32_controller.py --dry-run \
         --camera http://127.0.0.1:8080/video --no-display
  3) So depois de ver os numeros de steer/velocidade fazendo sentido,
     rodar de verdade (sem --dry-run) com a ESP32 ligada.
"""

import argparse
import socket
import sys
import time
from collections import deque

try:
    import cv2
    import numpy as np
except Exception:
    cv2 = None
    np = None


# ==========================
# CONFIGURACOES DO SERVO
# Mesmos valores/formulas do codigo original da Raspberry Pi. O "valor"
# do servo (-0.50 a 1.00, centro 0.25) e convertido aqui para pulso em
# microssegundos, que e o que a ESP32 realmente usa (servo.writeMicroseconds).
# ==========================
SERVO_MIN_REAL = -0.50
SERVO_MAX_REAL = 1.00
SERVO_CENTRO = 0.25
SERVO_SMOOTHING = 0.30
SERVO_HISTORY = 5

# ==========================
# VELOCIDADE DOS MOTORES (duty cycle em %, 0-100)
# Mesmos valores do codigo original.
# ==========================
VEL_BASE = 54
VEL_CURVA = 36
VEL_BUSCA = 12
VEL_MIN = 0
VEL_MAX = 80

# ==========================
# REDE (ESP32 como Access Point Wi-Fi -- ver esp32_hbridge_wifi_controller.ino)
# ==========================
ESP32_IP = "192.168.4.1"
ESP32_PORT = 4210
COMMAND_TIMEOUT_S = 0.4  # se nao conseguir mandar por mais que isso, tenta reconectar o socket

# ==========================
# CAMERA / VISAO
# Mesmos parametros de percepcao do codigo original. O que muda e so a
# ORIGEM do frame: por padrao aqui e a URL do app IP Webcam do celular.
# ==========================
CAMERA_DEFAULT = "http://127.0.0.1:8080/video"
CAMERA_WIDTH = 320
CAMERA_HEIGHT = 240
CAMERA_FPS = 30
ROI_TOP = 0.42
LINHA_BRANCA_THRESH = 185

RIGHT_TARGET_PX = 42
KP_OFFSET = 1.0 / 76.0
KP_SLOPE = 1.05


def clamp(value, low, high):
    return max(low, min(high, value))


def fmt(value):
    return "None" if value is None else f"{value:.1f}"


class AutonomousCar:
    def __init__(self, args):
        self.args = args
        self.dry_run = args.dry_run
        self.display = not args.no_display
        self.running = True

        self.cap = None
        self.sock = None

        self.servo_history = deque(maxlen=SERVO_HISTORY)
        self.servo_atual = SERVO_CENTRO
        self.last_steer_cmd = 0.0
        self.last_right_offset = RIGHT_TARGET_PX
        self.frame_count = 0
        self.last_log = 0

        self.setup_network()
        self.setup_camera()

    # ------------------------------------------------------------------
    # Rede: manda comandos ja calculados para a ESP32 via UDP.
    # A ESP32 nao decide nada, so executa o que chega aqui.
    # ------------------------------------------------------------------
    def setup_network(self):
        if self.dry_run:
            print("DRY-RUN: rede/ESP32 desativada (nada e enviado)")
            return
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.esp32_addr = (self.args.esp32_ip, self.args.esp32_port)
        print(f"Comandos serao enviados via UDP para {self.args.esp32_ip}:{self.args.esp32_port}")
        print("Confirme que o celular esta conectado na rede Wi-Fi da ESP32 antes de continuar.")

    def send_command(self, left_pct, left_dir, right_pct, right_dir, servo_us):
        if self.dry_run or self.sock is None:
            return
        msg = f"L,{left_pct},{left_dir},{right_pct},{right_dir},{servo_us}\n"
        try:
            self.sock.sendto(msg.encode("ascii"), self.esp32_addr)
        except OSError as error:
            # Nao trava o loop de percepcao por causa de um pacote perdido;
            # a ESP32 tem watchdog proprio e para os motores sozinha se
            # parar de receber comandos.
            print(f"AVISO: falha ao enviar comando UDP: {error}")

    def stop_motors(self):
        self.send_command(0, 1, 0, 1, self.servo_pulse_us(SERVO_CENTRO))

    # ------------------------------------------------------------------
    # Camera: aceita indice USB (int) ou URL (string, ex. IP Webcam).
    # ------------------------------------------------------------------
    def setup_camera(self):
        if cv2 is None:
            raise RuntimeError(
                "OpenCV/numpy nao estao disponiveis. No Termux: "
                "pkg install python opencv-python numpy (ou pip install opencv-python-headless numpy)"
            )
        source = self.args.camera
        is_url = isinstance(source, str) and source.startswith(("http://", "https://"))
        cap_source = source if is_url else int(source)
        backend = 0 if is_url or not sys.platform.startswith("linux") else cv2.CAP_V4L2

        self.cap = cv2.VideoCapture(cap_source, backend) if backend else cv2.VideoCapture(cap_source)
        if not is_url:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.args.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.args.height)
            self.cap.set(cv2.CAP_PROP_FPS, self.args.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        if not self.cap.isOpened():
            raise RuntimeError(
                f"Nao consegui abrir a camera '{source}'. "
                "Se for o celular, confirme que o app IP Webcam esta com 'Start server' ativo."
            )

        ok, frame = self.cap.read()
        if not ok or frame is None:
            raise RuntimeError("Camera abriu, mas nao entregou frame.")

        print(f"Camera conectada: '{source}', frame={frame.shape[1]}x{frame.shape[0]}")

    # ------------------------------------------------------------------
    # Servo: mesma formula/suavizacao do codigo original, so muda a saida
    # final (microssegundos de pulso em vez de gpiozero.Servo.value).
    # ------------------------------------------------------------------
    def steer_to_servo_value(self, steer_cmd):
        steer_cmd = clamp(steer_cmd, -1.0, 1.0)
        if steer_cmd >= 0:
            return SERVO_CENTRO + steer_cmd * (SERVO_MAX_REAL - SERVO_CENTRO)
        return SERVO_CENTRO + abs(steer_cmd) * (SERVO_MIN_REAL - SERVO_CENTRO)

    def servo_pulse_us(self, value):
        # Mesma conversao que gpiozero.Servo usa internamente:
        # value=-1 -> min_pulse, value=+1 -> max_pulse, value=0 -> meio.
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
    # Visao e controle: identico ao codigo original (nao mudei a formula).
    # ------------------------------------------------------------------
    def preprocess(self, frame):
        roi_y = int(frame.shape[0] * ROI_TOP)
        roi = frame[roi_y:, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, mask = cv2.threshold(blur, self.args.white_threshold, 255, cv2.THRESH_BINARY)
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask, roi_y

    def scan_groups(self, mask, y):
        groups = []
        current = None
        center_x = mask.shape[1] // 2

        for x in range(0, mask.shape[1], 2):
            offset = x - center_x
            white = mask[y, x] > 0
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
                    "offset": best["center"],
                    "dist": dist,
                    "weight": clamp(2.2 - dist / 125.0, 0.45, 2.0),
                    "row": y,
                })

            if left_candidates:
                best = sorted(left_candidates, key=lambda g: abs(g["center"] + 52))[0]
                usable_left.append({
                    "offset": best["center"],
                    "dist": dist,
                    "weight": clamp(1.6 - dist / 175.0, 0.45, 1.45),
                    "row": y,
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
            "mask": mask,
            "roi_y": roi_y,
            "right_offset": right_offset,
            "left_offset": left_offset,
            "dash_offset": dash_offset,
            "target": target,
            "slope": slope,
            "confidence": confidence,
            "right_points": usable_right,
            "left_points": usable_left,
            "dash_points": usable_dash,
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

    # ------------------------------------------------------------------
    def draw_debug(self, frame, lane, steer_cmd, servo_us, speeds, fps):
        roi_y = lane["roi_y"]
        height, width = frame.shape[:2]
        center_x = width // 2

        cv2.rectangle(frame, (0, roi_y), (width - 1, height - 1), (0, 180, 0), 1)
        cv2.line(frame, (center_x, roi_y), (center_x, height), (255, 160, 0), 1)

        for item in lane["right_points"]:
            x = int(center_x + item["offset"])
            y = int(roi_y + item["row"])
            cv2.circle(frame, (x, y), 4, (255, 255, 0), -1)

        for item in lane["left_points"]:
            x = int(center_x + item["offset"])
            y = int(roi_y + item["row"])
            cv2.circle(frame, (x, y), 4, (0, 0, 255), -1)

        target_x = int(center_x + lane["target"])
        cv2.line(frame, (target_x, roi_y), (target_x, height), (0, 255, 255), 1)

        lines = [
            f"right={fmt(lane['right_offset'])} left={fmt(lane['left_offset'])} dash={fmt(lane['dash_offset'])}",
            f"target={lane['target']:.1f} slope={lane['slope']:.2f} conf={lane['confidence']:.2f}",
            f"steer={steer_cmd:.2f} servo_us={servo_us}",
            f"motor L/R={speeds[0]}/{speeds[1]} fps={fps:.1f}",
        ]
        for i, text in enumerate(lines):
            cv2.putText(frame, text, (8, 22 + i * 21), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2)
            cv2.putText(frame, text, (8, 22 + i * 21), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 1)
        return frame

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
        print("\n--- INICIANDO NAVEGACAO AUTONOMA (celular + ESP32) ---")
        print("Use Ctrl+C para parar. Com janela aberta, pressione q ou ESC.")

        try:
            while self.running:
                start = time.time()
                ok, frame = self.cap.read()
                if not ok or frame is None:
                    print("ERRO: falha ao capturar frame")
                    self.stop_motors()
                    time.sleep(0.05)
                    continue

                self.frame_count += 1
                lane = self.detect_lane(frame)
                steer_cmd, speed = self.controller(lane)
                servo_us = self.update_servo(steer_cmd)
                speeds = self.calculate_motor_speeds(speed, steer_cmd)
                self.send_command(speeds[0], 1, speeds[1], 1, servo_us)

                fps = 1.0 / max(time.time() - start, 0.001)
                self.log_status(lane, steer_cmd, servo_us, speeds, fps)

                if self.display:
                    debug = self.draw_debug(frame.copy(), lane, steer_cmd, servo_us, speeds, fps)
                    cv2.imshow("camera", debug)
                    cv2.imshow("mask", lane["mask"])
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q")):
                        print("Parada solicitada pela tecla")
                        break

                if self.args.loop_delay > 0:
                    time.sleep(self.args.loop_delay)

        except KeyboardInterrupt:
            print("\nInterrompido pelo usuario")
        finally:
            self.cleanup()

    def cleanup(self):
        print("\n--- FINALIZANDO COM SEGURANCA ---")
        self.running = False
        try:
            self.stop_motors()
            time.sleep(0.15)
            if self.sock is not None:
                self.sock.close()
            if self.cap is not None:
                self.cap.release()
            if self.display:
                cv2.destroyAllWindows()
        finally:
            print("Sistema finalizado")


def parse_args():
    parser = argparse.ArgumentParser(description="Carro autonomo Ackermann: celular (camera) + ESP32 (motores/servo)")
    parser.add_argument("--camera", default=CAMERA_DEFAULT, help="Indice da camera USB (0,1,...) ou URL do IP Webcam")
    parser.add_argument("--width", type=int, default=CAMERA_WIDTH)
    parser.add_argument("--height", type=int, default=CAMERA_HEIGHT)
    parser.add_argument("--fps", type=int, default=CAMERA_FPS)
    parser.add_argument("--white-threshold", type=int, default=LINHA_BRANCA_THRESH)
    parser.add_argument("--search-steer", type=float, default=0.18, help="Direcao usada quando perde a linha")
    parser.add_argument("--servo-min-pulse", type=float, default=0.0005, help="Pulso minimo do servo, em segundos")
    parser.add_argument("--servo-max-pulse", type=float, default=0.0025, help="Pulso maximo do servo, em segundos")
    parser.add_argument("--esp32-ip", default=ESP32_IP, help="IP da ESP32 (192.168.4.1 = AP padrao do firmware)")
    parser.add_argument("--esp32-port", type=int, default=ESP32_PORT)
    parser.add_argument("--loop-delay", type=float, default=0.0)
    parser.add_argument("--log-interval", type=float, default=0.5)
    parser.add_argument("--dry-run", action="store_true", help="Nao manda nada pela rede; so mostra camera e debug")
    parser.add_argument("--no-display", action="store_true", help="Roda sem janelas OpenCV (recomendado no Termux)")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    print("--- SISTEMA AUTONOMO ACKERMANN: CELULAR + ESP32 ---")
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
