/*
  esp32_hbridge_wifi_controller.ino

  A ESP32 NAO decide nada sozinha. Ela so:
    1) cria uma rede Wi-Fi propria (Access Point) para o celular se conectar;
    2) escuta comandos UDP mandados pelo celular (ackermann_phone_esp32_controller.py);
    3) aciona a ponte H (2 motores DC) e o servo de direcao de acordo com o
       que chegou no ultimo comando;
    4) se parar de receber comando por mais que WATCHDOG_TIMEOUT_MS, para
       tudo sozinha (seguranca: celular travou/desconectou = carro para).

  Formato do comando UDP (texto, uma linha por pacote), mandado pelo celular:
    L,<left_pct 0-100>,<left_dir 0|1>,<right_pct 0-100>,<right_dir 0|1>,<servo_us>

  Exemplo: "L,54,1,51,1,1730"

  BIBLIOTECAS NECESSARIAS (instalar pela Arduino IDE > Ferramentas > Gerenciar
  Bibliotecas, ou Library Manager):
    - "ESP32Servo" (by Kevin Harrington / madhephaestus)
  O resto (WiFi.h, WiFiUdp.h) ja vem com o pacote de placas ESP32.

  PLACA (Arduino IDE > Ferramentas > Placa): qualquer "ESP32 Dev Module"
  generica serve, desde que os pinos abaixo existam na sua placa.
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>

// ==========================
// PINAGEM (ajuste aqui se sua fiacao for diferente)
// Motor ESQUERDO (motor A da ponte H): ENA + IN1 + IN2
// Motor DIREITO  (motor B da ponte H): ENB + IN3 + IN4
// ==========================
const int PIN_ENA = 15;  // PWM motor esquerdo
const int PIN_IN1 = 25;  // direcao motor esquerdo
const int PIN_IN2 = 26;  // direcao motor esquerdo (era D35 no pedido original:
                          // GPIO35 e' input-only na ESP32, nao pode acionar nada.
                          // Troquei para GPIO26 -- religue esse fio.)
const int PIN_IN3 = 33;  // direcao motor direito
const int PIN_IN4 = 32;  // direcao motor direito
const int PIN_ENB = 2;   // PWM motor direito (mesmo pino do LED azul de bordo
                          // em muitas placas: a luz vai variar de brilho junto
                          // com o motor direito, isso e' inofensivo)
const int PIN_SERVO = 13; // servo de direcao (nao fazia parte da lista original;
                           // e' o pino novo para o servo Ackermann)

// ==========================
// REDE (a ESP32 cria a propria rede; o celular se conecta nela)
// ==========================
const char *AP_SSID = "AckermannCar";
const char *AP_PASSWORD = "troque-esta-senha"; // minimo 8 caracteres (WPA2)
const unsigned int UDP_PORT = 4210;

// ==========================
// SEGURANCA
// ==========================
const unsigned long WATCHDOG_TIMEOUT_MS = 400; // sem comando novo nesse tempo = para tudo
const int SERVO_CENTER_US = 1500;
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;
const int PWM_FREQ_HZ = 5000;
const int PWM_RESOLUTION_BITS = 8; // 0-255

WiFiUDP udp;
Servo steeringServo;
unsigned long lastCommandMs = 0;
char packetBuffer[128];

void setMotor(int pinIn1, int pinIn2, int pinEnable, int pct, int dir) {
  pct = constrain(pct, 0, 100);
  digitalWrite(pinIn1, dir ? HIGH : LOW);
  digitalWrite(pinIn2, dir ? LOW : HIGH);
  int duty = map(pct, 0, 100, 0, 255);
  analogWrite(pinEnable, duty);
}

void stopEverything() {
  setMotor(PIN_IN1, PIN_IN2, PIN_ENA, 0, 1);
  setMotor(PIN_IN3, PIN_IN4, PIN_ENB, 0, 1);
  steeringServo.writeMicroseconds(SERVO_CENTER_US);
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);

  // Arduino-ESP32 core 3.x: analogWrite ja escolhe a frequencia/resolucao
  // automaticamente. Se sua versao da core for mais antiga e o motor nao
  // reagir, troque as duas linhas "analogWrite(...)" em setMotor() por
  // ledcAttach(pino, PWM_FREQ_HZ, PWM_RESOLUTION_BITS) aqui no setup()
  // e ledcWrite(pino, duty) dentro de setMotor().

  steeringServo.setPeriodHertz(50);
  steeringServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);

  stopEverything(); // estado seguro ANTES de ligar o Wi-Fi

  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("Access Point criado. IP: ");
  Serial.println(WiFi.softAPIP()); // deve ser 192.168.4.1

  udp.begin(UDP_PORT);
  Serial.print("Escutando UDP na porta ");
  Serial.println(UDP_PORT);
  Serial.println("Conecte o celular na rede Wi-Fi acima e rode o script Python.");

  lastCommandMs = millis();
}

void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    int len = udp.read(packetBuffer, sizeof(packetBuffer) - 1);
    if (len > 0) {
      packetBuffer[len] = '\0';
      handleCommand(packetBuffer);
      lastCommandMs = millis();
    }
  }

  if (millis() - lastCommandMs > WATCHDOG_TIMEOUT_MS) {
    stopEverything();
  }
}

void handleCommand(char *line) {
  // Formato esperado: L,leftPct,leftDir,rightPct,rightDir,servoUs
  if (line[0] != 'L' || line[1] != ',') return;

  char *token = strtok(line + 2, ",");
  int values[5];
  int count = 0;
  while (token != NULL && count < 5) {
    values[count++] = atoi(token);
    token = strtok(NULL, ",");
  }
  if (count != 5) {
    Serial.println("Comando invalido, ignorado");
    return;
  }

  int leftPct = values[0];
  int leftDir = values[1];
  int rightPct = values[2];
  int rightDir = values[3];
  int servoUs = constrain(values[4], SERVO_MIN_US, SERVO_MAX_US);

  setMotor(PIN_IN1, PIN_IN2, PIN_ENA, leftPct, leftDir);
  setMotor(PIN_IN3, PIN_IN4, PIN_ENB, rightPct, rightDir);
  steeringServo.writeMicroseconds(servoUs);
}
