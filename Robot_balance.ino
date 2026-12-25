#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>

#define MPU_ADDR 0x68

#define ENA 25
#define IN1 26
#define IN2 27

#define ENB 33
#define IN3 16
#define IN4 17

const char* ssid = "Robot Balance";
const char* password = "12345678";

WebServer server(80);

const int PWM_FREQ = 20000;
const int PWM_RES = 8;

float Kp = 20.0;
float Ki = 0.0;
float Kd = 0.8;

float angle = 0;
float accAngle = 0;
float gyroRate = 0;
float gyroOffset = 0;

float error = 0;
float previousError = 0;
float integral = 0;
float derivative = 0;
float output = 0;

float driveCommand = 0;
float turnCommand = 0;

float setpoint = 0;
float trimAngle = 0;

const float MAX_LEAN = 5.0;
const float MAX_TURN = 65.0;

const int MOTOR_MIN_PWM = 45;

int LEFT_DIR = 1;
int RIGHT_DIR = 1;
int CONTROL_SIGN = 1;

bool balanceEnabled = false;
bool emergencyStop = false;
bool sensorOK = false;

unsigned long previousTime = 0;
unsigned long lastCommandTime = 0;
unsigned long lastStatusPrint = 0;

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>BERYL BOT CONTROLLER</title>

<style>
* {
  box-sizing: border-box;
  margin: 0;
  padding: 0;
}

body {
  background: #080d18;
  color: #e8f4ff;
  font-family: Arial, sans-serif;
  padding: 18px;
}

.container {
  max-width: 900px;
  margin: auto;
}

header {
  padding: 20px;
  border: 1px solid #164e63;
  border-radius: 16px;
  background: #101c2d;
  margin-bottom: 18px;
}

header h1 {
  color: #22d3ee;
  font-size: 23px;
  letter-spacing: 1px;
}

header p {
  color: #91a4bd;
  margin-top: 7px;
  font-size: 13px;
}

.status {
  display: flex;
  align-items: center;
  gap: 8px;
  margin-top: 15px;
  font-size: 13px;
}

.dot {
  width: 9px;
  height: 9px;
  background: #facc15;
  border-radius: 50%;
}

.dot.online {
  background: #22c55e;
}

.grid {
  display: grid;
  grid-template-columns: repeat(2, 1fr);
  gap: 14px;
}

.card {
  background: #101c2d;
  border: 1px solid #24364d;
  border-radius: 15px;
  padding: 18px;
}

.card h3 {
  font-size: 13px;
  color: #91a4bd;
  margin-bottom: 13px;
}

.value {
  font-size: 32px;
  color: #22d3ee;
  font-weight: bold;
}

.unit {
  font-size: 13px;
  color: #91a4bd;
}

.full {
  grid-column: 1 / -1;
}

.buttons {
  display: grid;
  grid-template-columns: repeat(2, 1fr);
  gap: 10px;
  margin-top: 15px;
}

button {
  border: none;
  border-radius: 10px;
  padding: 14px;
  font-size: 14px;
  font-weight: bold;
  cursor: pointer;
  color: white;
  background: #164e63;
  touch-action: manipulation;
}

button:active {
  transform: scale(.97);
}

.arm {
  background: #087f5b;
}

.stop {
  background: #dc2626;
}

.reset {
  background: #334155;
}

.joystick-area {
  display: flex;
  justify-content: center;
  margin: 20px 0;
}

.joystick {
  width: 210px;
  height: 210px;
  border-radius: 50%;
  background: #172b42;
  border: 2px solid #22d3ee;
  position: relative;
  touch-action: none;
}

.stick {
  width: 70px;
  height: 70px;
  border-radius: 50%;
  background: #0891b2;
  border: 3px solid #67e8f9;
  position: absolute;
  top: 50%;
  left: 50%;
  transform: translate(-50%, -50%);
  pointer-events: none;
}

.label {
  color: #91a4bd;
  font-size: 12px;
  margin-bottom: 8px;
}

input[type=range] {
  width: 100%;
  accent-color: #22d3ee;
  margin: 12px 0;
}

.pid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 10px;
}

.pid input {
  width: 100%;
  padding: 10px;
  border-radius: 7px;
  border: 1px solid #334155;
  background: #080d18;
  color: white;
  margin-top: 6px;
}

small {
  color: #91a4bd;
}

footer {
  text-align: center;
  padding: 25px;
  color: #64748b;
  font-size: 12px;
}

@media(max-width:500px) {
  .grid {
    grid-template-columns: 1fr;
  }

  .full {
    grid-column: auto;
  }
}
</style>
</head>

<body>
<div class="container">

<header>
  <h1>BERYL BOT CONTROLLER</h1>
  <p>ESP32 SELF BALANCING ROBOT</p>

  <div class="status">
    <div class="dot" id="dot"></div>
    <span id="connection">Connecting...</span>
  </div>
</header>

<div class="grid">

  <div class="card">
    <h3>ROBOT ANGLE</h3>
    <div class="value">
      <span id="angle">0.00</span>
      <span class="unit">°</span>
    </div>
  </div>

  <div class="card">
    <h3>PID OUTPUT</h3>
    <div class="value" id="pid">0</div>
  </div>

  <div class="card">
    <h3>ROBOT MODE</h3>
    <div class="value" id="mode" style="font-size:21px">
      DISARMED
    </div>
  </div>

  <div class="card">
    <h3>WIFI CLIENTS</h3>
    <div class="value" id="clients">0</div>
  </div>

  <div class="card full">
    <h3>ROBOT CONTROL</h3>

    <div class="buttons">
      <button class="arm" onclick="armRobot()">
        ACTIVATE BALANCE
      </button>

      <button class="stop" onclick="stopRobot()">
        EMERGENCY STOP
      </button>
    </div>

    <button class="reset" style="width:100%;margin-top:10px"
      onclick="resetRobot()">
      RESET EMERGENCY
    </button>
  </div>

  <div class="card full">
    <h3>JOYSTICK CONTROL</h3>

    <div class="joystick-area">
      <div class="joystick" id="joystick">
        <div class="stick" id="stick"></div>
      </div>
    </div>

    <p class="label" style="text-align:center">
      Geser joystick untuk mengendalikan robot
    </p>

    <div class="buttons">
      <button onclick="manualMove(0,1)">FORWARD</button>
      <button onclick="manualMove(0,-1)">BACKWARD</button>
      <button onclick="manualMove(-1,0)">LEFT</button>
      <button onclick="manualMove(1,0)">RIGHT</button>
      <button class="reset" style="grid-column:1/-1"
        onclick="manualMove(0,0)">STOP MOVEMENT</button>
    </div>
  </div>

  <div class="card full">
    <h3>SPEED CONTROL</h3>
    <div class="label">
      Speed: <span id="speedValue">30</span>%
    </div>
    <input type="range" min="0" max="100" value="30"
      id="speed">
  </div>

  <div class="card full">
    <h3>PID CONFIGURATION</h3>

    <div class="pid">
      <div>
        <small>Kp</small>
        <input type="number" id="kp" value="20" step="0.1">
      </div>

      <div>
        <small>Ki</small>
        <input type="number" id="ki" value="0" step="0.01">
      </div>

      <div>
        <small>Kd</small>
        <input type="number" id="kd" value="0.8" step="0.1">
      </div>
    </div>

    <button style="width:100%;margin-top:15px"
      onclick="updatePID()">
      UPDATE PID
    </button>
  </div>

</div>

<footer>
  BERYL BOT CONTROLLER | ESP32 + MPU6050 + L298N
</footer>

</div>

<script>
let drive = 0;
let turn = 0;
let pointerActive = false;
let maxDrive = 0.30;

const joystick = document.getElementById("joystick");
const stick = document.getElementById("stick");

async function request(url) {
  try {
    const response = await fetch(url, {
      cache: "no-store"
    });
    return await response.json();
  } catch(e) {
    return null;
  }
}

async function armRobot() {
  await request("/arm");
}

async function stopRobot() {
  drive = 0;
  turn = 0;
  resetStick();
  await request("/stop");
}

async function resetRobot() {
  await request("/reset");
}

async function updatePID() {
  const kp = document.getElementById("kp").value;
  const ki = document.getElementById("ki").value;
  const kd = document.getElementById("kd").value;

  await request(
    "/pid?kp=" + encodeURIComponent(kp) +
    "&ki=" + encodeURIComponent(ki) +
    "&kd=" + encodeURIComponent(kd)
  );
}

document.getElementById("speed").addEventListener(
  "input", function() {
    maxDrive = Number(this.value) / 100;
    document.getElementById("speedValue").innerText = this.value;
  }
);

function manualMove(x,y) {
  turn = x * 0.5;
  drive = y * maxDrive;
  resetStick();
}

function resetStick() {
  stick.style.left = "50%";
  stick.style.top = "50%";
}

function updateJoystick(e) {
  if (!pointerActive) return;

  const rect = joystick.getBoundingClientRect();

  let x = (e.clientX - rect.left - rect.width/2) /
          (rect.width/2);

  let y = (e.clientY - rect.top - rect.height/2) /
          (rect.height/2);

  const distance = Math.sqrt(x*x + y*y);

  if (distance > 1) {
    x /= distance;
    y /= distance;
  }

  stick.style.left = (50 + x*35) + "%";
  stick.style.top = (50 + y*35) + "%";

  turn = x * 0.5;
  drive = -y * maxDrive;
}

joystick.addEventListener("pointerdown", e => {
  pointerActive = true;
  joystick.setPointerCapture(e.pointerId);
  updateJoystick(e);
});

joystick.addEventListener("pointermove", updateJoystick);

function releaseJoystick() {
  pointerActive = false;
  drive = 0;
  turn = 0;
  resetStick();
}

joystick.addEventListener("pointerup", releaseJoystick);
joystick.addEventListener("pointercancel", releaseJoystick);

setInterval(() => {
  fetch("/cmd?drive=" + drive + "&turn=" + turn,
    {cache:"no-store"}).catch(()=>{});
}, 100);

async function updateStatus() {
  const data = await request("/status");

  if (!data) {
    document.getElementById("connection").innerText =
      "CONNECTION LOST";
    document.getElementById("dot").classList.remove("online");
    return;
  }

  document.getElementById("connection").innerText =
    "ESP32 ONLINE";

  document.getElementById("dot").classList.add("online");

  document.getElementById("angle").innerText =
    Number(data.angle).toFixed(2);

  document.getElementById("pid").innerText =
    Number(data.pid).toFixed(1);

  document.getElementById("clients").innerText =
    data.clients;

  document.getElementById("mode").innerText =
    data.estop ? "EMERGENCY" :
    data.armed ? "BALANCING" : "DISARMED";
}

setInterval(updateStatus, 200);
updateStatus();
</script>

</body>
</html>
)rawliteral";

bool readMPU() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom((uint8_t)MPU_ADDR,
                       (uint8_t)14, (bool)true) != 14) {
    return false;
  }

  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();

  Wire.read();
  Wire.read();

  int16_t gx = Wire.read() << 8 | Wire.read();
  Wire.read();
  Wire.read();
  Wire.read();
  Wire.read();

  accAngle = atan2((float)ay, (float)az)
             * 180.0 / PI;

  gyroRate = (float)gx / 131.0;

  return true;
}

void calibrateGyro() {

  Serial.println("Kalibrasi gyro...");
  Serial.println("Jangan gerakkan MPU6050!");

  long total = 0;

  for (int i = 0; i < 1000; i++) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43);
    Wire.endTransmission(false);

    if (Wire.requestFrom((uint8_t)MPU_ADDR,
                         (uint8_t)6, (bool)true) == 6) {

      int16_t gx = Wire.read() << 8 | Wire.read();
      Wire.read();
      Wire.read();
      Wire.read();
      Wire.read();

      total += gx;
    }

    delay(3);
  }

  gyroOffset = (float)total / 1000.0 / 131.0;

  Serial.println("Kalibrasi selesai!");
}

void setMotor(int pin, int in1, int in2,
              int speed, int direction) {

  speed = constrain(speed, -255, 255);
  speed *= direction;

  if (abs(speed) < MOTOR_MIN_PWM) {
    ledcWrite(pin, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    return;
  }

  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }

  ledcWrite(pin, abs(speed));
}

void motorControl(int left, int right) {

  setMotor(ENA, IN1, IN2, left, LEFT_DIR);
  setMotor(ENB, IN3, IN4, right, RIGHT_DIR);
}

void stopMotor() {

  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void handleRoot() {

  server.send_P(200, "text/html", INDEX_HTML);
}

void handleCommand() {

  if (server.hasArg("drive") && server.hasArg("turn")) {

    driveCommand = constrain(
      server.arg("drive").toFloat(), -1.0, 1.0);

    turnCommand = constrain(
      server.arg("turn").toFloat(), -0.5, 0.5);

    lastCommandTime = millis();
  }

  server.send(200, "application/json", "{\"ok\":true}");
}

void handleArm() {

  if (sensorOK && !emergencyStop && abs(angle) < 10) {

    balanceEnabled = true;

    integral = 0;
    previousError = 0;
    driveCommand = 0;
    turnCommand = 0;
    lastCommandTime = millis();
  }

  server.send(200, "application/json",
              balanceEnabled ? "{\"armed\":true}" :
                               "{\"armed\":false}");
}

void handleStop() {

  emergencyStop = true;
  balanceEnabled = false;

  driveCommand = 0;
  turnCommand = 0;

  stopMotor();

  server.send(200, "application/json", "{\"stopped\":true}");
}

void handleReset() {

  if (sensorOK && abs(angle) < 10) {

    emergencyStop = false;
    balanceEnabled = false;

    driveCommand = 0;
    turnCommand = 0;

    integral = 0;
    previousError = 0;
  }

  server.send(200, "application/json",
              emergencyStop ? "{\"reset\":false}" :
                              "{\"reset\":true}");
}

void handlePID() {

  if (server.hasArg("kp") &&
      server.hasArg("ki") &&
      server.hasArg("kd")) {

    float newKp = server.arg("kp").toFloat();
    float newKi = server.arg("ki").toFloat();
    float newKd = server.arg("kd").toFloat();

    if (isfinite(newKp) && isfinite(newKi) &&
        isfinite(newKd) &&
        newKp >= 0 && newKp <= 200 &&
        newKi >= 0 && newKi <= 50 &&
        newKd >= 0 && newKd <= 20) {

      Kp = newKp;
      Ki = newKi;
      Kd = newKd;

      integral = 0;
      previousError = 0;
    }
  }

  server.send(200, "application/json", "{\"updated\":true}");
}

void handleStatus() {

  String json = "{";

  json += "\"angle\":" + String(angle, 2) + ",";
  json += "\"pid\":" + String(output, 2) + ",";
  json += "\"armed\":" + String(balanceEnabled ? "true" : "false") + ",";
  json += "\"estop\":" + String(emergencyStop ? "true" : "false") + ",";
  json += "\"clients\":" + String(WiFi.softAPgetStationNum());

  json += "}";

  server.send(200, "application/json", json);
}

void setupRoutes() {

  server.on("/", HTTP_GET, handleRoot);
  server.on("/cmd", HTTP_GET, handleCommand);
  server.on("/arm", HTTP_GET, handleArm);
  server.on("/stop", HTTP_GET, handleStop);
  server.on("/reset", HTTP_GET, handleReset);
  server.on("/pid", HTTP_GET, handlePID);
  server.on("/status", HTTP_GET, handleStatus);

  server.begin();
}

void setup() {

  Serial.begin(115200);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  if (!ledcAttach(ENA, PWM_FREQ, PWM_RES)) {
    Serial.println("ENA PWM ERROR");
  }

  if (!ledcAttach(ENB, PWM_FREQ, PWM_RES)) {
    Serial.println("ENB PWM ERROR");
  }

  stopMotor();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();

  delay(1000);

  calibrateGyro();

  sensorOK = readMPU();

  if (sensorOK) {
    angle = accAngle;
  } else {
    Serial.println("MPU6050 ERROR!");
  }

  previousTime = micros();
  lastCommandTime = millis();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);

  Serial.println();
  Serial.println("BERYL BOT CONTROLLER");
  Serial.print("WiFi: ");
  Serial.println(ssid);
  Serial.print("IP Address: ");
  Serial.println(WiFi.softAPIP());

  setupRoutes();
}

void loop() {

  server.handleClient();

  unsigned long currentTime = micros();

  if (currentTime - previousTime < 5000) {
    return;
  }

  float dt = (currentTime - previousTime) / 1000000.0;
  previousTime = currentTime;

  if (dt <= 0 || dt > 0.02) {
    stopMotor();
    return;
  }

  if (!readMPU()) {

    sensorOK = false;
    balanceEnabled = false;
    stopMotor();

    return;
  }

  sensorOK = true;

  gyroRate -= gyroOffset;

  angle = 0.98 * (angle + gyroRate * dt)
        + 0.02 * accAngle;

  if (abs(angle) > 35) {

    emergencyStop = true;
    balanceEnabled = false;

    driveCommand = 0;
    turnCommand = 0;

    stopMotor();

    return;
  }

  if (millis() - lastCommandTime > 500) {
    driveCommand = 0;
    turnCommand = 0;
  }

  if (!balanceEnabled || emergencyStop) {

    output = 0;
    integral = 0;
    stopMotor();

    return;
  }

  setpoint = trimAngle + driveCommand * MAX_LEAN;

  error = angle - setpoint;

  integral += error * dt;
  integral = constrain(integral, -50.0, 50.0);

  derivative = (error - previousError) / dt;

  output = CONTROL_SIGN *
           (Kp * error +
            Ki * integral +
            Kd * derivative);

  previousError = error;

  output = constrain(output, -255.0, 255.0);

  float turnOutput = turnCommand * MAX_TURN;

  int leftMotor = constrain(
    (int)(output - turnOutput), -255, 255);

  int rightMotor = constrain(
    (int)(output + turnOutput), -255, 255);

  motorControl(leftMotor, rightMotor);

  if (millis() - lastStatusPrint >= 200) {

    lastStatusPrint = millis();

    Serial.print("Angle: ");
    Serial.print(angle);

    Serial.print(" | PID: ");
    Serial.print(output);

    Serial.print(" | Setpoint: ");
    Serial.println(setpoint);
  }
}
