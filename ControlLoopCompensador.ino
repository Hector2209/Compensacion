#include <Arduino.h>
#include "ODriveCAN.h"
#include "driver/twai.h"
#include "ODriveESP32TWAI.hpp"
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_FXOS8700.h>
#include <Adafruit_FXAS21002C.h>
#include <MadgwickAHRS.h>

// ─── Configuración ────────────────────────────────────────────────────────────
#define CAN_BAUDRATE      500000
#define ODRV0_NODE_ID     0x10
#define ODRV1_NODE_ID     0x11
#define ODRV2_NODE_ID     0x12
#define ESP32_TWAI_TX_PIN 17
#define ESP32_TWAI_RX_PIN 16
#define GEAR_RATIO        48.0f

// ─── Parámetros del brazo ─────────────────────────────────────────────────────
#define l1 70.0f
#define l2 361.95f
#define l3 172.0f

// ─── Sensores y filtro de Madgwick ────────────────────────────────────────────
Adafruit_FXOS8700 accelmag = Adafruit_FXOS8700(0x8700A, 0x8700B);
Adafruit_FXAS21002C gyro   = Adafruit_FXAS21002C(0x0021002C);
Madgwick filter;

// ─── Continuidad angular ──────────────────────────────────────────────────────
float last_theta1_deg = 0;
float last_theta2_deg = 0;
float last_theta3_deg = 0;

// ─── IMU offsets ──────────────────────────────────────────────────────────────
float offsetAx = 0.035f;
float offsetAy = 0.118f;

// ─── Variable de tiempo ───────────────────────────────────────────────────────
unsigned long previousMicros = 0;

// ─── Integración: velocidad ───────────────────────────────────────────────────
float vx = 0.0f;
float vy = 0.0f;
float vz = 0.0f;

// ─── Low-pass filter sobre aceleración ───────────────────────────────────────
float ax_f  = 0.0f;
float ay_f  = 0.0f;
float az_f  = 0.0f;
float alpha = 0.3f;

// ─── Aceleración y velocidad previas (integración trapezoidal) ────────────────
float ax_prev = 0.0f;
float ay_prev = 0.0f;
float az_prev = 0.0f;
float vx_prev = 0.0f;
float vy_prev = 0.0f;
float vz_prev = 0.0f;

// ─── Integración: posición ────────────────────────────────────────────────────
float px = 0.0f;
float py = 0.0f;
float pz = 0.0f;

// ─── Compensador: habilitación y target ──────────────────────────────────────
bool  compensationEnabled = false;
float targetX = 0.0f;
float targetY = 0.0f;
float targetZ = 450.0f;

// ─── Compensador: límite ──────────────────────────────────────────
float maxCompensation   = 300.0f;

// ─── Compensador: temporización ──────────────────────────────────────────────
unsigned long lastCompensationTime = 0;
const int     compensationPeriodMs = 40;

// ─── Detección de estado estacionario ────────────────────────────────────────
const float accelThreshold = 1.5f;   // m/s²
const float gyroThreshold  = 0.05f;  // rad/s

// Requiere N frames consecutivos para confirmar que la base se detuvo.
int       stationaryCount         = 0;
const int stationaryFramesRequired = 20;

// ─── Peak-and-hold bidireccional ─────────────────────────────────────────────
// Lógica:
//   - Durante el movimiento se rastrea el pico con signo según la dirección.
//   - Al confirmar parada (instantStationary), el pico se SUMA al acumulado.
//   - La compensación total = acumulado + pico del movimiento activo.
//   - Esto permite compensar X+ y X- de forma acumulativa.
float peakPx          = 0.0f;  // pico del movimiento actual (con signo)
float heldCompX       = 0.0f;  // desplazamiento acumulado total (m)
bool  motionActive    = false;
float motionDirection = 0.0f;  // +1.0 o -1.0
const float motionStartMm = 3.0f; // umbral para detectar inicio de movimiento

float peakPy          = 0.0f;
float heldCompY       = 0.0f;
bool  motionActiveY   = false;
float motionDirectionY = 0.0f;

// ─── CAN ─────────────────────────────────────────────────────────────────────
ESP32TWAIIntf can_intf;
bool setupCan() {
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(
            (gpio_num_t)ESP32_TWAI_TX_PIN,
            (gpio_num_t)ESP32_TWAI_RX_PIN,
            TWAI_MODE_NORMAL
        );
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK)
        return false;
    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
        return false;
    }
    return true;
}

// ─── ODrive ───────────────────────────────────────────────────────────────────
ODriveCAN odrv0(wrap_can_intf(can_intf), ODRV0_NODE_ID);
ODriveCAN odrv1(wrap_can_intf(can_intf), ODRV1_NODE_ID);
ODriveCAN odrv2(wrap_can_intf(can_intf), ODRV2_NODE_ID);
ODriveCAN* odrives[] = {&odrv0, &odrv1, &odrv2};

struct ODriveUserData {
    Heartbeat_msg_t last_heartbeat;
    bool received_heartbeat = false;
    Get_Encoder_Estimates_msg_t last_feedback;
    bool received_feedback = false;
};
ODriveUserData odrv0_user_data;
ODriveUserData odrv1_user_data;
ODriveUserData odrv2_user_data;

// ─── Callbacks ODrive ─────────────────────────────────────────────────────────
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
    ODriveUserData* d = static_cast<ODriveUserData*>(user_data);
    d->last_heartbeat     = msg;
    d->received_heartbeat = true;
}
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
    ODriveUserData* d = static_cast<ODriveUserData*>(user_data);
    d->last_feedback    = msg;
    d->received_feedback = true;
}
void onCanMessage(const CanMsg& msg) {
    for (auto odrive : odrives)
        onReceive(msg, *odrive);
}

// ─── HOME ─────────────────────────────────────────────────────────────────────
Preferences prefs;
float home0 = 0, home1 = 0, home2 = 0;

void saveHome() {
    home0 = odrv0_user_data.last_feedback.Pos_Estimate;
    home1 = odrv1_user_data.last_feedback.Pos_Estimate;
    home2 = odrv2_user_data.last_feedback.Pos_Estimate;
    prefs.begin("delta-home", false);
    prefs.putFloat("home0", home0);
    prefs.putFloat("home1", home1);
    prefs.putFloat("home2", home2);
    prefs.end();
    Serial.println("HOME SAVED");
}
void loadHome() {
    prefs.begin("delta-home", true);
    home0 = prefs.getFloat("home0", 0);
    home1 = prefs.getFloat("home1", 0);
    home2 = prefs.getFloat("home2", 0);
    prefs.end();
    Serial.println("HOME LOADED");
}
void goHome() {
    Serial.println("GOING HOME");
    odrv0.setPosition(home0);
    odrv1.setPosition(home1);
    odrv2.setPosition(home2);
    delay(8000);
    last_theta1_deg = 0;
    last_theta2_deg = 0;
    last_theta3_deg = 0;
}

// ─── Utilidades ──────────────────────────────────────────────────────────────
float clamp(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}
float rad2deg(float rad) { return rad * 180.0f / PI; }
float degToTurns(float deg) { return (deg / 360.0f) * GEAR_RATIO; }
float normalizeAngleDeg(float angle) {
    while (angle >  180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}
float angularDistance(float a, float b) {
    return fabs(normalizeAngleDeg(a - b));
}

// ─── Reset completo del IMU ───────────────────────────────────────────────────
// Limpia integradores Y el acumulado de compensación.
void resetIMU() {
    px = 0; py = 0; pz = 0;
    vx = 0; vy = 0; vz = 0;
    ax_prev = 0; ay_prev = 0; az_prev = 0;
    vx_prev = 0; vy_prev = 0; vz_prev = 0;
    ax_f = 0; ay_f = 0; az_f = 0;
    peakPx        = 0;
    heldCompX     = 0;
    motionActive  = false;
    motionDirection = 0;
    stationaryCount = 0;
    peakPy           = 0;
    heldCompY        = 0;
    motionActiveY    = false;
    motionDirectionY = 0;
}

// ─── Cinemática: mover por ángulos ───────────────────────────────────────────
void moveRobotAngles(float deg0, float deg1, float deg2) {
    float target0 = home0 + degToTurns(deg0);
    float target1 = home1 + degToTurns(deg1);
    float target2 = home2 + degToTurns(deg2);
    target1 = clamp(target1,  0, 25);
    target2 = clamp(target2, -26, 0);
    odrv0.setPosition(target0);
    odrv1.setPosition(target1);
    odrv2.setPosition(target2);
    last_theta1_deg = deg0;
    last_theta2_deg = deg1;
    last_theta3_deg = deg2;
}

// ─── Cinemática Inversa ───────────────────────────────────────────────────────
void moveRobotXYZ(float x, float y, float z) {
    float r_mag = sqrt(x * x + y * y);
    float r     = (x >= 0) ? r_mag : -r_mag;

    float D = (r * r + (z - l1) * (z - l1) - l2 * l2 - l3 * l3) / (2.0f * l2 * l3);
    if (D > 1.0f || D < -1.0f) {
        Serial.println("UNREACHABLE");
        return;
    }

    float theta1_base = rad2deg(atan2(y, x));
    float theta1_a    = normalizeAngleDeg(theta1_base);
    float theta1_b    = normalizeAngleDeg(theta1_base + 180.0f);

    float theta3_down = atan2(-sqrt(1.0f - D * D), D);
    float theta2_down = atan2(z - l1, r) - atan2(l3 * sin(theta3_down), l2 + l3 * cos(theta3_down));
    float theta3_up   = atan2( sqrt(1.0f - D * D), D);
    float theta2_up   = atan2(z - l1, r) - atan2(l3 * sin(theta3_up),   l2 + l3 * cos(theta3_up));

    float theta2_down_deg = rad2deg(theta2_down);
    float theta3_down_deg = rad2deg(theta3_down);
    float theta2_up_deg   = rad2deg(theta2_up);
    float theta3_up_deg   = rad2deg(theta3_up);

    struct IKSolution { float t1, t2, t3; bool valid; float cost; };
    float W1 = 50.0f, W2 = 1.0f, W3 = 1.0f;

    auto configCost = [&](float t1, float t2, float t3) {
        return W1 * angularDistance(t1, last_theta1_deg)
             + W2 * angularDistance(t2, last_theta2_deg)
             + W3 * angularDistance(t3, last_theta3_deg);
    };
    auto validConfig = [&](float t1,float t2, float t3) {
        return (t1 >= -90 && t1 <= 90 && t2 >= -2 && t2 <= 182 && t3 >= -25 && t3 <= 172);
    };

    IKSolution sols[4] = {
    { theta1_a, theta2_down_deg, theta3_down_deg,
      validConfig(theta1_a, theta2_down_deg, theta3_down_deg),
      configCost(theta1_a, theta2_down_deg, theta3_down_deg) },
    { theta1_a, theta2_up_deg, theta3_up_deg,
      validConfig(theta1_a, theta2_up_deg, theta3_up_deg),
      configCost(theta1_a, theta2_up_deg, theta3_up_deg) },
    { theta1_b, theta2_down_deg, theta3_down_deg,
      validConfig(theta1_b, theta2_down_deg, theta3_down_deg),
      configCost(theta1_b, theta2_down_deg, theta3_down_deg) },
    { theta1_b, theta2_up_deg, theta3_up_deg,
      validConfig(theta1_b, theta2_up_deg, theta3_up_deg),
      configCost(theta1_b, theta2_up_deg, theta3_up_deg) }
    };
    float bestCost  = 999999.0f;
    int   bestIndex = -1;
    for (int i = 0; i < 4; i++) {
        if (sols[i].valid && sols[i].cost < bestCost) {
            bestCost  = sols[i].cost;
            bestIndex = i;
        }
    }
    if (bestIndex == -1) { Serial.println("NO VALID IK"); return; }

    moveRobotAngles(sols[bestIndex].t1, sols[bestIndex].t2, sols[bestIndex].t3);
}

// ─── Setup ────────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(2000);
    Serial.println("STARTING");

    odrv0.onFeedback(onFeedback, &odrv0_user_data);
    odrv0.onStatus(onHeartbeat,  &odrv0_user_data);
    odrv1.onFeedback(onFeedback, &odrv1_user_data);
    odrv1.onStatus(onHeartbeat,  &odrv1_user_data);
    odrv2.onFeedback(onFeedback, &odrv2_user_data);
    odrv2.onStatus(onHeartbeat,  &odrv2_user_data);

    if (!setupCan()) { Serial.println("CAN FAILED"); while (1); }

    while (
        odrv0_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL ||
        odrv1_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL ||
        odrv2_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL
    ) {
        odrv0.clearErrors(); odrv1.clearErrors(); odrv2.clearErrors();
        odrv0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
        odrv1.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
        odrv2.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
        for (int i = 0; i < 15; i++) { delay(10); pumpEvents(can_intf); }
    }

    if (!accelmag.begin()) { while (1); }
    if (!gyro.begin())     { while (1); }

    filter.begin(100);
    previousMicros = micros();
    loadHome();

    Serial.println("READY");
    Serial.println("COMMANDS: home | gohome | compon | compoff | resetimu | x y z");
}

// ─── Loop ─────────────────────────────────────────────────────────────────────
void loop() {

    pumpEvents(can_intf);

    // ── Comandos Serial ───────────────────────────────────────────────────────
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();

        if (input == "home") {
            saveHome();
        }
        else if (input == "gohome") {
            goHome();
        }
        else if (input == "compon") {
            compensationEnabled = true;
            resetIMU();
            Serial.println("COMPENSATION ENABLED");
        }
        else if (input == "compoff") {
            compensationEnabled = false;
            Serial.println("COMPENSATION DISABLED");
        }
        else if (input == "resetimu") {
            resetIMU();
            Serial.println("IMU RESET");
        }
        else {
            float x, y, z;
            if (sscanf(input.c_str(), "%f %f %f", &x, &y, &z) == 3) {
                targetX = x; targetY = y; targetZ = z;
                moveRobotXYZ(x, y, z);
            }
        }
    }

    // ── Lectura IMU ───────────────────────────────────────────────────────────
    sensors_event_t accelEvent, magEvent, gyroEvent;
    accelmag.getEvent(&accelEvent, &magEvent);
    gyro.getEvent(&gyroEvent);

    float ax = accelEvent.acceleration.x - offsetAx;
    float ay = accelEvent.acceleration.y - offsetAy;
    float az = accelEvent.acceleration.z;
    float gx = gyroEvent.gyro.x;
    float gy = gyroEvent.gyro.y;
    float gz = gyroEvent.gyro.z;
    float mx = magEvent.magnetic.x;
    float my = magEvent.magnetic.y;
    float mz = magEvent.magnetic.z;

    // ── Delta de tiempo ───────────────────────────────────────────────────────
    unsigned long currentMicros = micros();
    float dt = (currentMicros - previousMicros) * 1e-6f;
    previousMicros = currentMicros;

    // ── Orientación con Madgwick ──────────────────────────────────────────────
    filter.update(gx, gy, gz, ax, ay, az, mx, my, mz);
    float roll  = radians(filter.getRoll());
    float pitch = radians(filter.getPitch());

    // ── Compensación de gravedad ──────────────────────────────────────────────
    float gx_grav =  -9.75f * sin(pitch);
    float gy_grav =   9.75f * sin(roll) * cos(pitch);
    float gz_grav =   9.75f * cos(roll) * cos(pitch);

    float ax_imu = ax - gx_grav;
    float ay_imu = ay - gy_grav;
    float az_imu = az - gz_grav;

    // ── Corrección de ejes (IMU vs base frame del brazo) ─────────────────────
    //   IMU Y+ → Robot X+  |  IMU X+ → Robot Y+
    float ax_lin = ay_imu;
    float ay_lin = ax_imu;
    float az_lin = az_imu;

    // ── Low-pass filter ───────────────────────────────────────────────────────
    ax_f = alpha * ax_lin + (1.0f - alpha) * ax_f;
    ay_f = alpha * ay_lin + (1.0f - alpha) * ay_f;
    az_f = alpha * az_lin + (1.0f - alpha) * az_f;

    // ── Integración trapezoidal: velocidad ───────────────────────────────────
    vx += 0.5f * (ax_prev + ax_f) * dt;
    vy += 0.5f * (ay_prev + ay_f) * dt;
    vz += 0.5f * (az_prev + az_f) * dt;
    ax_prev = ax_f;
    ay_prev = ay_f;
    az_prev = az_f;

    // ── Detección de estado estacionario con histéresis temporal ──────────────
    bool instantStationary = (
        abs(ax_imu) < accelThreshold &&
        abs(ay_imu) < accelThreshold &&
        abs(az_imu) < accelThreshold &&
        abs(gx)     < gyroThreshold  &&
        abs(gy)     < gyroThreshold  &&
        abs(gz)     < gyroThreshold
    );

    stationaryCount = instantStationary ? stationaryCount + 1 : 0;
    bool confirmedStationary = (stationaryCount >= stationaryFramesRequired);

    // ── Stationary: siempre cero velocidad y posición ─────────────────────────
    if (confirmedStationary) {
        vx = 0; vy = 0; vz = 0;
        ax_prev = 0; ay_prev = 0; az_prev = 0;
        vx_prev = 0; vy_prev = 0; vz_prev = 0;
        ax_f = 0; ay_f = 0; az_f = 0;

        if (motionActive) {
            heldCompX  += peakPx;
            motionActive    = false;
            motionDirection = 0.0f;
            peakPx          = 0.0f;
            Serial.print("COMPX FROZEN: ");
            Serial.println(heldCompX*1000, 4);
        }
        if (motionActiveY) {
        heldCompY += peakPy;
        motionActiveY   = false;
        motionDirectionY = 0.0f;
        peakPy = 0.0f;
        Serial.print("COMPY FROZEN: ");
        Serial.println(heldCompY * 1000, 4);
        }
        px = 0; py = 0; pz = 0;
    }

    // ── Integración trapezoidal: posición ─────────────────────────────────────
    px += 0.5f * (vx_prev + vx) * dt;
    py += 0.5f * (vy_prev + vy) * dt;
    pz += 0.5f * (vz_prev + vz) * dt;
    vx_prev = vx;
    vy_prev = vy;
    vz_prev = vz;

    // ── Peak-and-hold bidireccional ───────────────────────────────────────────
    float pxMm = px * 1000.0f;

    // Detecta inicio de movimiento
    if (!motionActive && abs(pxMm) > motionStartMm) {
        motionActive    = true;
        motionDirection = (px > 0.0f) ? 1.0f : -1.0f;
        peakPx          = px;
    }

    // Rastrea pico con signo (sólo avanza en la dirección detectada)
    if (motionActive) {
        if (motionDirection > 0.0f && px > peakPx) peakPx = px;
        if (motionDirection < 0.0f && px < peakPx) peakPx = px;
    }

    float pyMm = py * 1000.0f;
    // Detecta inicio de movimiento en Y
    if (!motionActiveY && abs(pyMm) > motionStartMm) {
        motionActiveY = true;
        motionDirectionY =(py > 0.0f) ? 1.0f : -1.0f;
        peakPy = py;
    }

    // Rastrea pico en Y
    if (motionActiveY) {
        if (motionDirectionY > 0.0f && py > peakPy)peakPy = py;
        if (motionDirectionY < 0.0f && py < peakPy)peakPy = py;
    }
    // ── Compensador ───────────────────────────────────────────────────────────
    if (compensationEnabled) {
        if (millis() - lastCompensationTime >= compensationPeriodMs) {
            lastCompensationTime = millis();

            // Durante movimiento activo: acumulado + pico en curso
            // En reposo: solo el acumulado congelado
            float totalDispX = heldCompX + (motionActive ? peakPx : 0.0f);
            float imuX = totalDispX * 1000.0f; // convertir a mm
            float compX = -imuX;
            compX = clamp(compX, -maxCompensation, maxCompensation);
            float cmdX = targetX + compX;

            float totalDispY =heldCompY + (motionActiveY ? peakPy : 0.0f);
            float imuY = totalDispY * 1000.0f;
            float compY = -imuY; 
            compY = clamp(compY, -maxCompensation, maxCompensation);
            float cmdY = targetY + compY;

            moveRobotXYZ(cmdX, cmdY, 450);

            Serial.print("IMU(mm): ");
            Serial.print(imuX, 2);
            Serial.print(" ");
            Serial.print(imuY, 2);

            Serial.print("  COMPX(mm): ");
            Serial.print(compX, 2);

            Serial.print("  COMPY(mm): ");
            Serial.print(compY, 2);

            Serial.print("  CMD: ");
            Serial.print(cmdX, 2);
            Serial.print(" ");
            Serial.print(cmdY, 2);
            Serial.print(" ");
            Serial.println(targetZ, 2);
        }
    }

    delay(10);
}