// include_protokol - muat file protokol bersama dari folder Shared (otomatis resolve ../../Shared)
#if defined(__has_include)
  #if __has_include("../Shared/MissionProtocol.h")
    #include "../Shared/MissionProtocol.h"
  #elif __has_include("../../Shared/MissionProtocol.h")
    #include "../../Shared/MissionProtocol.h"
  #else
    #include "MissionProtocol.h"
  #endif
#else
  #include "../../Shared/MissionProtocol.h"
#endif

// pin_motor_l298n - pin driver 6WD L298N di Rover ESP32 #1 sesuai matriks zero-conflict
static constexpr uint8_t PIN_L298_ENA = 25;
static constexpr uint8_t PIN_L298_IN1 = 26;
static constexpr uint8_t PIN_L298_IN2 = 27;
static constexpr uint8_t PIN_L298_ENB = 32;
static constexpr uint8_t PIN_L298_IN3 = 33;
static constexpr uint8_t PIN_L298_IN4 = 14;

// kanal_ledc_motor - kanal LEDC untuk PWM 300 Hz 8-bit motor kiri dan kanan
static constexpr uint8_t CH_MOTOR_LEFT  = 0;
static constexpr uint8_t CH_MOTOR_RIGHT = 1;

// pin_servo_4ws_mastcam - 4 servo steering SG90 dan 2 servo pan/tilt Mastcam-Z
static constexpr uint8_t PIN_SERVO_FL   = 16;
static constexpr uint8_t PIN_SERVO_FR   = 17;
static constexpr uint8_t PIN_SERVO_RL   = 18;
static constexpr uint8_t PIN_SERVO_RR   = 19;
static constexpr uint8_t PIN_SERVO_PAN  = 21;
static constexpr uint8_t PIN_SERVO_TILT = 22;

// kanal_ledc_servo - kanal LEDC terpisah untuk 6 servo 50 Hz 14-bit
static constexpr uint8_t CH_SERVO_FL   = 2;
static constexpr uint8_t CH_SERVO_FR   = 3;
static constexpr uint8_t CH_SERVO_RL   = 4;
static constexpr uint8_t CH_SERVO_RR   = 5;
static constexpr uint8_t CH_SERVO_PAN  = 6;
static constexpr uint8_t CH_SERVO_TILT = 7;

// batas_sudut_mastcam - rentang gerak aman pan/tilt agar kabel kamera tidak tertarik
static constexpr float PAN_MIN_DEG  = -90.0f;
static constexpr float PAN_MAX_DEG  =  90.0f;
static constexpr float TILT_MIN_DEG = -30.0f;
static constexpr float TILT_MAX_DEG =  45.0f;

// array_pin_dan_trim - daftar servo 4WS dan offset trim mekanis untuk dicari saat bench test
static constexpr uint8_t STEER_PINS[4]  = {PIN_SERVO_FL, PIN_SERVO_FR, PIN_SERVO_RL, PIN_SERVO_RR};
static constexpr uint8_t STEER_CHS[4]   = {CH_SERVO_FL,  CH_SERVO_FR,  CH_SERVO_RL,  CH_SERVO_RR};
static const char       *STEER_NAMES[4] = {"FL(16)", "FR(17)", "RL(18)", "RR(19)"};
static float             g_servoTrim[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// atur_motor_sisi - gerakkan satu sisi 3 motor TT (-255 mundur .. +255 maju)
static void setSideMotor(uint8_t enPin, uint8_t enCh, uint8_t inA, uint8_t inB, int16_t speed) {
    if (speed > 255) {
        speed = 255;
    } else if (speed < -255) {
        speed = -255;
    }

    if (speed > 0) {
        digitalWrite(inA, HIGH);
        digitalWrite(inB, LOW);
        ledcCompatWrite(enPin, enCh, static_cast<uint32_t>(speed));
    } else if (speed < 0) {
        digitalWrite(inA, LOW);
        digitalWrite(inB, HIGH);
        ledcCompatWrite(enPin, enCh, static_cast<uint32_t>(-speed));
    } else {
        digitalWrite(inA, LOW);
        digitalWrite(inB, LOW);
        ledcCompatWrite(enPin, enCh, 0);
    }
}

// atur_kecepatan_6wd - atur kecepatan motor kiri dan kanan secara bersamaan
static void setMotorSpeeds(int16_t leftSpeed, int16_t rightSpeed) {
    setSideMotor(PIN_L298_ENA, CH_MOTOR_LEFT,  PIN_L298_IN1, PIN_L298_IN2, leftSpeed);
    setSideMotor(PIN_L298_ENB, CH_MOTOR_RIGHT, PIN_L298_IN3, PIN_L298_IN4, rightSpeed);
}

// atur_sudut_steer_satu - terapkan trim lalu clamp ketat di ±45° sebelum tulis ke servo SG90
static void setSteerAngle(uint8_t idx, float targetDeg) {
    if (idx >= 4) {
        return;
    }
    float cmdDeg = targetDeg + g_servoTrim[idx];
    if (cmdDeg < -ROVER_STEER_MAX_DEG) {
        cmdDeg = -ROVER_STEER_MAX_DEG;
    } else if (cmdDeg > ROVER_STEER_MAX_DEG) {
        cmdDeg = ROVER_STEER_MAX_DEG;
    }
    // petakan_sudut_sg90 - gunakan rentang penuh -90..+90 agar 0° tepat di tengah pulsa SG90
    ledcCompatServoWriteAngle(
        STEER_PINS[idx],
        STEER_CHS[idx],
        cmdDeg,
        -90.0f,
        90.0f,
        500,
        2400,
        ROVER_SERVO_PWM_RES_BITS
    );
}

// atur_semua_steer - setel keempat sudut steering 4WS sekaligus
static void setAllSteeringAngles(float fl, float fr, float rl, float rr) {
    setSteerAngle(0, fl);
    setSteerAngle(1, fr);
    setSteerAngle(2, rl);
    setSteerAngle(3, rr);
}

// atur_mastcam_pantilt - gerakkan servo Pan (-90..+90) dan Tilt (-30..+45) Mastcam-Z
static void setMastcamPanTilt(float panDeg, float tiltDeg) {
    if (panDeg < PAN_MIN_DEG) panDeg = PAN_MIN_DEG;
    if (panDeg > PAN_MAX_DEG) panDeg = PAN_MAX_DEG;
    if (tiltDeg < TILT_MIN_DEG) tiltDeg = TILT_MIN_DEG;
    if (tiltDeg > TILT_MAX_DEG) tiltDeg = TILT_MAX_DEG;

    ledcCompatServoWriteAngle(
        PIN_SERVO_PAN, CH_SERVO_PAN, panDeg, -90.0f, 90.0f, 500, 2400, ROVER_SERVO_PWM_RES_BITS
    );
    ledcCompatServoWriteAngle(
        PIN_SERVO_TILT, CH_SERVO_TILT, tiltDeg, -90.0f, 90.0f, 500, 2400, ROVER_SERVO_PWM_RES_BITS
    );
}

// stop_darurat - matikan seluruh motor dan luruskan semua servo ke posisi aman 0°
static void stopAllActuators() {
    setMotorSpeeds(0, 0);
    setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
    setMastcamPanTilt(0.0f, 0.0f);
}

// uji_motor_6wd - tes maju, mundur, putar kiri, dan putar kanan bertahap pada PWM 300 Hz
static void runMotor6wdTest() {
    Serial.println("\n--- [1] TEST 6WD L298N (300 Hz) ---");
    Serial.println("Angkat sasis rover di atas ganjalan agar roda bebas berputar!");
    setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
    delay(1000);

    const int16_t pwmSteps[] = {120, 180, 230};
    for (int i = 0; i < 3; ++i) {
        Serial.printf("  Maju PWM=%d...\n", pwmSteps[i]);
        setMotorSpeeds(pwmSteps[i], pwmSteps[i]);
        delay(1000);
    }
    setMotorSpeeds(0, 0);
    delay(600);

    Serial.println("  Mundur PWM=160...");
    setMotorSpeeds(-160, -160);
    delay(1200);
    setMotorSpeeds(0, 0);
    delay(600);

    Serial.println("  Putar Kiri di tempat (L=-160, R=+160)...");
    setMotorSpeeds(-160, 160);
    delay(1200);
    setMotorSpeeds(0, 0);
    delay(600);

    Serial.println("  Putar Kanan di tempat (L=+160, R=-160)...");
    setMotorSpeeds(160, -160);
    delay(1200);
    setMotorSpeeds(0, 0);
    Serial.println("Test 6WD selesai! Pastikan keenam roda berputar searah yang benar.");
}

// uji_sweep_4ws - uji transisi mode Straight, Ackermann kiri/kanan, dan Point-Turn (±42°)
static void run4wsSweepTest() {
    Serial.println("\n--- [2] SWEEP MODE 4WS (Clamp ±45°) ---");

    Serial.println("  Mode STRAIGHT (0°, 0°, 0°, 0°)");
    setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
    delay(1000);

    Serial.println("  Mode ACKERMANN Kanan (FL=+25°, FR=+30°, RL=-25°, RR=-30°)");
    setAllSteeringAngles(25.0f, 30.0f, -25.0f, -30.0f);
    delay(1500);

    Serial.println("  Mode ACKERMANN Kiri (FL=-30°, FR=-25°, RL=+30°, RR=+25°)");
    setAllSteeringAngles(-30.0f, -25.0f, 30.0f, 25.0f);
    delay(1500);

    Serial.printf("  Mode POINT-TURN (FL=+%.0f°, FR=-%.0f°, RL=-%.0f°, RR=+%.0f°)\n",
                  ROVER_POINT_TURN_DEG, ROVER_POINT_TURN_DEG,
                  ROVER_POINT_TURN_DEG, ROVER_POINT_TURN_DEG);
    setAllSteeringAngles(
        ROVER_POINT_TURN_DEG,
        -ROVER_POINT_TURN_DEG,
        -ROVER_POINT_TURN_DEG,
        ROVER_POINT_TURN_DEG
    );
    delay(1800);

    Serial.println("  Kembali ke STRAIGHT (0°)");
    setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
    delay(800);
}

// kalibrasi_trim_servo - geser trim FL/FR/RL/RR per ±1° lewat Serial untuk lurus mekanis
static void runServoTrimTool() {
    Serial.println("\n--- [3] KALIBRASI TRIM SERVO 4WS ---");
    Serial.println("Perintah: '1'-'4' pilih FL/FR/RL/RR | '+' tambah 1° | '-' kurang 1° | 'r' reset 0 | 'q' keluar");

    uint8_t active = 0;
    setAllSteeringAngles(0.0f, 0.0f, 0.0f, 0.0f);
    Serial.printf("Servo aktif: %s | trim=%.1f°\n", STEER_NAMES[active], g_servoTrim[active]);

    while (true) {
        if (Serial.available() > 0) {
            char c = static_cast<char>(Serial.read());
            if (c == 'q' || c == 'Q') {
                break;
            } else if (c >= '1' && c <= '4') {
                active = static_cast<uint8_t>(c - '1');
                Serial.printf("Servo aktif: %s | trim=%.1f°\n", STEER_NAMES[active], g_servoTrim[active]);
            } else if (c == '+') {
                g_servoTrim[active] += 1.0f;
                setSteerAngle(active, 0.0f);
                Serial.printf("%s trim -> %+.1f°\n", STEER_NAMES[active], g_servoTrim[active]);
            } else if (c == '-') {
                g_servoTrim[active] -= 1.0f;
                setSteerAngle(active, 0.0f);
                Serial.printf("%s trim -> %+.1f°\n", STEER_NAMES[active], g_servoTrim[active]);
            } else if (c == 'r' || c == 'R') {
                g_servoTrim[active] = 0.0f;
                setSteerAngle(active, 0.0f);
                Serial.printf("%s trim di-reset -> 0.0°\n", STEER_NAMES[active]);
            }
        }
        delay(20);
    }

    Serial.println("Salin baris berikut ke kode Anggota 1 (Rover_ESP32_1_Drive_Blynk.ino):");
    Serial.printf("const float SERVO_TRIM_DEG[4] = {%.1ff, %.1ff, %.1ff, %.1ff};\n",
                  g_servoTrim[0], g_servoTrim[1], g_servoTrim[2], g_servoTrim[3]);
}

// uji_sweep_mastcam - gerakkan Pan (-90..+90) dan Tilt (-30..+45) secara halus
static void runMastcamSweepTest() {
    Serial.println("\n--- [4] SWEEP MASTCAM-Z PAN/TILT ---");

    Serial.println("  Sweep Pan: 0° -> +90° -> -90° -> 0°");
    for (int deg = 0; deg <= 90; deg += 5) {
        setMastcamPanTilt(static_cast<float>(deg), 0.0f);
        delay(40);
    }
    for (int deg = 90; deg >= -90; deg -= 5) {
        setMastcamPanTilt(static_cast<float>(deg), 0.0f);
        delay(40);
    }
    for (int deg = -90; deg <= 0; deg += 5) {
        setMastcamPanTilt(static_cast<float>(deg), 0.0f);
        delay(40);
    }

    Serial.println("  Sweep Tilt: 0° -> +45° -> -30° -> 0°");
    for (int deg = 0; deg <= 45; deg += 5) {
        setMastcamPanTilt(0.0f, static_cast<float>(deg));
        delay(50);
    }
    for (int deg = 45; deg >= -30; deg -= 5) {
        setMastcamPanTilt(0.0f, static_cast<float>(deg));
        delay(50);
    }
    for (int deg = -30; deg <= 0; deg += 5) {
        setMastcamPanTilt(0.0f, static_cast<float>(deg));
        delay(50);
    }

    Serial.println("Sweep Mastcam-Z selesai!");
}

// tampilkan_menu - cetak daftar opsi bench test di Serial Monitor
static void printMenu() {
    Serial.println("\n==========================================");
    Serial.println("  BENCH TEST: ROVER 6WD, 4WS & MASTCAM-Z");
    Serial.println("  (Jalankan di Rover ESP32 #1)");
    Serial.println("==========================================");
    Serial.println("[1] Test 6WD L298N (300 Hz bertahap)");
    Serial.println("[2] Sweep Mode 4WS (Straight / Ackermann / Point-Turn ±42°)");
    Serial.println("[3] Cari Offset Trim Servo (SERVO_TRIM_DEG)");
    Serial.println("[4] Sweep Mastcam-Z Pan (-90..+90) & Tilt (-30..+45)");
    Serial.println("[0] Stop Darurat (Motor 0, Semua Servo 0°)");
    Serial.print("Pilih menu (0-4): ");
}

// setup_utama - inisialisasi pin arah L298N dan seluruh kanal PWM via helper ledcCompat
void setup() {
    Serial.begin(UART_INTER_ESP_BAUD);
    delay(300);

    pinMode(PIN_L298_IN1, OUTPUT);
    pinMode(PIN_L298_IN2, OUTPUT);
    pinMode(PIN_L298_IN3, OUTPUT);
    pinMode(PIN_L298_IN4, OUTPUT);

    // setup_pwm_motor - 300 Hz 8-bit untuk L298N ENA/ENB
    ledcCompatSetup(PIN_L298_ENA, CH_MOTOR_LEFT,  ROVER_MOTOR_PWM_FREQ_HZ, ROVER_MOTOR_PWM_RES_BITS);
    ledcCompatSetup(PIN_L298_ENB, CH_MOTOR_RIGHT, ROVER_MOTOR_PWM_FREQ_HZ, ROVER_MOTOR_PWM_RES_BITS);

    // setup_pwm_servo - 50 Hz 14-bit untuk 4WS dan Pan/Tilt Mastcam-Z
    for (int i = 0; i < 4; ++i) {
        ledcCompatSetup(STEER_PINS[i], STEER_CHS[i], ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    }
    ledcCompatSetup(PIN_SERVO_PAN,  CH_SERVO_PAN,  ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);
    ledcCompatSetup(PIN_SERVO_TILT, CH_SERVO_TILT, ROVER_SERVO_PWM_FREQ_HZ, ROVER_SERVO_PWM_RES_BITS);

    stopAllActuators();
    printMenu();
}

// loop_utama - baca perintah menu dari Serial Monitor dan eksekusi pengujian
void loop() {
    if (Serial.available() > 0) {
        char cmd = static_cast<char>(Serial.read());
        while (Serial.available() > 0) {
            Serial.read();
        }

        if (cmd == '1') {
            runMotor6wdTest();
            printMenu();
        } else if (cmd == '2') {
            run4wsSweepTest();
            printMenu();
        } else if (cmd == '3') {
            runServoTrimTool();
            printMenu();
        } else if (cmd == '4') {
            runMastcamSweepTest();
            printMenu();
        } else if (cmd == '0') {
            stopAllActuators();
            Serial.println("\n[STOP] Semua motor 0 dan seluruh servo lurus ke 0°.");
            printMenu();
        }
    }
    delay(20);
}
