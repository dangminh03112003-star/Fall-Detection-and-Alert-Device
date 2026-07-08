#include <Wire.h>
#include <MPU6050.h>
#include <TinyGPSPlus.h>
#include <BluetoothSerial.h>
#include <math.h>

// Chân kết nối SIM module
#define SIM_TX_PIN              27
#define SIM_RX_PIN              26
#define MCU_SIM_BAUDRATE        115200

// Chân kết nối GPS module
#define GPS_TX_PIN              17
#define GPS_RX_PIN              16
#define MCU_GPS_BAUDRATE        115200

// Chân kết nối Buzzer
#define BUZZER_PIN              25

// Số điện thoại nhận cảnh báo
#define PHONE_NUMBER            "+84913029503"

// Cảm biến MPU6050
MPU6050 mpu;

// GPS
TinyGPSPlus gps;

// Cảnh báo té ngã
const float fallThreshold = 30.0; // Ngưỡng jerk để phát hiện té ngã
const int sampleInterval = 100;   // Khoảng thời gian lấy mẫu (ms)

// Biến tính toán jerk
float prevAccX = 0, prevAccY = 0, prevAccZ = 0;
unsigned long lastTime = 0;

// Serial cho GPS và SIM
#define gpsSerial               Serial1
#define simSerial               Serial2

// Nút nhấn
#define BUTTON_PIN 15
bool isButtonPressed = false;

// Bluetooth Serial
BluetoothSerial BTSerial;

void setup() {
    BTSerial.begin("ESP32_Fall_Detection");
    BTSerial.println("Bluetooth Serial initialized.");
    BTSerial.println("\nSystem initializing...");

    pinMode(BUTTON_PIN, INPUT_PULLDOWN);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    simSerial.begin(MCU_SIM_BAUDRATE, SERIAL_8N1, SIM_RX_PIN, SIM_TX_PIN);
    initSIM();

    gpsSerial.begin(MCU_GPS_BAUDRATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

    Wire.begin();
    mpu.initialize();
    if (mpu.testConnection()) {
        BTSerial.println("MPU6050 connected successfully.");
    } else {
        BTSerial.println("MPU6050 connection failed!");
        while (1);
    }
}

void loop() {
    static unsigned long buttonPressTime = 0;

    // Kiểm tra nút nhấn
    if (digitalRead(BUTTON_PIN) == HIGH && !isButtonPressed) {
        isButtonPressed = true;
        buttonPressTime = millis();
        BTSerial.println("Button pressed! Initiating emergency actions...");
        handleEmergencyCall(); // Gọi hàm xử lý khẩn cấp không có buzzer
    }

    if (isButtonPressed && (millis() - buttonPressTime > 1000) && digitalRead(BUTTON_PIN) == LOW) {
        isButtonPressed = false;
    }

    // Đọc dữ liệu MPU6050
    if (millis() - lastTime >= sampleInterval) {
        lastTime = millis();

        int16_t ax, ay, az;
        mpu.getAcceleration(&ax, &ay, &az);

        float accX = ax / 16384.0;
        float accY = ay / 16384.0;
        float accZ = az / 16384.0;

        float jerkX = (accX - prevAccX) / (sampleInterval / 1000.0);
        float jerkY = (accY - prevAccY) / (sampleInterval / 1000.0);
        float jerkZ = (accZ - prevAccZ) / (sampleInterval / 1000.0);

        prevAccX = accX;
        prevAccY = accY;
        prevAccZ = accZ;

        float jerkMagnitude = sqrt(jerkX * jerkX + jerkY * jerkY + jerkZ * jerkZ);
        BTSerial.print("Jerk Magnitude: ");
        BTSerial.println(jerkMagnitude);

        if (jerkMagnitude > fallThreshold) {
            BTSerial.println("Fall detected! Initiating emergency actions...");
            handleFallEvent(); // Gọi hàm xử lý té ngã có buzzer
            delay(30000);
        }
    }

    while (gpsSerial.available() > 0) {
        char c = gpsSerial.read();
        gps.encode(c);
    }
}

// Hàm xử lý khi phát hiện té ngã (có buzzer)
void handleFallEvent() {
    activateBuzzer();
    waitForGPSFix();
    makeCall();

    if (gps.location.isUpdated()) {
        String gpsMessage = createGPSMessage();
        sendSMS(gpsMessage);
        BTSerial.println("SMS with GPS location sent.");
    } else {
        sendSMS("Fall detected but GPS location not available.");
        BTSerial.println("SMS sent: Fall detected without GPS location.");
    }
    digitalWrite(BUZZER_PIN, LOW);
}

// Hàm xử lý khi nhấn nút (không có buzzer)
void handleEmergencyCall() {
    waitForGPSFix();
    makeCall();

    if (gps.location.isUpdated()) {
        String gpsMessage = createGPSMessage();
        sendSMS(gpsMessage);
        BTSerial.println("SMS with GPS location sent.");
    } else {
        sendSMS("Emergency button pressed but GPS location not available.");
        BTSerial.println("SMS sent: Emergency without GPS location.");
    }
}

void activateBuzzer() {
    for (int i = 0; i < 3; i++) {
        digitalWrite(BUZZER_PIN, HIGH);
        delay(200);
        digitalWrite(BUZZER_PIN, LOW);
        delay(200);
    }
}

void initSIM() {
    simSerial.println("AT");
    delay(100);
    simSerial.println("AT+CMGF=1");
    delay(100);
    BTSerial.println("SIM module initialized.");
}

void makeCall() {
    String callCmd = "ATD" + String(PHONE_NUMBER) + ";";
    simSerial.println(callCmd);
    BTSerial.println("Calling emergency contact...");
    delay(10000);
    simSerial.println("ATH");
    BTSerial.println("Call ended.");
}

String createGPSMessage() {
    String message = "Fall detected! Current location:\n";
    message += "Latitude: " + String(gps.location.lat(), 6) + "\n";
    message += "Longitude: " + String(gps.location.lng(), 6) + "\n";
    message += "Google Maps: https://www.google.com/maps?q=";
    message += String(gps.location.lat(), 6) + "," + String(gps.location.lng(), 6);
    return message;
}

void sendSMS(String message) {
    simSerial.println("AT+CMGS=\"" + String(PHONE_NUMBER) + "\"");
    delay(100);
    simSerial.print(message);
    simSerial.write(26);
    BTSerial.println("Sending SMS...");
    unsigned long timeout = millis();
    while (millis() - timeout < 10000) {
        if (simSerial.available()) {
            String response = simSerial.readString();
            if (response.indexOf("OK") != -1) {
                BTSerial.println("SMS sent successfully.");
                return;
            } else if (response.indexOf("ERROR") != -1) {
                BTSerial.println("Failed to send SMS.");
                return;
            }
        }
    }
    BTSerial.println("SMS send timeout.");
}

void waitForGPSFix() {
    BTSerial.println("Waiting for GPS fix...");
    unsigned long start = millis();
    while (!gps.location.isUpdated() && millis() - start < 30000) {
        while (gpsSerial.available() > 0) {
            char c = gpsSerial.read();
            gps.encode(c);
        }
        delay(100);
    }
    if (gps.location.isUpdated()) {
        BTSerial.println("GPS fix acquired.");
    } else {
        BTSerial.println("Failed to acquire GPS fix within timeout.");
    }
}
