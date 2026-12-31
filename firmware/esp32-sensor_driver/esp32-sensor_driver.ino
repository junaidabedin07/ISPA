#include <Wire.h>
#include <MPU6050_light.h>
#include <Kalman.h> // TKJ Electronics Kalman Filter library
#include <stdbool.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Preferences.h>

typedef struct struct_message {
  float kalAngles[4];      // 4 x 4 bytes
  int binary;              // 4 bytes
} struct_message;

struct_message data;

const char* mySSID = "I-SPA";
const char* myPassword = "teamrocket"; 

Preferences prefs;

// change to 'true if you want to force re-calibration
bool FORCE_RECALIBRATE = true;

// Global copy of slave
esp_now_peer_info_t slave;
#define CHANNEL 1
#define PRINTSCANRESULTS 0
#define DELETEBEFOREPAIR 0

bool goodPosture = true;
const int haptic = 25; 
int connectStatus = 0;

MPU6050 mpu1(Wire);
MPU6050 mpu2(Wire);

// Create 4 Kalman instances (2 per sensor for Roll and Pitch)
Kalman kalmanX1;
Kalman kalmanY1;
Kalman kalmanX2;
Kalman kalmanY2;

// Variables to store filtered angles
double kalAngleX1, kalAngleY1;
double kalAngleX2, kalAngleY2;

// Timing variables for precise dt calculation
unsigned long timer;

// Init ESP Now with fallback
void InitESPNow() {
  if (esp_now_init() == ESP_OK) {
    Serial.println("ESPNow Init Success");
  } else {
    Serial.println("ESPNow Init Failed");
    ESP.restart();
  }
}

// Scan for slaves in AP mode
void ScanForSlave() {
  int16_t scanResults = WiFi.scanNetworks(false, false, false, 300, CHANNEL);
  bool slaveFound = false;
  memset(&slave, 0, sizeof(slave));

  Serial.println("");
  if (scanResults == 0) {
    Serial.println("No WiFi devices in AP Mode found");
  } else {
    Serial.print("Found "); Serial.print(scanResults); Serial.println(" devices ");
    for (int i = 0; i < scanResults; ++i) {
      String SSID = WiFi.SSID(i);
      int32_t RSSI = WiFi.RSSI(i);
      String BSSIDstr = WiFi.BSSIDstr(i);

      if (PRINTSCANRESULTS) {
        Serial.print(i + 1); Serial.print(": "); Serial.print(SSID);
        Serial.print(" ("); Serial.print(RSSI); Serial.println(")");
      }
      delay(10);

      // Check if device SSID starts with `Slave`
      if (SSID.indexOf("Slave") == 0) {
        Serial.println("Found a Slave.");
        Serial.print(i + 1); Serial.print(": "); Serial.print(SSID);
        Serial.print(" ["); Serial.print(BSSIDstr); Serial.print("] (");
        Serial.print(RSSI); Serial.println(")");

        int mac[6];
        if (6 == sscanf(BSSIDstr.c_str(), "%x:%x:%x:%x:%x:%x", &mac[0], &mac[1], &mac[2], &mac[3], &mac[4], &mac[5])) {
          for (int ii = 0; ii < 6; ++ii) {
            slave.peer_addr[ii] = (uint8_t) mac[ii];
          }
        }

        slave.channel = CHANNEL;
        slave.encrypt = 0;
        slaveFound = true;
        break;
      }
    }
  }

  if (slaveFound) {
    Serial.println("Slave Found, processing...");
  } else {
    Serial.println("Slave Not Found on this scan.");
  }

  WiFi.scanDelete();
}

void deletePeer() {
  esp_err_t delStatus = esp_now_del_peer(slave.peer_addr);
  Serial.print("Slave Delete Status: ");
  if (delStatus == ESP_OK) {
    Serial.println("Success");
  } else if (delStatus == ESP_ERR_ESPNOW_NOT_INIT) {
    Serial.println("ESPNOW Not Init");
  } else if (delStatus == ESP_ERR_ESPNOW_ARG) {
    Serial.println("Invalid Argument");
  } else if (delStatus == ESP_ERR_ESPNOW_NOT_FOUND) {
    Serial.println("Peer not found.");
  } else {
    Serial.println("Unknown error");
  }
}

// Pair slave if not already paired
bool manageSlave() {
  if (slave.channel == CHANNEL) {
    if (DELETEBEFOREPAIR) {
      deletePeer();
    }

    Serial.print("Slave Status: ");
    bool exists = esp_now_is_peer_exist(slave.peer_addr);
    if (exists) {
      Serial.println("Already Paired");
      return true;
    } else {
      esp_err_t addStatus = esp_now_add_peer(&slave);
      if (addStatus == ESP_OK || addStatus == ESP_ERR_ESPNOW_EXIST) {
        Serial.println("Pair success");
        return true;
      } else {
        Serial.printf("Pair failed (err: %d)\n", addStatus);
        return false;
      }
    }
  } else {
    Serial.println("No Slave found to process");
    return false;
  }
}

// Send data over ESP-NOW
void sendData(float X1, float Y1, float X2, float Y2) {
  data.kalAngles[0] = X1;
  data.kalAngles[1] = Y1;
  data.kalAngles[2] = X2;
  data.kalAngles[3] = Y2;
  data.binary = goodPosture ? 1 : 0;

  Serial.print("Sending posture status: "); Serial.println(data.binary);
  esp_err_t result = esp_now_send(slave.peer_addr, (uint8_t *)&data, sizeof(data));
  Serial.print("Send Status: ");
  if (result == ESP_OK) {
    Serial.println("Success");
  } else {
    Serial.printf("Failed with code: %d\n", result);
  }
}

// Callback when data is transmitted
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x",
           slave.peer_addr[0], slave.peer_addr[1], slave.peer_addr[2],
           slave.peer_addr[3], slave.peer_addr[4], slave.peer_addr[5]);
  Serial.print("Last Packet Sent to: "); Serial.println(macStr);
  Serial.print("Last Packet Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
}
#else
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x",
           mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]);
  Serial.print("Last Packet Sent to: "); Serial.println(macStr);
  Serial.print("Last Packet Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
}
#endif

void setup() {
  pinMode(haptic, OUTPUT);
  Serial.begin(115200);
  delay(1000);

  Serial.println("\nInitializing I2C bus...");
  Wire.begin(21, 22);

  // Set explicit I2C addresses BEFORE calling begin()
  mpu1.setAddress(0x68);
  delay(100);
  mpu2.setAddress(0x69);

  // Initialize MPU1 (0x68)
  byte status1 = mpu1.begin();
  Serial.print("MPU1 (0x68) init status: ");
  Serial.println(status1);
  if (status1 != 0) {
    Serial.println("ERROR: Could not connect to MPU1 at 0x68!");
    while (1) delay(10);
  }

  delay(100);

  // Initialize MPU2 (0x69)
  byte status2 = mpu2.begin();
  Serial.print("MPU2 (0x69) init status: ");
  Serial.println(status2);
  if (status2 != 0) {
    Serial.println("ERROR: Could not connect to MPU2 at 0x69!");
    while (1) delay(10);
  }

  Serial.println("\nKeep both sensors completely flat and still...");
  delay(1000);

  // Open the "mpu_offsets" storage namespace
  prefs.begin("mpu_offsets", false);

  // Check if saved calibration data already exists
  bool isCalibrated = prefs.getBool("calibrated", false);

  if (!isCalibrated || FORCE_RECALIBRATE) {
    Serial.println("No saved calibration found. Calibrating sensors...");
    Serial.println("Keep both MPU6050 sensors FLAT and STILL!");
    delay(2000);

    // Run library calibration routines
    mpu1.calcOffsets();
    mpu2.calcOffsets();

    // Store MPU1 Offsets
    prefs.putFloat("m1_ax", mpu1.getAccXoffset());
    prefs.putFloat("m1_ay", mpu1.getAccYoffset());
    prefs.putFloat("m1_az", mpu1.getAccZoffset());
    prefs.putFloat("m1_gx", mpu1.getGyroXoffset());
    prefs.putFloat("m1_gy", mpu1.getGyroYoffset());
    prefs.putFloat("m1_gz", mpu1.getGyroZoffset());

    // Store MPU2 Offsets
    prefs.putFloat("m2_ax", mpu2.getAccXoffset());
    prefs.putFloat("m2_ay", mpu2.getAccYoffset());
    prefs.putFloat("m2_az", mpu2.getAccZoffset());
    prefs.putFloat("m2_gx", mpu2.getGyroXoffset());
    prefs.putFloat("m2_gy", mpu2.getGyroYoffset());
    prefs.putFloat("m2_gz", mpu2.getGyroZoffset());

    // Mark calibration as complete
    prefs.putBool("calibrated", true);
    Serial.println("Calibration finished and saved to flash!");

  } else {
    Serial.println("Loading stored offsets from flash memory...");

    // Retrieve MPU1 Offsets
    float m1_ax = prefs.getFloat("m1_ax", 0);
    float m1_ay = prefs.getFloat("m1_ay", 0);
    float m1_az = prefs.getFloat("m1_az", 0);
    float m1_gx = prefs.getFloat("m1_gx", 0);
    float m1_gy = prefs.getFloat("m1_gy", 0);
    float m1_gz = prefs.getFloat("m1_gz", 0);

    // Apply MPU1 Offsets
    mpu1.setAccOffsets(m1_ax, m1_ay, m1_az);
    mpu1.setGyroOffsets(m1_gx, m1_gy, m1_gz);

    // Retrieve MPU2 Offsets
    float m2_ax = prefs.getFloat("m2_ax", 0);
    float m2_ay = prefs.getFloat("m2_ay", 0);
    float m2_az = prefs.getFloat("m2_az", 0);
    float m2_gx = prefs.getFloat("m2_gx", 0);
    float m2_gy = prefs.getFloat("m2_gy", 0);
    float m2_gz = prefs.getFloat("m2_gz", 0);

    // Apply MPU2 Offsets
    mpu2.setAccOffsets(m2_ax, m2_ay, m2_az);
    mpu2.setGyroOffsets(m2_gx, m2_gy, m2_gz);

    Serial.println("Offsets loaded successfully!");
      }

  prefs.end(); // Close preferences

  // Read initial accelerometer angles
  mpu1.update();
  delay(100);
  mpu2.update();

  kalmanX1 = Kalman();
  kalmanY1 = Kalman();
  kalmanX2 = Kalman();
  kalmanY2 = Kalman();

  kalmanX1.setAngle(mpu1.getAccAngleX());
  kalmanY1.setAngle(mpu1.getAccAngleY());
  kalmanX2.setAngle(mpu2.getAccAngleX());
  kalmanY2.setAngle(mpu2.getAccAngleY());

  kalmanX1.setQangle(0.001); kalmanX1.setQbias(0.005); kalmanX1.setRmeasure(0.001);
  kalmanY1.setQangle(0.001); kalmanY1.setQbias(0.005); kalmanY1.setRmeasure(0.001);
  kalmanX2.setQangle(0.001); kalmanX2.setQbias(0.005); kalmanX2.setRmeasure(0.001);
  kalmanY2.setQangle(0.001); kalmanY2.setQbias(0.005); kalmanY2.setRmeasure(0.001);

  // ESP-NOW Setup
  WiFi.mode(WIFI_AP);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.println("\nESPNow/Basic/Master");
  Serial.print("STA MAC: "); Serial.println(WiFi.macAddress());
  Serial.print("STA CHANNEL: "); Serial.println(WiFi.channel());

  InitESPNow();
  esp_now_register_send_cb(OnDataSent);

  // Scan for peer up to 5 times
  connectStatus = 0;
  const int maxAttempts = 5;
  Serial.println("\nScanning for ESP-NOW slave (max 5 attempts)...");

  for (int attempt = 1; attempt <= maxAttempts; attempt++) {
    Serial.printf("\n--- Pairing Attempt %d of %d ---\n", attempt, maxAttempts);
    ScanForSlave();

    if (slave.channel == CHANNEL) {
      if (manageSlave()) {
        Serial.println("Slave paired successfully! Mode: Haptic + WiFi");
        connectStatus = 1;
        break;
      }
    }

    if (attempt < maxAttempts) {
      Serial.println("Waiting 2s before retry...");
      delay(2000);
    }
  }

  if (connectStatus == 0) {
    Serial.println("\n[!] ESP-NOW slave not found. Continuing in STANDALONE mode (haptic only).\n");
  }

  // Set reference timestamp right before loop() begins
  timer = micros();
}

void loop() {
  double dt = (double)(micros() - timer) / 1000000.0;
  timer = micros();

  analogWrite(haptic, 0);

  // Update sensor data
  mpu1.update();
  mpu2.update();

  // Filter angles
  kalAngleX1 = kalmanX1.getAngle(mpu1.getAccAngleX(), mpu1.getGyroX(), dt);
  kalAngleY1 = kalmanY1.getAngle(mpu1.getAccAngleY(), mpu1.getGyroY(), dt);
  kalAngleX2 = kalmanX2.getAngle(mpu2.getAccAngleX(), mpu2.getGyroX(), dt);
  kalAngleY2 = kalmanY2.getAngle(mpu2.getAccAngleY(), mpu2.getGyroY(), dt);

  // Dead zone near flat
  if (abs(kalAngleX1) < 3) kalAngleX1 = 0;
  if (abs(kalAngleY1) < 3) kalAngleY1 = 0;
  if (abs(kalAngleX2) < 3) kalAngleX2 = 0;
  if (abs(kalAngleY2) < 3) kalAngleY2 = 0;

  Serial.print(kalAngleX1); Serial.print(",");
  Serial.print(kalAngleY1); Serial.print(",");
  Serial.print(kalAngleX2); Serial.print(",");
  Serial.println(kalAngleY2);

  goodPosture = true;

  if (kalAngleY1 > 15 || kalAngleY1 < -15 ||
      kalAngleY2 > 15 || kalAngleY2 < -15 ||
      kalAngleX1 > 10 || kalAngleX1 < -10 ||
      kalAngleX2 > 10 || kalAngleX2 < -10) {
    goodPosture = false;
  }

  const char* posture = "POSTURE_Bad";
  float deltaPitch = kalAngleY1 - kalAngleY2;
  float deltaRoll  = kalAngleX1 - kalAngleX2;

  if (fabsf(kalAngleY2) < 14.0f && fabsf(kalAngleY1) < 14.0f) {
    posture = "POSTURE_NEUTRAL_GOOD";
  } else if (kalAngleY1 > 15.0f) {
    posture = "POSTURE_FORWARD_BODY_BEND";
  } else if (kalAngleX1 > 15.0f && fabsf(kalAngleX2) > 10.0f) {
    posture = "POSTURE_ASYMMETRIC_SLOUCH";
  } else if (kalAngleY2 < 35.0f && kalAngleY2 > 15.0f) {
    posture = "POSTURE_CHAIR_SLOUCHING";
  } else if (kalAngleY2 < 15.0f && kalAngleY1 > 20.0f && deltaPitch > 15.0f && fabsf(deltaRoll) < 8.0f) {
    posture = "POSTURE_FORWARD_HEAD_TEXT_NECK";
  } else if (kalAngleY2 < 20.0f && deltaPitch > 25.0f && fabsf(deltaRoll) < 8.0f) {
    posture = "POSTURE_KYPHOSIS_UPPER_HUNCH";
  } else if (kalAngleY2 < -15.0f && kalAngleY1 < -15.0f && fabsf(deltaPitch) < 15.0f) {
    posture = "POSTURE_RECLINED_LEANING_BACK";
  } else if (fabsf(kalAngleX2) > 10.0f || fabsf(kalAngleX1) > 10.0f) {
    posture = "POSTURE_LATERAL_LEAN_SCOLIOTIC";
  }

  // Trigger haptic if bad posture
  if (!goodPosture) {
    analogWrite(haptic, 255);
    delay(50);
  }

  Serial.print("Good Posture: ");
  Serial.println(goodPosture ? "TRUE" : "FALSE");

  // Send over ESP-NOW only if peer was paired
  if (connectStatus == 1) {
    sendData(kalAngleX1, kalAngleY1, kalAngleX2, kalAngleY2);
  }

  Serial.print("Posture: ");
  Serial.println(posture);
  Serial.println();

  delay(2000);
}