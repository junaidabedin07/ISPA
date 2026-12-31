// ============================================================
// Pushpa the Spine Iron: Jhukega nahin saala (ESP8266 Edition)
// ESP-NOW Slave — Log 1.2 (matches ESP32 struct_message sender)
// ============================================================
#include <Servo.h>
#include <ESP8266WiFi.h>
#include <espnow.h>

// ------------------------- Config -----------------------------
#define CHANNEL 1
static const char *AP_SSID = "Slave_1";
static const char *AP_PASS = "Slave_1_Password";

// ------------------------- Pin Map -------------------------
const int SERVO1_PIN = D3;
const int SERVO2_PIN = D1;
const int up = D7;
const int ok = D6;
const int dn = D5;

// ------------------------- Globals ---------------------------
Servo serv1;
Servo serv2;

int angle = 90;    // calibrated "good posture" angle
int curr  = angle; // current tracked angle

// ------------------------- Shared struct with ESP32 sender -----
// MUST match the sender's layout exactly (same field order/types).
typedef struct struct_message {
  float kalAngles[4];   // 16 bytes
  int binary;           // 4 bytes - posture flag: 1 = good, 0 = bad
} struct_message;

struct_message incomingData;

// Deferred-processing flags for data received in the ESP-NOW callback.
// NEVER do blocking work (delay(), servo sweeps) inside the callback itself —
// it runs in a restricted system context and will trigger Soft WDT resets.
volatile bool newDataFlag = false;
volatile int lastBinary = 1; // mirrors incomingData.binary, safe to read in loop()

// ------------------------- Forward Declarations -----------------
void InitESPNow();
void configDeviceAP();
void OnDataRecv(uint8_t *mac_addr, uint8_t *data, uint8_t data_len);
void calibration();
void goodPosture();
void badPosture();
void detect(int data);

// ============================================================
//                          SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(up, INPUT_PULLUP);
  pinMode(ok, INPUT_PULLUP);
  pinMode(dn, INPUT_PULLUP);

  serv1.attach(SERVO1_PIN, 700, 2300);
  serv2.attach(SERVO2_PIN, 700, 2300);

  Serial.println("Pushpa The SpineIron Yeh Jhukega Nahin Log 1.2");

  calibration();
  Serial.println("Calibration Completed");

  // ---- ESP-NOW bring-up ----
  WiFi.mode(WIFI_AP);
  configDeviceAP();
  Serial.print("AP MAC: "); Serial.println(WiFi.softAPmacAddress());

  InitESPNow();
  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
  esp_now_register_recv_cb(OnDataRecv);
}

// ============================================================
//                          LOOP
// ============================================================
void loop() {
  // Process any data received via ESP-NOW here, NOT inside the callback.
  if (newDataFlag) {
    newDataFlag = false;

    // ---- CSV print for an app/PC-side tool parsing over the COM port ----
    // Format: kalAngle0,kalAngle1,kalAngle2,kalAngle3,binary\n
    Serial.print(incomingData.kalAngles[0], 2); Serial.print(",");
    Serial.print(incomingData.kalAngles[1], 2); Serial.print(",");
    Serial.print(incomingData.kalAngles[2], 2); Serial.print(",");
    Serial.print(incomingData.kalAngles[3], 2); Serial.print(",");
    Serial.println(incomingData.binary);

    detect(lastBinary);
  }
}

// ============================================================
//                      ESP-NOW SETUP HELPERS
// ============================================================
void InitESPNow() {
  WiFi.disconnect();
  if (esp_now_init() == 0) {
    Serial.println("ESPNow Init Success");
  } else {
    Serial.println("ESPNow Init Failed");
    ESP.restart();
  }
}

void configDeviceAP() {
  bool result = WiFi.softAP(AP_SSID, AP_PASS, CHANNEL, 0);
  if (!result) {
    Serial.println("AP Config failed.");
  } else {
    Serial.println("AP Config Success. Broadcasting with AP: " + String(AP_SSID));
    Serial.print("AP CHANNEL "); Serial.println(WiFi.channel());
  }
}

// ============================================================
//                      ESP-NOW RECEIVE CALLBACK
// ============================================================
// IMPORTANT: keep this callback fast and non-blocking.
// Do NOT call delay(), move servos, or do anything heavy here —
// just copy the incoming bytes into our struct and set a flag;
// loop() does the real work.
void OnDataRecv(uint8_t *mac_addr, uint8_t *data, uint8_t data_len) {
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x",
           mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]);

  // Guard against a mismatched/short packet before memcpy.
  if (data_len >= sizeof(struct_message)) {
    memcpy(&incomingData, data, sizeof(struct_message));
    lastBinary = incomingData.binary;
    newDataFlag = true;
  } else {
    Serial.print("Unexpected packet size: ");
    Serial.println(data_len);
  }
}

// ============================================================
//                        CALIBRATION
// ============================================================
void calibration() {
  angle = 90;
  serv1.write(90);
  serv2.write(90);

  // while (true) {
  //   if (digitalRead(ok) == LOW) break;
  //   bool upState = digitalRead(up);
  //   bool dnState = digitalRead(dn);
  //   if (upState == LOW && angle < 110) {
  //     angle++;
  //     serv1.write(angle);
  //     serv2.write(180 - angle);
  //     Serial.println("UP");
  //   } nju
  //   else if (dnState == LOW && angle > 30) {
  //     angle--;
  //     serv1.write(angle);
  //     serv2.write(180 - angle);
  //     Serial.println("Down");
  //   }
  //   delay(100);
  // }

  Serial.print("Calibrated angle: ");
  Serial.println(angle);
}

// ============================================================
//                      POSTURE ACTIONS
// ============================================================
void goodPosture() {
  for (; curr <= angle; curr++) {
    serv1.write(180 - curr);
    serv2.write(curr);
    delay(100);
  }
}

void badPosture() {
  for (; curr >= 60; curr--) {
    serv1.write(180 - curr);
    serv2.write(curr);
    delay(100);
  }
}

// ============================================================
//                      DETECTION LOGIC
// ============================================================
bool isBadPosture = false;  // tracks last known posture state

void detect(int data) {
  if (data == 1) {
    // Good posture signal
    if (isBadPosture) {
      //Serial.println("Good Posture");
      digitalWrite(LED_BUILTIN, LOW);
      goodPosture();
      isBadPosture = false;
      delay(1000);
    }
  }
  else if (data == 0) {
    // Bad posture signal
    if (!isBadPosture) {
      //Serial.println("Bad Posture");
      digitalWrite(LED_BUILTIN, HIGH);
      badPosture();
      isBadPosture = true;
      delay(1000);
    }
  }
}
