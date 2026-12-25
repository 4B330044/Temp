#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MLX90614.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// --- OLED 螢幕設定 ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define SCREEN_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// --- MLX90614 感測器設定 ---
Adafruit_MLX90614 mlx = Adafruit_MLX90614();

// --- 藍牙 BLE 設定 ---
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLECharacteristic *pTxCharacteristic;
bool deviceConnected = false;

// --- 自動觸發與校準參數 ---
const float BODY_OFFSET = 4.5;               // 額溫補償係數 (+4.5°C)
const float TRIGGER_THRESHOLD = 30.8;        // 靠近額頭觸發門檻 (原始溫度 >= 30.8°C)
const float REARM_THRESHOLD = 30.2;          // 移開額頭解除冷卻門檻 (原始溫度 < 30.2°C)
const unsigned long LOCK_DURATION_MS = 8000; // 測量完成後鎖定顯示 8 秒

// --- 狀態機變數 ---
bool isBodyMode = true;
bool isMeasuring = false;
bool hasLockedResult = false;
bool waitingForMoveAway = false; // 防連發：等待移開額頭才允許下一次自動觸發
float lockedTemp = 0.0;
float ambientTemp = 0.0;
unsigned long lockStartTime = 0;
int proximityStableCount = 0;

// 計算校準溫度
float getCalibratedTemp(float rawTemp) {
  if (!isBodyMode) return rawTemp;
  if (rawTemp >= TRIGGER_THRESHOLD) return rawTemp + BODY_OFFSET;
  return rawTemp;
}

// 繪製藍牙圖示
void drawBluetoothIcon(int x, int y, uint16_t color) {
  display.drawLine(x + 3, y, x + 3, y + 9, color);
  display.drawLine(x + 3, y, x + 6, y + 2, color);
  display.drawLine(x + 6, y + 2, x + 1, y + 6, color);
  display.drawLine(x + 3, y + 9, x + 6, y + 7, color);
  display.drawLine(x + 6, y + 7, x + 1, y + 3, color);
}

// 開機動畫
void playBootAnimation() {
  display.clearDisplay();
  display.drawRoundRect(4, 8, 120, 48, 6, SSD1306_WHITE);
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(22, 18);
  display.print("SMART IR THERMO");
  display.setCursor(34, 30);
  display.print("AUTO TRIGGER");

  for (int w = 0; w <= 96; w += 12) {
    display.drawRect(15, 43, 98, 6, SSD1306_WHITE);
    display.fillRect(16, 44, w, 4, SSD1306_WHITE);
    display.display();
    delay(35);
  }
}

// 核心量測程序：12 點去極值平均採樣 + 鎖定結果
void triggerMeasurement() {
  isMeasuring = true;
  float readings[12];

  for (int i = 0; i < 12; i++) {
    float raw = mlx.readObjectTempC();
    readings[i] = getCalibratedTemp(raw);

    // 繪製量測進度與動態準心
    display.clearDisplay();
    display.drawRoundRect(2, 2, 124, 60, 5, SSD1306_WHITE);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(26, 12);
    display.print("MEASURING...");

    int radius = (i % 4) * 3 + 3;
    display.drawCircle(64, 33, radius, SSD1306_WHITE);
    display.fillCircle(64, 33, 2, SSD1306_WHITE);

    display.drawRect(14, 48, 100, 7, SSD1306_WHITE);
    display.fillRect(16, 50, (i + 1) * 8, 3, SSD1306_WHITE);
    display.display();
    delay(65);
  }

  // 排序並去除最高與最低各 2 筆極端值，取中間 8 筆平均值
  for (int i = 0; i < 11; i++) {
    for (int j = i + 1; j < 12; j++) {
      if (readings[j] < readings[i]) {
        float tmp = readings[i];
        readings[i] = readings[j];
        readings[j] = tmp;
      }
    }
  }
  float sum = 0.0;
  for (int i = 2; i < 10; i++) {
    sum += readings[i];
  }

  lockedTemp = sum / 8.0;
  hasLockedResult = true;
  waitingForMoveAway = true; // 鎖定後啟動防連發保護
  lockStartTime = millis();
  isMeasuring = false;
  proximityStableCount = 0;

  // 透過藍牙推播鎖定結果給手機網頁 App
  if (deviceConnected) {
    String modeStr = isBodyMode ? "BODY" : "OBJ";
    String payload = "LOCKED," + String(ambientTemp, 1) + "," + String(lockedTemp, 1) + "," + modeStr + "\n";
    pTxCharacteristic->setValue(payload.c_str());
    pTxCharacteristic->notify();
  }
}

class MyServerCallbacks: public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) { deviceConnected = true; }
  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    pServer->getAdvertising()->start();
  }
};

class MyCallbacks: public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) {
    String rxValue = pCharacteristic->getValue().c_str();
    rxValue.trim();
    if (rxValue == "TRIG") {
      hasLockedResult = false;
      triggerMeasurement();
    } else if (rxValue == "BODY") {
      isBodyMode = true;
      hasLockedResult = false;
      waitingForMoveAway = false;
    } else if (rxValue == "OBJ") {
      isBodyMode = false;
      hasLockedResult = false;
      waitingForMoveAway = false;
    }
  }
};

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    while (true) { delay(100); }
  }
  playBootAnimation();

  if (!mlx.begin()) {
    display.clearDisplay();
    display.setCursor(15, 28);
    display.print("SENSOR ERROR!");
    display.display();
    while (true) { delay(100); }
  }

  BLEDevice::init("ESP32_Thermometer");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(
                        CHARACTERISTIC_UUID_TX,
                        BLECharacteristic::PROPERTY_NOTIFY
                      );
  pTxCharacteristic->addDescriptor(new BLE2902());

  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
                                           CHARACTERISTIC_UUID_RX,
                                           BLECharacteristic::PROPERTY_WRITE
                                         );
  pRxCharacteristic->setCallbacks(new MyCallbacks());

  pService->start();
  pServer->getAdvertising()->start();
}

void loop() {
  if (isMeasuring) return;

  ambientTemp = mlx.readAmbientTempC();
  float rawTemp = mlx.readObjectTempC();
  float liveTemp = getCalibratedTemp(rawTemp);

  // 1. 檢查是否已移開額頭（解除防連發保護）
  if (waitingForMoveAway && rawTemp < REARM_THRESHOLD) {
    waitingForMoveAway = false;
  }

  // 2. 處理鎖定顯示倒數：8 秒後若已移開額頭，自動解鎖回到待機
  if (hasLockedResult) {
    if ((millis() - lockStartTime > LOCK_DURATION_MS) && !waitingForMoveAway) {
      hasLockedResult = false;
    }
  } else if (isBodyMode && !waitingForMoveAway) {
    // 3. 自動靠近觸發：偵測到靠近額頭 (rawTemp >= 30.8°C) 穩定維持約 0.5 秒自動測量
    if (rawTemp >= TRIGGER_THRESHOLD) {
      proximityStableCount++;
      if (proximityStableCount >= 3) {
        triggerMeasurement();
        return;
      }
    } else {
      proximityStableCount = 0;
    }
  }

  float displayTemp = hasLockedResult ? lockedTemp : liveTemp;

  // 傳送即時狀態至手機網頁
  if (deviceConnected && !hasLockedResult) {
    String modeStr = isBodyMode ? "BODY" : "OBJ";
    String payload = "LIVE," + String(ambientTemp, 1) + "," + String(displayTemp, 1) + "," + modeStr + "\n";
    pTxCharacteristic->setValue(payload.c_str());
    pTxCharacteristic->notify();
  }

  // ==========================================
  // 繪製商業級額溫槍 OLED 儀表板 (128x64)
  // ==========================================
  display.clearDisplay();

  // 頂部反白狀態列
  display.fillRect(0, 0, 128, 12, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(3, 2);
  display.print(isBodyMode ? "BODY" : "OBJ ");

  if (deviceConnected) {
    drawBluetoothIcon(34, 1, SSD1306_BLACK);
  }

  display.setCursor(62, 2);
  display.print("Amb:");
  display.print(ambientTemp, 1);
  display.drawCircle(114, 3, 1, SSD1306_BLACK);
  display.setCursor(118, 2);
  display.print("C");

  // 中央圓角主螢幕框
  bool isFever = (isBodyMode && hasLockedResult && displayTemp >= 37.5);
  if (isFever) {
    display.fillRoundRect(0, 14, 128, 36, 4, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
  } else {
    display.drawRoundRect(0, 14, 128, 36, 4, SSD1306_WHITE);
    display.setTextColor(SSD1306_WHITE);
  }

  // 左上角狀態提示文字
  display.setTextSize(1);
  display.setCursor(6, 17);
  if (isFever) {
    display.print("! FEVER !");
  } else if (hasLockedResult) {
    int secLeft = max(1, (int)((LOCK_DURATION_MS - (millis() - lockStartTime)) / 1000));
    display.print("HOLD ");
    display.print(secLeft);
    display.print("s");
  } else if (waitingForMoveAway) {
    display.print("MOVE AWAY");
  } else {
    display.print(proximityStableCount > 0 ? "HOLD STILL..." : "AIM 5-6cm");
  }

  // 主溫度數值
  display.setTextSize(3);
  display.setCursor(22, 26);
  display.print(displayTemp, 1);

  uint16_t fgColor = isFever ? SSD1306_BLACK : SSD1306_WHITE;
  display.drawCircle(100, 28, 2, fgColor);
  display.setTextSize(2);
  display.setCursor(106, 26);
  display.print("C");

  // 底部動態體溫區間刻度條
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  if (isBodyMode) {
    display.setCursor(0, 55);
    display.print("35");
    display.setCursor(115, 55);
    display.print("40");

    display.drawRect(18, 55, 92, 7, SSD1306_WHITE);
    display.drawFastVLine(64, 53, 11, SSD1306_WHITE);

    float clamped = constrain(displayTemp, 35.0, 40.0);
    int barWidth = map((int)(clamped * 10), 350, 400, 2, 88);
    display.fillRect(20, 57, barWidth, 3, SSD1306_WHITE);
  } else {
    display.setCursor(16, 55);
    display.print("SURFACE TEMP MODE");
  }

  display.display();
  delay(150);
}