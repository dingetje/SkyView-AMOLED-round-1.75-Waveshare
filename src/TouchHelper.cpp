#include <Arduino.h>
#include <Wire.h>
// #include "TouchDrvCST92xx.h"
#include <driver/touch/TouchDrvCSTXXX.hpp>
#include "pin_config.h"
#include "TouchHelper.h"
#include "TFTHelper.h"
#include "NMEAHelper.h"
#include "View_Radar_TFT.h"
#include "View_Text_TFT.h"
#include "Platform_ESP32.h"
#include "SkyView.h"
#include "EEPROMHelper.h"
#include "WebHelper.h"
#include "BluetoothHelper.h"
#include <TimeLib.h>
#include "TrafficHelper.h"
#include <DebugLog.h>

// Create an instance of the CST9217 class

TouchDrvCST92xx touchSensor;

uint8_t touchAddress = 0x5A;
extern int TFT_view_mode;

int16_t endX = -1, endY = -1;
static int16_t startX = -1, startY = -1;
static uint32_t startTime = 0;
int16_t currentX[5], currentY[5];

// Task Handle
TaskHandle_t touchTaskHandle = NULL;

volatile bool IIC_Interrupt_Flag = false;
unsigned long lastTapTime = 0;
unsigned long debounceDelay = 100; // in milliseconds

bool isLabels = true;
bool show_compass = true;;
extern bool isLocked;

void Touch_2D_Unrotate(float &tX, float &tY) 
{
    float angleRad = D2R * ThisAircraft.Track;
    float trSin = sin(angleRad);
    float trCos = cos(angleRad);

    float tTemp = tX * trCos + tY * trSin;
    tY = -tX * trSin + tY * trCos;
    tX = tTemp;
}


void findTouchedTarget(int rawTouchX, int rawTouchY) 
{
  // ignore if not in radar view
  if (TFT_view_mode != VIEW_MODE_RADAR)
  {
    return;
  }
  int zoom = getCurrentZoom();
  int range = 3000;  // default
  // Convert touch to center-relative coordinates (pixels)
  float touchX = rawTouchX - (LCD_WIDTH / 2);
  float touchY = -(rawTouchY - (LCD_HEIGHT / 2));
  Serial.printf("Touch coordinates: (%f, %f)\n", touchX, touchY);

  // Rotate to NORTH_UP if needed
  if (settings->orientation == DIRECTION_TRACK_UP) 
  {
    Touch_2D_Unrotate(touchX, touchY);
    //Serial.printf("Unrotated touch coordinates: (%f, %f)\n", touchX, touchY);
  }

  // Get current range in meters
  if (settings->units == UNITS_METRIC || settings->units == UNITS_MIXED) 
  {
    switch (zoom) 
    {
      case ZOOM_LOWEST:  range = 9000; break;
      case ZOOM_LOW:     range = 6000; break;
      case ZOOM_HIGH:    range = 900;  break;
      case ZOOM_MEDIUM:
      default:           range = 3000; break;
    }
  }
  else 
  {
    switch (zoom) 
    {
      case ZOOM_LOWEST:  range = 9260; break;
      case ZOOM_LOW:     range = 4630; break;
      case ZOOM_HIGH:    range = 926;  break;
      case ZOOM_MEDIUM:
      default:           range = 1852; break;
    }
  }

  // Convert pixel distances to meters
  float radius = LCD_WIDTH / 2.0f - 2.0f;
  float scale = (float)range / radius;  // meters per pixel
  float touchXMeters = touchX * scale;
  float touchYMeters = touchY * scale;
  int touchHitRadius = range / 10; // 10% of the range as hit radius

  //Serial.printf("Touch in meters: (%f, %f)\n", touchXMeters, touchYMeters);

  for (int i = 0; i < MAX_TRACKING_OBJECTS; i++) {

    if (Container[i].ID == 0) continue;
    if ((now() - Container[i].timestamp) > TFT_EXPIRATION_TIME) continue;

    Serial.printf("Checking target ID: %06X\n", Container[i].ID);
    Serial.printf("Target coordinates: (%f, %f)\n", Container[i].RelativeEast, Container[i].RelativeNorth);

    float dx = Container[i].RelativeEast - touchXMeters;
    float dy = Container[i].RelativeNorth - touchYMeters;

    if ((dx * dx + dy * dy) < (touchHitRadius * touchHitRadius)) 
    {
      Serial.printf("Touched target ID: %06X at (%f, %f)\n", Container[i].ID, Container[i].RelativeEast, Container[i].RelativeNorth);
      // TODO: handle selection
      isLocked = true;
      setFocusOn(true, Container[i].ID);
      delay(100); // Debounce delay
      TFT_Mode(true); // Switch to text view
      break;
    }
  }
}


// ---- CST9217 touch read via SensorLib's getPoint() ----
// Official sequence: reset, attribute/command-mode read, then 0xD000 15-byte
// report read, ACK 0xAB write-back and decoding (5-byte point entries).
static uint8_t cst9217_read_point(int16_t *xs, int16_t *ys) {
    return touchSensor.getPoint(xs, ys, 1);
}

void touchWakeUp() 
{
    pinMode(SENSOR_RST, OUTPUT);
    digitalWrite(SENSOR_RST, LOW);
    delay(10);
    digitalWrite(SENSOR_RST, HIGH);
    delay(100);
}

void Touch_setup() 
{
  PRINTLN("Initializing touch sensor...");
  pinMode(SENSOR_RST, OUTPUT);
  digitalWrite(SENSOR_RST, LOW);
  delay(10);
  digitalWrite(SENSOR_RST, HIGH);
  delay(100);

  touchSensor.setPins(SENSOR_RST, SENSOR_IRQ);
  if (!touchSensor.begin(Wire, touchAddress, IIC_SDA, IIC_SCL)) {
    PRINTLN("[ERROR] CST9217 initialization failed!");
    return;
  }
  Serial.printf("[touch] SensorLib model=%s\n", touchSensor.getModelName());

  {
    const uint8_t scan_addrs[] = {0x18, 0x20, 0x34, 0x40, 0x51, 0x5A, 0x6B};
    for (uint8_t k = 0; k < sizeof(scan_addrs); k++) {
      Wire.beginTransmission(scan_addrs[k]);
      int ee = Wire.endTransmission(true);
      Serial.printf("[i2c] 0x%02X end=%d\n", scan_addrs[k], ee);
    }
  }

  // Configure the interrupt pin BEFORE attaching the ISR.
  pinMode(TP_INT, INPUT_PULLUP);
  attachInterrupt(TP_INT, []()
  { IIC_Interrupt_Flag = true; }, FALLING);

  PRINTLN("Touch sensor CST9217 ready");
  xTaskCreatePinnedToCore(touchTask, "Touch Task", 4096, NULL, 1, &touchTaskHandle, 1);
}

void tapHandler(int x, int y) 
{
  //It looks like the touch sensor is upside down so we need to flip the coordinates
  //x = LCDWIDTH - x;  
  //y = LCDHIEGHT - y;
  PRINTLN("Tap detected at coordinates: " + String(x) + ", " + String(y));
  bool hasFix = settings->protocol == PROTOCOL_NMEA  ? isValidGNSSFix() : false;
  if (LCD_WIDTH - x > 290 && LCD_WIDTH - x < 400 && LCD_HEIGHT - y > 360 && LCD_HEIGHT - y <  466
    && (TFT_view_mode == VIEW_MODE_TEXT || (TFT_view_mode == VIEW_MODE_RADAR && !hasFix))) 
  {
    PRINTLN("Going to SettingsPage ");
    settings_page_num = 1;
    settings_page();
  }
  else if (TFT_view_mode == VIEW_MODE_SETTINGS && settings_page_num == 1 && LCD_WIDTH - x > 340 && LCD_WIDTH - x < 410 && LCD_HEIGHT - y > 340 && LCD_HEIGHT - y < 415)
  {
    //Sleep device and wake up on button press wake up button is PIN 0
    LOG_INFO("Going to sleep from settings page...");
    // vTaskDelete(touchTaskHandle);
    // touchTaskHandle = NULL;
    shutdown("SLEEP");
    // ESP32_TFT_fini("SLEEP");
    // delay(1000);
    // ESP32_fini();
    // delay(1000);
  } 
  else if (LCD_WIDTH - x > 130 && LCD_WIDTH - x < 340 && LCD_HEIGHT - y > 390 && LCD_HEIGHT - y < 450
    && TFT_view_mode == VIEW_MODE_SETTINGS) 
  {
    //Back button - from BLE page return to settings page 1, otherwise go back to previous view
    PRINTLN("Going Back to previous page ");
    if (settings_page_num == 2)
    {
      settings_page_num = 1;
      settings_page();
    }
    else
    {
      TFT_Mode(true);
    }
  } 
  else if (LCD_WIDTH - x > 320 && LCD_WIDTH - x < 400 && LCD_HEIGHT - y > 110 && LCD_HEIGHT - y < 170
    && TFT_view_mode == VIEW_MODE_SETTINGS && settings_page_num == 1) 
  {
    //Traffic Filter +- 500m
    PRINTLN("Changing Traffic Filter +- 500m ");
    if (settings->filter  == TRAFFIC_FILTER_500M) 
    {
      settings->filter  = TRAFFIC_FILTER_OFF;
      settings_page();
    }
    else 
    {
      settings->filter  = TRAFFIC_FILTER_500M;
      settings_page();
    }
  } 
  else if (LCD_WIDTH - x > 320 && LCD_WIDTH - x < 400 && LCD_HEIGHT - y > 227 && LCD_HEIGHT - y < 290 && TFT_view_mode == VIEW_MODE_SETTINGS && settings_page_num == 1) 
  {
    //Radar Orientation North Up / Track Up
    PRINTLN("Changing Radar Orientation North Up / Track Up ");
    if (settings->orientation  == DIRECTION_NORTH_UP) 
    {
      settings->orientation  = DIRECTION_TRACK_UP;
      settings_page();
    }
    else
    {
      settings->orientation  = DIRECTION_NORTH_UP;
      settings_page();
    }
  } 
  else if (LCD_WIDTH - x > 320 && LCD_WIDTH - x < 400 && LCD_HEIGHT - y > 290 && LCD_HEIGHT - y < 350 && TFT_view_mode == VIEW_MODE_SETTINGS && settings_page_num == 1) 
  {
    //Enable Labels (Initials)
    PRINTLN("Toggle Labels ");
    if (!isLabels) 
    {
      isLabels = true;
      settings->show_labels = true;
      settings_page();
    }
    else
    {
      isLabels = false;
      settings->show_labels = false;
      settings_page();
    }
  } 
  else if (LCD_WIDTH - x > 320 && LCD_WIDTH - x < 400 && LCD_HEIGHT - y > 170 && LCD_HEIGHT - y < 230 && TFT_view_mode == VIEW_MODE_SETTINGS && settings_page_num == 1) 
  {
    //Show Compass Page
    PRINTLN("Changing Compass View ");
    if (!show_compass) 
    {
      show_compass = true;
      settings_page();
    }
    else 
    {
      show_compass = false;
      settings_page();
    }
  } 
  else if (LCD_WIDTH - x > 0 && LCD_WIDTH - x < 400 && LCD_HEIGHT - y > 70 && LCD_HEIGHT - y < 150 && TFT_view_mode == VIEW_MODE_TEXT) 
  {
    //Lock focus on current target
    if (!isLocked) 
    {
     isLocked = true;
     setFocusOn(true);
     PRINTLN("Locking focus on current target ");
    }
    else 
    {
      isLocked = false;
      setFocusOn(false);
      PRINTLN("Unlocking focus from current target ");
    }
    TFTTimeMarker = 0; // Force update of the display
  }
  else if (TFT_view_mode == VIEW_MODE_SETTINGS && settings_page_num == 2)
  {
    // BLE Manager page touch handlers

    // Disconnect button (x: 58-148, y: 72-120)
    if (LCD_WIDTH - x >= 58 && LCD_WIDTH - x <= 148 && LCD_HEIGHT - y >= 72 && LCD_HEIGHT - y <= 120)
    {
      if (ESP32_BT_ctl.status == BT_STATUS_CON)
      {
        PRINTLN("BLE Disconnect button pressed");
        ESP32_BT_ctl.command = BT_CMD_DISCONNECT;
        ble_manager_page();
      }
    }
    
    // Scan button (physical x: 164-334, y: 72-120)
    else if (LCD_WIDTH - x >= 164 && LCD_WIDTH - x <= 334 && LCD_HEIGHT - y >= 72 && LCD_HEIGHT - y <= 120)
    {
      PRINTLN("BLE Scan button pressed");
      start_ble_scan();
      ble_manager_page();
    }
    // Add button for each row (check this before row selection)
    else if (LCD_WIDTH - x >= 292 && LCD_WIDTH - x <= 334 && LCD_HEIGHT - y >= 158 && LCD_HEIGHT - y <= 334)
    {
      int device_index = (LCD_HEIGHT - y - 158) / 44;
      if (device_index >= 0 && device_index < ble_scan_results.size() && device_index < 4)
      {
        PRINTLN("Adding BLE device: " + ble_scan_results[device_index]);
        addAllowedBLEDevice(ble_scan_results[device_index]);
        ble_selected_device = -1;
        ble_device_added = true;
        ble_add_confirmation_time = millis();
        ble_manager_page(); // Refresh display
      }
    }
    // Device selection (max 4 shown)
    else if (LCD_WIDTH - x >= 42 && LCD_WIDTH - x <= 336 && LCD_HEIGHT - y >= 158 && LCD_HEIGHT - y <= 334)
    {
      int device_index = (LCD_HEIGHT - y - 158) / 44;
      if (device_index >= 0 && device_index < ble_scan_results.size() && device_index < 4)
      {
        PRINTLN("BLE Device selected: " + String(device_index));
        ble_selected_device = device_index;
        ble_manager_page(); // Update display
      }
    }
  }
  else if (TFT_view_mode == VIEW_MODE_RADAR) 
  {
    findTouchedTarget(LCD_WIDTH - x, LCD_HEIGHT - y);
  }
  else
  {
    PRINTLN("No Tap match found...");
  }
}

void touchTask(void *parameter) 
{   
  PRINTLN("Touch task started...");
  bool pressed = false;
  uint32_t lastRead = 0;
  while(true) 
  {     
    // Idle: wait for TP_INT (the CST9217 NACKs/sleeps after an ACKed report).
    // While a finger is down: poll every 30 ms to track motion/taps.
    uint32_t nowMs = millis();
    bool fromIrq = IIC_Interrupt_Flag;
    bool due = fromIrq || (pressed && (nowMs - lastRead >= 30));
    if (!due) { delay(10); continue; }
    IIC_Interrupt_Flag = false;
    lastRead = nowMs;
    uint8_t points = cst9217_read_point(currentX, currentY); // Read single touch point
    if (points == 0 && pressed) {
      delay(5);
      points = cst9217_read_point(currentX, currentY);  // debounce a single NACK as release
    }
    if (points == 0 && fromIrq) {
      // A fresh touch interrupt can arrive just before the controller is ready.
      for (int retry = 0; retry < 3 && points == 0; retry++) {
        delay(10);
        points = cst9217_read_point(currentX, currentY);
      }
    }
  
      if (points > 0) 
      {
        pressed = true;
        Serial.printf("[touch] x=%d y=%d\n", currentX[0], currentY[0]);
        // Record the starting touch position and time
        if (startX == -1 && startY == -1) 
        {
          startX = currentX[0];
          startY = currentY[0];
          startTime = millis();
        }
  
        // Continuously update the end position
        endX = currentX[0];
        endY = currentY[0];
      }
      else 
      {
        pressed = false;
        // If no more points are detected, process swipe
        if (startX != -1 && startY != -1) 
        {
          uint32_t duration = millis() - startTime;  
          int16_t deltaX = endX - startX;
          int16_t deltaY = endY - startY;
  
          // Swipe detection logic
          if (duration < 500) // Limit gesture duration
          { 
            if (abs(deltaX) > abs(deltaY)) // Horizontal swipe
            { 
              if (deltaX > 30) 
              {
                LOG_DEBUG("Swipe Left");
                if (TFT_view_mode == VIEW_MODE_SETTINGS)
                {
                  // Navigate to next settings page (only if BLE is the connection type)
                  if (settings_page_num < 2 && settings->connection == CON_BLUETOOTH_LE) {
                    settings_page_num++;
                    settings_page();
                  }
                }
                else
                {
                  TFT_Mode(true);
                }
              }
              else if (deltaX < -30) 
              {
                LOG_DEBUG("Swipe Right");
                if (TFT_view_mode == VIEW_MODE_SETTINGS)
                {
                  // Navigate to previous settings page
                  if (settings_page_num > 1) {
                    settings_page_num--;
                    settings_page();
                  }
                }
                else
                {
                  TFT_Mode(false);
                }
              }
            }
            else if (abs(deltaX) < abs(deltaY))    // Vertical swipe
            {
                if (deltaY > 50) 
                {
                  LOG_DEBUG("Swipe Up - Radar Zoom Out");
                  if (TFT_view_mode != VIEW_MODE_SETTINGS)
                  {
                    TFT_Up();
                  }
                }
                else if (deltaY < -50) 
                {
                  LOG_DEBUG("Swipe Down - Radar Zoom In");
                  if (TFT_view_mode != VIEW_MODE_SETTINGS)
                  {
                    TFT_Down();
                  }
                }
              }
              else if (abs(deltaX) < 50 && abs(deltaY) < 50) 
              {
                unsigned long currentTime = millis();
                if (currentTime - lastTapTime >= debounceDelay) 
                {
                  lastTapTime = currentTime;
                  // Serial.println("Tap");
                  delay(100); // Debounce delay
                  tapHandler(endX, endY); // Call tap handler with coordinates
                }
              }
            }
            else if (duration > 500 && duration < 2000 && abs(deltaX) < 50 && abs(deltaY) < 50) 
            {
              LOG_DEBUG("Touch Long Press");
            }
            // Reset variables for next swipe detection
            startX = startY = -1;
            startTime = 0;
            endX = endY = -1;
        }
      }      
  }
}
