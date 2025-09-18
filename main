#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include "Adafruit_Arcada.h"
#include <Adafruit_PWMServoDriver.h>

Adafruit_Arcada arcada;
Adafruit_MLX90640 mlx;
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

float frame[32 * 24];

#define MINTEMP 0
#define MAXTEMP 100

#define SERVO_FREQ 50
#define PAN_CHANNEL 0
#define TILT_CHANNEL 1

// Camera field of view
#define CAM_FOV_X 39.0   // Was 55.0
#define CAM_FOV_Y 33.0  // Was 35.0

// Servo pulse range (adjust if your servos use slightly different values)
#define SERVO_MIN_PULSE 150
#define SERVO_MAX_PULSE 600

// Trimming the center of the servos to match the camera
#define PAN_CENTER 60   // default 90.0, adjust left/right
#define TILT_CENTER 67  // default 90.0, adjust up/down

uint16_t displayPixelWidth, displayPixelHeight;

const uint16_t camColors[] = {0x480F,
0x400F,0x400F,0x400F,0x4010,0x3810,0x3810,0x3810,0x3810,0x3010,0x3010,
0x3010,0x2810,0x2810,0x2810,0x2810,0x2010,0x2010,0x2010,0x1810,0x1810,
0x1811,0x1811,0x1011,0x1011,0x1011,0x0811,0x0811,0x0811,0x0011,0x0011,
0x0011,0x0011,0x0011,0x0031,0x0031,0x0051,0x0072,0x0072,0x0092,0x00B2,
0x00B2,0x00D2,0x00F2,0x00F2,0x0112,0x0132,0x0152,0x0152,0x0172,0x0192,
0x0192,0x01B2,0x01D2,0x01F3,0x01F3,0x0213,0x0233,0x0253,0x0253,0x0273,
0x0293,0x02B3,0x02D3,0x02D3,0x02F3,0x0313,0x0333,0x0333,0x0353,0x0373,
0x0394,0x03B4,0x03D4,0x03D4,0x03F4,0x0414,0x0434,0x0454,0x0474,0x0474,
0x0494,0x04B4,0x04D4,0x04F4,0x0514,0x0534,0x0534,0x0554,0x0554,0x0574,
0x0574,0x0573,0x0573,0x0573,0x0572,0x0572,0x0572,0x0571,0x0591,0x0591,
0x0590,0x0590,0x058F,0x058F,0x058F,0x058E,0x05AE,0x05AE,0x05AD,0x05AD,
0x05AD,0x05AC,0x05AC,0x05AB,0x05CB,0x05CB,0x05CA,0x05CA,0x05CA,0x05C9,
0x05C9,0x05C8,0x05E8,0x05E8,0x05E7,0x05E7,0x05E6,0x05E6,0x05E6,0x05E5,
0x05E5,0x0604,0x0604,0x0604,0x0603,0x0603,0x0602,0x0602,0x0601,0x0621,
0x0621,0x0620,0x0620,0x0620,0x0620,0x0E20,0x0E20,0x0E40,0x1640,0x1640,
0x1E40,0x1E40,0x2640,0x2640,0x2E40,0x2E60,0x3660,0x3660,0x3E60,0x3E60,
0x3E60,0x4660,0x4660,0x4E60,0x4E80,0x5680,0x5680,0x5E80,0x5E80,0x6680,
0x6680,0x6E80,0x6EA0,0x76A0,0x76A0,0x7EA0,0x7EA0,0x86A0,0x86A0,0x8EA0,
0x8EC0,0x96C0,0x96C0,0x9EC0,0x9EC0,0xA6C0,0xAEC0,0xAEC0,0xB6E0,0xB6E0,
0xBEE0,0xBEE0,0xC6E0,0xC6E0,0xCEE0,0xCEE0,0xD6E0,0xD700,0xDF00,0xDEE0,
0xDEC0,0xDEA0,0xDE80,0xDE80,0xE660,0xE640,0xE620,0xE600,0xE5E0,0xE5C0,
0xE5A0,0xE580,0xE560,0xE540,0xE520,0xE500,0xE4E0,0xE4C0,0xE4A0,0xE480,
0xE460,0xEC40,0xEC20,0xEC00,0xEBE0,0xEBC0,0xEBA0,0xEB80,0xEB60,0xEB40,
0xEB20,0xEB00,0xEAE0,0xEAC0,0xEAA0,0xEA80,0xEA60,0xEA40,0xF220,0xF200,
0xF1E0,0xF1C0,0xF1A0,0xF180,0xF160,0xF140,0xF100,0xF0E0,0xF0C0,0xF0A0,
0xF080,0xF060,0xF040,0xF020,0xF800,};

// Map angle (in degrees) to PWM pulse (assume 180° = full range)
int angleToPulse(float angleDeg) {
  return SERVO_MIN_PULSE + (angleDeg / 180.0) * (SERVO_MAX_PULSE - SERVO_MIN_PULSE);
}

// Converts MLX90640 pixel index (0–31 or 0–23) to angle offset from center
float pixelToAngle(int pixelIndex, int maxIndex, float fov) {
  float center = maxIndex / 2.0;
  return ((pixelIndex - center) / center) * (fov / 2.0);
}

void setup() {
  Serial.begin(115200);

  if (!arcada.arcadaBegin()) {
    Serial.println("Arcada init failed!");
    while (1);
  }

  arcada.displayBegin();
  arcada.setBacklight(255);
  arcada.display->fillScreen(ARCADA_BLACK);
  displayPixelWidth = arcada.display->width() / 32;
  displayPixelHeight = arcada.display->width() / 32;

  Wire.begin();
  Wire.setClock(1000000);

  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    arcada.haltBox("MLX90640 not found!");
  }

  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX90640_4_HZ);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);
}

bool readThermalFrame() {
  for (int attempt = 0; attempt < 3; attempt++) {
    if (mlx.getFrame(frame) == 0) {
      return true;
    }
    delay(10);
  }
  Serial.println("Failed to read frame after retries");
  return false;
}

void loop() {
  if (!readThermalFrame()) return;

  // Find hottest and coldest pixel
  float maxTemp = frame[0];
  float minTemp = frame[0];
  int maxIndex = 0;

  for (int i = 0; i < 32 * 24; i++) {
    if (frame[i] > maxTemp) {
      maxTemp = frame[i];
      maxIndex = i;
    }
    if (frame[i] < minTemp) {
      minTemp = frame[i];
    }
  }

  // Enforce a minimum range of 20°C
  if (maxTemp - minTemp < 20.0) {
    float mid = (maxTemp + minTemp) / 2.0;
    minTemp = mid - 7.5;
    maxTemp = mid + 7.5;
  }

  int x = maxIndex % 32;
  int y = maxIndex / 32;

  // Flip X to match displayed image
  int flippedX = 31 - x;

  // Convert pixel to angle offset
  float panAngle = PAN_CENTER - pixelToAngle(flippedX, 32, CAM_FOV_X);
  float tiltAngle = TILT_CENTER + pixelToAngle(y, 24, CAM_FOV_Y);

  // Convert angle to PWM pulse
  int panPulse = angleToPulse(panAngle);
  int tiltPulse = angleToPulse(tiltAngle);

  pwm.setPWM(PAN_CHANNEL, 0, panPulse);
  pwm.setPWM(TILT_CHANNEL, 0, tiltPulse);

  // Draw flipped thermal image using dynamic temp range
  for (uint8_t h = 0; h < 24; h++) {
    for (uint8_t w = 0; w < 32; w++) {
      int flippedW = 31 - w;
      float t = frame[h * 32 + w];
      t = constrain(t, minTemp, maxTemp);
      uint8_t colorIndex = map(t, minTemp, maxTemp, 0, 255);
      arcada.display->fillRect(
        displayPixelWidth * flippedW,
        displayPixelHeight * h,
        displayPixelWidth,
        displayPixelHeight,
        camColors[colorIndex]
      );
    }
  }

  // Draw highlight around hottest pixel
  arcada.display->drawRect(
    displayPixelWidth * (31 - x),
    displayPixelHeight * y,
    displayPixelWidth,
    displayPixelHeight,
    ARCADA_WHITE
  );

  delay(100);
}
