#include <Arduino.h>
#include <MAX6675.h>			// https://github.com/adafruit/MAX6675-library
#include <TFT_eSPI.h>			// https://github.com/Bodmer/TFT_eSPI
#include <OneButton.h>			// https://github.com/mathertel/OneButton
#include <Adafruit_MAX31855.h> 	// https://github.com/adafruit/Adafruit-MAX31855-library
#include "luffy.c"



#define MAX6675_SO_PIN 14
#define MAX6675_CS_PIN 12
#define MAX6675_SCL_PIN 13

#define ENC_A_PIN 5
#define ENC_B_PIN 17
#define ENC_BTN_PIN 16

#define FAN_PIN 26
#define SWITCH_ON_OFF_PIN 35
#define BUZZER_PIN 4

#define CS_TFT_PIN 23
#define DC_TFT_PIN 22
#define RES_TFT_PIN 21
#define SDA_TFT_PIN 19
#define SCL_TFT_PIN 18

#define MOC3041_PIN  32
#define AC_CYCLE_MS 20
#define PWM_CYCLES 50

#define HEATER_ON digitalWrite(MOC3041_PIN, LOW)
#define HEATER_OFF digitalWrite(MOC3041_PIN, HIGH)

#define HEATER_TEMP_MIN 10
#define HEATER_TEMP_MAX 480

#define FAN_SPEED_MIN 10
#define FAN_SPEED_MAX 100

#define FAN_ON_TEMP 100
#define FAN_OFF_TEMP 70


enum ErrorCodes {
	NO_ERROR = 0,
	THERMOCOUPLE_ERROR,
	HEATER_ERROR, // for future use
	FAN_ERROR, // for future use
};

const char* ERROR_MESSAGES[] = {
  "No Error",
  "Thermocouple Error",
  "Heater Error",
  "Fan Error",
};


class Fan {
private:
	uint8_t _pin;
	uint8_t _pwmFanChannel;
	uint8_t _speedCurrent = 0; // 0-100%
	bool _isError;

public:
	Fan(uint8_t pin, uint8_t pwmFanChannel) : _pin(pin), _pwmFanChannel(pwmFanChannel) {
		if (ledcSetup(_pwmFanChannel, 1000, 8) == 0) {
			//Serial.println("ledcSetup failed for Fan!");
			_isError = true;
			return;
		}
		ledcAttachPin(_pin, _pwmFanChannel);
		ledcWrite(_pwmFanChannel, 0);
		_speedCurrent = 0;
		_isError = false;
	}

	/**
	 * @brief Turn on the fan with a percentage.
	 * @param percent 0-100%
	 */
	void on(uint8_t percent = 100) {
		if (percent > 100) percent = 100;
		if (_speedCurrent == percent) return;

		uint8_t speed = (uint8_t)((map(percent, 10, 100, 40, 100) / 100.0) * 255);
		ledcWrite(_pwmFanChannel, speed);
		_speedCurrent = percent;
	}

	void off() {
		if (_speedCurrent == 0) return;
		ledcWrite(_pwmFanChannel, 0);
		_speedCurrent = 0;
	}

	uint8_t getCurrentSpeed() {
		return _speedCurrent;
	}

	bool isOn() {
		return _speedCurrent > 0;
	}

	bool isError() {
		return _isError;
	}

	~Fan() {
		ledcWrite(_pwmFanChannel, 0);
		ledcDetachPin(_pin);
	}
};

enum MenuMode {
	CHANGE_TEMP = 0,
	CHANGE_FAN_SPEED,
	SETTING, // for future use
};


//MAX6675 thermocouple(MAX6675_SCL_PIN, MAX6675_CS_PIN, MAX6675_SO_PIN);
Adafruit_MAX31855 thermocouple(MAX6675_SCL_PIN, MAX6675_CS_PIN, MAX6675_SO_PIN);
Fan fan(FAN_PIN, 0);

TFT_eSPI tft(TFT_WIDTH, TFT_HEIGHT); // Invoke custom library
TFT_eSprite img = TFT_eSprite(&tft);

OneButton buttonEnc(ENC_BTN_PIN, true, true);

volatile uint8_t fanSpeedTarget = 80; // 0-100%
volatile uint16_t temperatureTarget = 350; // °C
volatile float temperatureCurrent = 25; // °C

volatile bool isOn = false; // On/Off state of the machine
volatile ErrorCodes errorFlag = NO_ERROR;
volatile MenuMode menuMode = CHANGE_TEMP;

volatile uint32_t heaterDutyCycleCurrent = 0;


// ====== PID params ======
float Kp = 2, Ki = 1.5, Kd = 0.5;  // cần tune lại
float error_accu = 0;
float lastTemperatureCurrent = 0;
float iThresh = 5;
float Ts = 0.2; // giây (250 ms)

void computePID() {
	if (!isOn) {
		heaterDutyCycleCurrent = 0;
		error_accu = 0;
		lastTemperatureCurrent = temperatureCurrent;
		return;	
	}

	float error = temperatureTarget - temperatureCurrent;
	float derivative = -(temperatureCurrent - lastTemperatureCurrent) / Ts;

	// Anti-windup
	if (abs(error) < iThresh) {
		error_accu += error * Ts;
	}

	float PID_drive = (Kp * error) + (Ki * error_accu) + (Kd * derivative);
	//Serial.printf("T: %.1f, E: %.1f, EC: %.1f, D: %.1f => PID: %f\n", temperatureCurrent, error, error_accu, derivative, PID_drive);
	if (PID_drive > PWM_CYCLES) PID_drive = PWM_CYCLES;
	if (PID_drive < 0) PID_drive = 0;

	heaterDutyCycleCurrent = (int)PID_drive;
	lastTemperatureCurrent = temperatureCurrent;

	
}

// ====== Task Heater Control ======
void taskHeaterControl(void* pvParameters) {
	uint32_t acc = 0;
	while (true) {
		if (errorFlag != NO_ERROR) {
			HEATER_OFF;
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}

		// phân phối đều duty
		acc += heaterDutyCycleCurrent;
		if (acc >= PWM_CYCLES) {
			acc -= PWM_CYCLES;
			HEATER_ON;
			////Serial.println("Heater ON");
		}
		else {
			HEATER_OFF;
			////Serial.println("Heater OFF");
		}

		vTaskDelay(pdMS_TO_TICKS(AC_CYCLE_MS));  // delay theo chu kỳ AC (20ms @50Hz)
	}
}


// ====== Task Thermocouple ======
void taskRefreshThermocouple(void* pvParameters) {
	bool firstError = false;
	float temp;
	while (true) {
		temp = thermocouple.readCelsius();

		// Bỏ qua lỗi đầu tiên
		if(isnan(temp)) {
			if (firstError) {
				temperatureCurrent = temp;
			}
			else {
				firstError = true;
				vTaskDelay(pdMS_TO_TICKS(500));
				continue;
			}
		}
		else {
			firstError = false;
			temperatureCurrent = temp;
		}

		if (isnan(temperatureCurrent)) {
			//Serial.println("Thermocouple error!");
			errorFlag = THERMOCOUPLE_ERROR;
			heaterDutyCycleCurrent = 0;
			temperatureCurrent = 0;
			HEATER_OFF;
		}
		else {
			errorFlag = NO_ERROR;
			computePID();
		}
		vTaskDelay(pdMS_TO_TICKS((uint32_t)(Ts * 1000)));
	}
}



void beepBuzzer(void* p) {
	uint16_t duration = (p == NULL) ? 100 : *((uint16_t*)p);
	digitalWrite(BUZZER_PIN, HIGH);
	vTaskDelay(pdMS_TO_TICKS(duration));
	digitalWrite(BUZZER_PIN, LOW);
	delete (uint16_t*)p;
	vTaskDelete(NULL);
}

void beepBuzzer(uint16_t duration = 100) {
	digitalWrite(BUZZER_PIN, HIGH);
	vTaskDelay(pdMS_TO_TICKS(duration));
	digitalWrite(BUZZER_PIN, LOW);
}

void beepAsync(uint16_t duration = 100) {
	uint16_t* p = new uint16_t(duration);
	xTaskCreatePinnedToCore(beepBuzzer, "Beep", 1024, p, 1, NULL, xPortGetCoreID() == 0 ? 1 : 0);
}


// ====== Task Encoder ======
void taskEncoder(void* pvParameters) {
	uint8_t lastEncA = digitalRead(ENC_A_PIN);

	while (true) {
		uint8_t encA = digitalRead(ENC_A_PIN);
		uint8_t encB = digitalRead(ENC_B_PIN);

		if (encA != lastEncA) {
			int8_t changeValue = 5;
			if (encB == encA) changeValue = -changeValue;
			if (menuMode == CHANGE_TEMP) {
				temperatureTarget = constrain(temperatureTarget + changeValue, HEATER_TEMP_MIN, HEATER_TEMP_MAX);
			}
			else if (menuMode == CHANGE_FAN_SPEED) {
				fanSpeedTarget = constrain(fanSpeedTarget + changeValue, FAN_SPEED_MIN, FAN_SPEED_MAX);
			}
			else {
				// TODO
			}
			beepAsync(10);
		}

		lastEncA = encA;
		buttonEnc.tick();
		vTaskDelay(pdMS_TO_TICKS(2));
	}
}

// ====== Task Fan Control ======
void taskFanControl(void* pvParameters) {
	while (true) {
		if (isOn) {
			if (fanSpeedTarget < FAN_SPEED_MIN) fanSpeedTarget = FAN_SPEED_MIN;
			else if (fanSpeedTarget > FAN_SPEED_MAX) fanSpeedTarget = FAN_SPEED_MAX;
			if (fan.getCurrentSpeed() != fanSpeedTarget) {
				fan.on(fanSpeedTarget);
				//Serial.printf("Fan speed set to %d%%\n", fanSpeedTarget);
			}
		}
		else {
			if (temperatureCurrent >= FAN_ON_TEMP) {
				fan.on(100);
				uint8_t count = 0;

				// Turn on fan less than 5s
				while (!isOn && count < 50) {
					vTaskDelay(pdMS_TO_TICKS(100));
					count++;
				}
			}
			else if (temperatureCurrent <= FAN_OFF_TEMP) {
				fan.off();
			}
		}
		vTaskDelay(pdMS_TO_TICKS(100));
	}
}

void handleButtonEncoderPress() {
	//Serial.println("Button Encoder Pressed detected");
	if (menuMode == CHANGE_TEMP) {
		menuMode = CHANGE_FAN_SPEED;
		//Serial.println("Switched to Change Fan Speed mode");
	}
	else if (menuMode == CHANGE_FAN_SPEED) {
		menuMode = CHANGE_TEMP;
		//Serial.println("Switched to Change Temperature mode");
	}
	else {
		// TODO
	}
	beepAsync(50);
}

void handleButtonEncoderLongPress() {
	//Serial.println("Button Encoder Long Press detected");
	beepAsync();
	// TODO
}

void handleButtonEncoderDuplicatePress() {
	//Serial.println("Button Encoder Duplicate Press detected");
	beepAsync();
	// TODO
}

// ====== Task Display ======
const uint8_t PROGMEM imageFanBits[] = {
  0x07,0x80,0x00,0x0f,0x80,0x00,0x1f,0x8c,0x00,0x3f,0x3e,
  0x00,0x3f,0x3f,0x00,0x1f,0x7f,0x80,0x1d,0xdf,0x80,0x07,
  0xff,0x80,0xe3,0xe3,0x80,0xff,0xe0,0x00,0xfd,0xdc,0x00,
  0xff,0x7e,0x00,0x7e,0x7e,0x00,0x3e,0x7e,0x00,0x18,0xfc,
  0x00,0x00,0xf8,0x00,0x00,0x70,0x00 };

const uint8_t PROGMEM imageTemperatureBits[] = {
  0x1c,0x00,0x22,0x02,0x2b,0x05,0x2a,0x02,0x2b,0x38,0x2a,
  0x60,0x2b,0x40,0x2a,0x40,0x2a,0x60,0x49,0x38,0x9c,0x80,
  0xae,0x80,0xbe,0x80,0x9c,0x80,0x41,0x00,0x3e,0x00 };

void taskDisplay(void* pvParameters) {
	while (true) {
		// Background
		img.fillSprite(TFT_BACKGROUND_COLOR);

		if (errorFlag) {
			if (errorFlag == THERMOCOUPLE_ERROR) {
				img.setTextColor(TFT_RED);
				img.setTextSize(2);
				img.setFreeFont();
				img.drawString("THERMOCOUPLE", 9, 6);
				img.drawString("ERROR", 51, 26);

				uint8_t e = thermocouple.readError();
				img.setTextColor(0xFFFF);
				img.setTextSize(1);
				if (e & MAX31855_FAULT_OPEN) {
					img.drawString("Thermocouple is open,", 21, 52);
					img.drawString("no connections", 39, 64);
				}
				else if (e & MAX31855_FAULT_SHORT_GND) {
					img.drawString("Thermocouple is", 33, 52);
					img.drawString("short-circuited to GND", 15, 64);
				}
				else if (e & MAX31855_FAULT_SHORT_VCC){
					img.drawString("Thermocouple is", 33, 52);
					img.drawString("short-circuited to VCC", 15, 64);
				}
				else if (e & MAX31855_FAULT_SHORT_VCC) {
					img.setTextSize(2);
					img.drawString("FAULT ALL", 27, 59);
				}
				else {
					img.setTextSize(2);
					img.drawString("UNKNOWN FAULT", 3, 59);
				}

			}
			else if(errorFlag == FAN_ERROR){
				img.setTextColor(0xF800);
				img.setTextSize(2);
				img.setFreeFont();
				img.drawString("FAN ERROR", 27, 17);
			}

			img.pushSprite(0, 0);
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}


		// Draw temperature current
		img.setTextColor(0xF800);
		img.setTextSize(2);
		img.setFreeFont(&FreeSansBold12pt7b);

		int32_t temperatureCurrentInt = (int32_t)(temperatureCurrent);
		if (temperatureCurrentInt < 100) {
			img.drawString(String(temperatureCurrentInt), 46, 23);
		}
		else {
			img.drawString(String(temperatureCurrentInt), 30, 23);
		}

		// Draw °C
		img.fillEllipse(114, 32, 3, 3, 0xF800);
		img.drawString("c", 114, 23);

		//Draw selected mode
		if (menuMode == CHANGE_TEMP) {
			img.fillRoundRect(1, 1, 53, 21, 4, 0x4208);
		}
		else if (menuMode == CHANGE_FAN_SPEED) {
			img.fillRoundRect(60, 1, 56, 21, 4, 0x4208);
		}

		//Draw temperature target
		img.setTextColor(0xFE00);
		img.setTextSize(1);
		img.setFreeFont(&FreeSansBold9pt7b);
		img.drawString(String(temperatureTarget), 21, 4);
		img.drawBitmap(3, 4, imageTemperatureBits, 16, 16, 0xFE00); //icon

		// Draw fan speed
		img.setTextColor(0x8E09);
		img.drawString(String(fanSpeedTarget), 83, 4);
		img.drawBitmap(63, 3, imageFanBits, 17, 17, 0x8E09); //icon

		// Draw status
		img.setTextColor(0x55E);
		if (isOn) {
			img.drawString("ON", 125, 4);
		}
		else {
			img.drawString("OFF", 121, 4);
		}

		//Draw heater duty cycle
		img.drawRoundRect(10, 62, 140, 16, 5, 0xFFFF);
		img.drawRoundRect(9, 61, 142, 18, 7, 0xFFFF);
		if (heaterDutyCycleCurrent > 0) {
			img.fillRoundRect(11, 63, uint8_t(11 + (heaterDutyCycleCurrent * 128 / PWM_CYCLES)), 14, 3, 0xE8EC);
		}

		img.setTextColor(0xFFFF);
		img.setTextSize(1);
		img.setFreeFont();
		img.drawString("Duty: " + String(heaterDutyCycleCurrent) + "%", 54, 66);

		img.pushSprite(0, 0);

		vTaskDelay(pdMS_TO_TICKS(100));
	}
}

void checkSwitchOnWhenStart() {
	if (digitalRead(SWITCH_ON_OFF_PIN) == LOW) {
		img.fillSprite(TFT_BACKGROUND_COLOR);
		img.setTextColor(TFT_RED);
		img.setTextSize(2);
		img.drawString("Please turn", 15, 9);
		img.drawString("off the", 39, 32);
		img.drawString("switch", 45, 55);
		img.pushSprite(0, 0);
		while (digitalRead(SWITCH_ON_OFF_PIN) == LOW) {
			beepBuzzer(100);
			vTaskDelay(pdMS_TO_TICKS(1000));
		}
	}
}

void checkFanInitError() {
	if (fan.isError()) {
		img.fillSprite(TFT_BACKGROUND_COLOR);
		img.setTextColor(TFT_RED);

		img.setTextSize(1);
		img.setFreeFont(&FreeSans9pt7b);
		img.drawString("Fan init error!", 26, 10);
		img.drawString("Please check", 27, 37);
		img.drawString("the fan class", 30, 54);
		img.pushSprite(0, 0);
		while (true) {
			beepBuzzer(100);
			vTaskDelay(pdMS_TO_TICKS(1000));
		}
	}
}

void setup() {
	//Serial.begin(115200);

	pinMode(MOC3041_PIN, OUTPUT);
	HEATER_OFF;

	pinMode(ENC_A_PIN, INPUT_PULLUP);
	pinMode(ENC_B_PIN, INPUT_PULLUP);
	pinMode(ENC_BTN_PIN, INPUT_PULLUP);

	pinMode(SWITCH_ON_OFF_PIN, INPUT);
	pinMode(BUZZER_PIN, OUTPUT);
	digitalWrite(BUZZER_PIN, LOW);

	tft.init();
	tft.setRotation(1);
	tft.setSwapBytes(true);

	tft.pushImage(0, 0, 160, 80, luffy);
	beepAsync();
	delay(1000);

	img.createSprite(tft.width(), tft.height());
	img.setSwapBytes(true);


	checkFanInitError();
	checkSwitchOnWhenStart();



	buttonEnc.attachClick(handleButtonEncoderPress);
	buttonEnc.attachLongPressStart(handleButtonEncoderLongPress);
	buttonEnc.attachDoubleClick(handleButtonEncoderDuplicatePress);

	xTaskCreatePinnedToCore(taskHeaterControl, "Heater Control", 4096, NULL, 2, NULL, 1);
	xTaskCreatePinnedToCore(taskEncoder, "Encoder Read", 2048, NULL, 1, NULL, 0);
	xTaskCreatePinnedToCore(taskRefreshThermocouple, "Thermocouple Read", 2048, NULL, 3, NULL, 0);
	xTaskCreatePinnedToCore(taskFanControl, "Fan Control", 2048, NULL, 2, NULL, 1);
	xTaskCreatePinnedToCore(taskDisplay, "Display", 8196, NULL, 1, NULL, 1);

}

void loop() {
	if (digitalRead(SWITCH_ON_OFF_PIN) == LOW) {
		if (!isOn) {
			isOn = true;
			beepAsync();
			//Serial.println("Machine turned ON");
		}
	}
	else {
		if (isOn) {
			isOn = false;
			beepAsync();
			//Serial.println("Machine turned OFF");
		}
	}

	vTaskDelay(pdMS_TO_TICKS(100));
}
