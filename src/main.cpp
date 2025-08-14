#include <Arduino.h>
#include <MAX6675.h>	// https://github.com/adafruit/MAX6675-library
#include <TFT_eSPI.h>	// https://github.com/Bodmer/TFT_eSPI
#include <OneButton.h>	// https://github.com/mathertel/OneButton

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
#define PWM_CYCLES 100

#define HEATER_ON digitalWrite(MOC3041_PIN, LOW)
#define HEATER_OFF digitalWrite(MOC3041_PIN, HIGH)

#define HEATER_TEMP_MIN 50
#define HEATER_TEMP_MAX 400

#define FAN_SPEED_MIN 30
#define FAN_SPEED_MAX 100

#define FAN_ON_TEMP 50
#define FAN_OFF_TEMP 45

#define TFT_BACKGROUND_COLOR 0x229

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
		if(ledcSetup(_pwmFanChannel, 1000, 8) == 0){
			Serial.println("ledcSetup failed for Fan!");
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

		uint8_t speed = (uint8_t)((percent / 100.0) * 255);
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


MAX6675 thermocouple(MAX6675_SCL_PIN, MAX6675_CS_PIN, MAX6675_SO_PIN);
Fan fan(FAN_PIN, 0);

TFT_eSPI tft;
TFT_eSprite img = TFT_eSprite(&tft);

OneButton buttonEnc(ENC_BTN_PIN, true, true);

volatile uint8_t fanSpeedTarget = FAN_SPEED_MIN; // 0-100%
volatile uint16_t temperatureTarget = 40; // °C
volatile float temperatureCurrent = 25; // °C

volatile bool isOn = false; // On/Off state of the machine
volatile ErrorCodes errorFlag = NO_ERROR;
volatile MenuMode menuMode = CHANGE_TEMP;

volatile uint32_t heaterDutyCycleCurrent = 0;




// ====== Hàm PID ======
float Kp = 10, Ki = 0.5, Kd = 2;
float error_accu = 0;
float lastTemperatureCurrent = 0;
float iThresh = 5;

void computePID() {
	float error = temperatureTarget - temperatureCurrent;
	float velocity = lastTemperatureCurrent - temperatureCurrent;

	if (abs(error) < iThresh) {
		error_accu += error;
	}
	else {
		error_accu = 0;
	}

	float PID_drive =
		error * Kp +
		error_accu * Ki +
		velocity * Kd;

	if (PID_drive > PWM_CYCLES) PID_drive = PWM_CYCLES;
	if (PID_drive < 0) PID_drive = 0;

	heaterDutyCycleCurrent = (int)PID_drive;
	lastTemperatureCurrent = temperatureCurrent;
}

// ====== Task Heater Control ======
void taskHeaterControl(void* pvParameters) {
	uint32_t heaterCtr = 0;
	while (true) {
		if (errorFlag != NO_ERROR) {
			HEATER_OFF;
			vTaskDelay(1000);
			continue;
		}
		if (heaterCtr < heaterDutyCycleCurrent) {
			HEATER_ON;
		}
		else {
			HEATER_OFF;
		}
		heaterCtr++;
		if (heaterCtr >= PWM_CYCLES) heaterCtr = 0;

		vTaskDelay(AC_CYCLE_MS);
	}
}

// ====== Task Thermocouple ======
void taskRefreshThermocouple(void* pvParameters) {
	while (true) {
		temperatureCurrent = thermocouple.readCelsius();
		if (temperatureCurrent < 10) {
			Serial.println("Thermocouple error!");
			errorFlag = THERMOCOUPLE_ERROR; // Đặt cờ lỗi
			heaterDutyCycleCurrent = 0; // Tắt heater
			HEATER_OFF;
		}
		else {
			errorFlag = NO_ERROR; // Xóa cờ lỗi
			computePID();
			Serial.printf("Temp: %.2f °C | Set: %.2f °C | Duty: %d/%d\n",
				temperatureCurrent, temperatureTarget, heaterDutyCycleCurrent, PWM_CYCLES);
		}
		vTaskDelay(500);
	}
}

void beepBuzzer() {
	digitalWrite(BUZZER_PIN, HIGH);
	vTaskDelay(100);
	digitalWrite(BUZZER_PIN, LOW);
}

// ====== Task Encoder ======
void taskEncoder(void* pvParameters) {
	uint8_t lastEncA = HIGH;
	while (true) {
		uint8_t encA = digitalRead(ENC_A_PIN);
		if (encA != lastEncA) {
			uint8_t encB = digitalRead(ENC_B_PIN);
			int8_t valueChange;

			if (encB != encA) {
				valueChange = 5;
			}
			else {
				valueChange = -5;
			}

			if (menuMode == CHANGE_TEMP) {
				temperatureTarget += valueChange;
				if (temperatureTarget < HEATER_TEMP_MIN) temperatureTarget = HEATER_TEMP_MIN;
				else if (temperatureTarget > HEATER_TEMP_MAX) temperatureTarget = HEATER_TEMP_MAX;
			}
			else if (menuMode == CHANGE_FAN_SPEED) {
				fanSpeedTarget += valueChange;
				if (fanSpeedTarget < FAN_SPEED_MIN) fanSpeedTarget = FAN_SPEED_MIN;
				else if (fanSpeedTarget > FAN_SPEED_MAX) fanSpeedTarget = FAN_SPEED_MAX;
			}
			beepBuzzer();
		}
		lastEncA = encA;
		buttonEnc.tick();
		vTaskDelay(15);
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
				Serial.printf("Fan speed set to %d%%\n", fanSpeedTarget);
			}
		}
		else {
			if (temperatureCurrent >= FAN_ON_TEMP) {
				fan.on(100);
				uint8_t count = 0;

				// Turn on fan less than 5s
				while(!isOn && count < 50) {
					vTaskDelay(100);
					count++;
				}
			}
			else if (temperatureCurrent <= FAN_OFF_TEMP) {
				fan.off();
			}
		}
		vTaskDelay(100);
	}
}

void handleButtonEncoderPress() {
	Serial.println("Button Encoder Pressed detected");
	if (menuMode == CHANGE_TEMP) {
		menuMode = CHANGE_FAN_SPEED;
		Serial.println("Switched to Change Fan Speed mode");
	}
	else if (menuMode == CHANGE_FAN_SPEED) {
		menuMode = CHANGE_TEMP;
		Serial.println("Switched to Change Temperature mode");
	}
	else {
		// TODO
	}
	beepBuzzer();
}

void handleButtonEncoderLongPress() {
	Serial.println("Button Encoder Long Press detected");
	beepBuzzer();
	// TODO
}

void handleButtonEncoderDuplicatePress() {
	Serial.println("Button Encoder Duplicate Press detected");
	beepBuzzer();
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
		if (errorFlag) {
			img.setFreeFont();
			img.fillScreen(TFT_BACKGROUND_COLOR);
			img.setTextColor(TFT_RED);
			img.setTextSize(1);
			img.setTextWrap(true);
			img.drawString(ERROR_MESSAGES[errorFlag], 10, 10);
			img.setTextWrap(false);
			img.pushSprite(0, 0);
			vTaskDelay(1000);
			continue;
		}
		// Background
		img.fillScreen(TFT_BACKGROUND_COLOR);

		// Draw temperature current
		img.setTextColor(0xF800);
		img.setTextSize(2);
		img.setFreeFont(&FreeSansBold12pt7b);
		img.drawString(String(temperatureCurrent, 0), 30, 23);
		
		// Draw °C
		img.fillEllipse(114, 32, 3, 3, 0xF800);
		img.drawString("c", 114, 23);

		//Draw selected mode
		if (menuMode == CHANGE_TEMP) {
			tft.fillRoundRect(1, 1, 53, 21, 4, 0x127);
		}
		else if (menuMode == CHANGE_FAN_SPEED) {
			tft.fillRoundRect(60, 1, 56, 21, 4, 0x127);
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
		img.setTextColor(0xFFFF);
		img.setTextSize(1);
		img.setFreeFont();
		img.drawString("Duty: " + String(heaterDutyCycleCurrent) + "%", 54, 66);

		img.drawRoundRect(10, 62, 140, 16, 5, 0xFFFF);
		img.drawRoundRect(9, 61, 142, 18, 7, 0xFFFF);
		if (heaterDutyCycleCurrent > 0) {
			img.fillRoundRect(11, 63, uint8_t(11 + (heaterDutyCycleCurrent * 128 / PWM_CYCLES)), 14, 3, 0xE8EC);
		}

		img.pushSprite(0, 0);

		vTaskDelay(250);
	}
}

void checkSwitchOnWhenStart() {
	if(digitalRead(SWITCH_ON_OFF_PIN) == LOW) {
		img.fillScreen(TFT_BACKGROUND_COLOR);
		img.setTextColor(TFT_RED);
		img.setTextSize(2);
		img.drawString("Please turn", 15, 9);
		img.drawString("off the", 39, 32);
		img.drawString("switch", 45, 55);
		img.pushSprite(0, 0);
		while (digitalRead(SWITCH_ON_OFF_PIN) == LOW) {
			beepBuzzer();
			vTaskDelay(100);
		}
	}
}

void checkFanInitError(){
	if (fan.isError()) {
		img.fillScreen(TFT_BACKGROUND_COLOR);
		img.setTextColor(TFT_RED);

		img.setTextSize(1);
		img.setFreeFont(&FreeSans9pt7b);
		img.drawString("Fan init error!", 26, 10);
		img.drawString("Please check", 27, 37);
		img.drawString("the fan class", 30, 54);
		img.pushSprite(0, 0);
		while (true) {
			beepBuzzer();
			vTaskDelay(1000);
		}
	}
}

void setup() {
	Serial.begin(115200);

	pinMode(MOC3041_PIN, OUTPUT);
	HEATER_OFF;

	pinMode(ENC_A_PIN, INPUT_PULLUP);
	pinMode(ENC_B_PIN, INPUT_PULLUP);
	pinMode(ENC_BTN_PIN, INPUT_PULLUP);

	pinMode(SWITCH_ON_OFF_PIN, INPUT);
	pinMode(BUZZER_PIN, OUTPUT);
	digitalWrite(BUZZER_PIN, LOW);

	tft.init();
	tft.setRotation(3);
	tft.setSwapBytes(true);
	tft.fillScreen(TFT_BACKGROUND_COLOR);

	img.createSprite(160, 80);
	img.setSwapBytes(true);
	img.setTextColor(TFT_WHITE);


	checkFanInitError();
	checkSwitchOnWhenStart();

	beepBuzzer();

	buttonEnc.attachClick(handleButtonEncoderPress);
	buttonEnc.attachLongPressStart(handleButtonEncoderLongPress);
	buttonEnc.attachDoubleClick(handleButtonEncoderDuplicatePress);

	xTaskCreatePinnedToCore(taskHeaterControl, "Heater Control", 4096, NULL, 2, NULL, 1);
	xTaskCreatePinnedToCore(taskEncoder, "Encoder Read", 2048, NULL, 1, NULL, 0);
	xTaskCreatePinnedToCore(taskRefreshThermocouple, "Thermocouple Read", 2048, NULL, 3, NULL, 0);
	xTaskCreatePinnedToCore(taskFanControl, "Fan Control", 2048, NULL, 2, NULL, 1);
	xTaskCreatePinnedToCore(taskDisplay, "Display", 4096, NULL, 1, NULL, 1);

}

void loop() {
	if(digitalRead(SWITCH_ON_OFF_PIN) == LOW) {
		if (!isOn) {
			isOn = true;
			beepBuzzer();
			Serial.println("Machine turned ON");
		}
	}
	else {
		if (isOn) {
			isOn = false;
			beepBuzzer();
			Serial.println("Machine turned OFF");
		}
	}

	vTaskDelay(100);
}

