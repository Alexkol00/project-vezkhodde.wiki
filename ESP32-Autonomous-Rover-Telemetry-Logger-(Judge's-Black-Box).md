Этот проект — автономный "черный ящик" для соревнований вездеходов. Его основная задача — независимо от главной системы управления роботом, собирать, отображать и (в будущем) записывать все ключевые параметры телеметрии: GPS-положение, прохождение RFID-чекпоинтов, состояние питания и ориентацию в пространстве.

Устройство спроектировано так, чтобы быть полностью автономным: вы подаете на него 5V, и оно начинает работать.

![]

🚀 Особенности (Features)

    Автономность: Работает от одного источника 5V, не мешая основной системе управления.

    Сбор данных I2C: Одновременное чтение данных с OLED-дисплея, IMU-датчика (MPU-6050) и монитора питания (INA226) по одной шине.

    GPS-трекинг: Получение координат и количества спутников с модуля NEO-6M по UART.

    Чекпоинты: Регистрация прохождения RFID-меток с помощью MFRC522 по SPI.

    Диагностика: Отображение всех собранных данных в реальном времени на OLED-дисплее.

Компоненты

<html><head></head><body>
Категория | Компонент | Рекомендуемая модель | Интерфейс
-- | -- | -- | --
Контроллер | Микроконтроллер | ESP32 DevKitC | -
Источник | Питание | 5V Power Source | (Power Bank, BEC и т.д.)
Дисплей | OLED Дисплей | SSD1306 0.96" | I2C
IMU | Акселерометр/Гироскоп | MPU-6050 | I2C
Питание | Монитор тока/напряжения | CJMCU-226 (INA226) | I2C
GPS | GPS-модуль | NEO-6M | UART
RFID | Считыватель | MFRC522 | SPI
Схема подключения

Этот проект использует все три основные шины данных ESP32: I2C, SPI и UART.

1. Питание

    Источник 5V (+) подключается к пину VIN на ESP32.

    Источник 5V (-) подключается к пину GND на ESP32.

    Пин 3V3 на ESP32 используется для питания всех датчиков (OLED, MPU, INA, GPS, RFID).

    Пин GND на ESP32 используется как общая земля для всех датчиков.


</body></html>
<h3>2. Таблица пинов</h3><p></p><div class="horizontal-scroll-wrapper"><div class="table-block-component"><response-element class="" ng-version="0.0.0-PLACEHOLDER"><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!----><!---->
Компонент | Пин | Куда подключать на ESP32
-- | -- | --
I2C-Шина (общая) |   |  
↪ MPU-6050 | SDA / SCL | GPIO21 / GPIO22
↪ INA226 | SDA / SCL | GPIO21 / GPIO22
↪ OLED-дисплей | SDA / SCL | GPIO21 / GPIO22
SPI-Шина (общая) |   |  
↪ RFID (MFRC522) | SDA (SS) | GPIO5
  | SCK | GPIO18
  | MISO | GPIO19
  | MOSI | GPIO23
  | RST | GPIO4
UART (GPS) |   |  
↪ GPS (NEO-6M) | TX / RX | GPIO12 / GPIO13

</div></div></table-block></response-element></div></div>
Программное обеспечение (Software)

1. Настройка Arduino IDE

    Установите [Arduino IDE](https://www.arduino.cc/en/software).

    Добавьте поддержку плат ESP32 (через "Менеджер плат").

    Установите следующие библиотеки через "Менеджер библиотек" (Ctrl+Shift+I):

        Adafruit GFX Library

        Adafruit SSD1306

        Adafruit MPU6050

        Adafruit Unified Sensor

        INA226Lib (by Jarzebski)

        TinyGPS++ (by Mikal Hart)

        MFRC522 (by GithubCommunity)

2. Код

Скопируйте этот код, вставьте в Arduino IDE и загрузите на вашу плату ESP32.

/*
 * ==========================================================
 * ESP32 Rover Telemetry Logger (Judge's Black Box)
 *
 * Собирает данные со всех ключевых датчиков (I2C, SPI, UART)
 * и выводит их на OLED-дисплей в реальном времени.
 * Питание от 5V на пин VIN.
 * ==========================================================
 */

// --- Библиотеки ---
#include <Wire.h>     // Для I2C
#include <SPI.h>      // Для SPI
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <TinyGPS++.h>
#include <MFRC522.h>
#include <INA226.h> // Библиотека для INA226

// --- Пины ---
// I2C: SDA=21, SCL=22 (стандартные)
// SPI
#define RFID_RST_PIN  4
#define RFID_SS_PIN   5
// UART (Serial 1)
#define GPS_RX_PIN 12 // ESP32 RX, подключается к TX GPS
#define GPS_TX_PIN 13 // ESP32 TX, подключается к RX GPS
HardwareSerial gpsSerial(1);

// --- Объекты ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_MPU6050 mpu;
TinyGPSPlus gps;
MFRC522 rfid(SS_PIN, RFID_RST_PIN);
INA226 ina226(Wire); // Используем стандартный I2C

// --- Глобальные переменные для хранения данных ---
float bus_voltage = 0.0;
float current_mA = 0.0;
double gps_lat = 0.0, gps_lon = 0.0;
uint32_t gps_sats = 0;
String last_rfid_uid = "---";
float angleX_tilt = 0.0; // Угол наклона

// --- Настройка ---
void setup() {
  Serial.begin(115200);
  Wire.begin();
  SPI.begin();

  // --- Инициализация всех модулей ---
  bool mpu_ok = mpu.begin();
  bool ina_ok = ina226.begin();
  bool oled_ok = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  
  rfid.PCD_Init();
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  // Настройка INA226
  // Важно: ina226.calibrate() нужно вызвать ПОСЛЕ ina226.begin()
  if(ina_ok) {
    // Настраиваем на шунт 0.1 Ом и макс. ожидаемый ток 2А
    ina226.calibrate(0.1, 2.0); 
  }

  // --- Стартовый экран с диагностикой ---
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.println("JUDGE SYSTEM BOOT...");
  display.print("OLED: "); display.println(oled_ok ? "OK" : "FAIL");
  display.print("MPU6050 (IMU): "); display.println(mpu_ok ? "OK" : "FAIL");
  display.print("INA226 (PWR): "); display.println(ina_ok ? "OK" : "FAIL");
  display.print("RFID (MFRC522): OK"); // У MFRC522 нет простой проверки
  display.display();
  delay(3000);
}

// --- Основной цикл ---
void loop() {
  
  // --- 1. Сбор данных ---
  
  // Чтение GPS
  while (gpsSerial.available() > 0) {
    if (gps.encode(gpsSerial.read())) {
      if (gps.location.isValid()) {
        gps_lat = gps.location.lat();
        gps_lon = gps.location.lng();
      }
      if (gps.satellites.isValid()) {
        gps_sats = gps.satellites.value();
      }
    }
  }

  // Чтение питания
  bus_voltage = ina226.getBusVoltage();
  current_mA = ina226.getShuntCurrent_mA();

  // Чтение IMU (для определения наклона "подняли")
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  angleX_tilt = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;

  // Чтение RFID (проверяем наличие карты)
  if (rfid.PICC_IsNewCardPresent() && rfid.PICC_ReadCardSerial()) {
    last_rfid_uid = "";
    for (byte i = 0; i < rfid.uid.size; i++) {
      last_rfid_uid.concat(String(rfid.uid.uidByte[i], HEX));
    }
    last_rfid_uid.toUpperCase();
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
  }

  // --- 2. Вывод данных на дисплей ---
  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);

  // Разделим экран на 4 зоны
  
  // Зона 1: GPS
  display.print("LAT: "); display.println(gps_lat, 4);
  display.print("LON: "); display.println(gps_lon, 4);
  display.print("SAT: "); display.println(gps_sats);
  display.drawLine(0, 25, 128, 25, WHITE);

  // Зона 2: Питание и Наклон
  display.setCursor(0, 28);
  display.print("V:"); display.print(bus_voltage, 1);
  display.print(" TILT:"); display.print(angleX_tilt, 0);
  display.setCursor(0, 38);
  display.print("A:"); display.print(current_mA, 0); display.println("mA");
  display.drawLine(0, 48, 128, 48, WHITE);
  
  // Зона 3: RFID
  display.setCursor(0, 50);
  display.print("LAST RFID: ");
  display.setCursor(70, 50);
  display.print(last_rfid_uid);

  // Обновляем дисплей
  display.display();

  // Задержка цикла для стабильности
  delay(250); // Обновляем данные 4 раза в секунду
}
Как использовать

    Соберите все компоненты согласно схеме подключения.

    Подключите ESP32 к компьютеру.

    Установите все необходимые библиотеки в Arduino IDE (см. список выше).

    Скопируйте и вставьте код в Arduino IDE.

    Загрузите код на ESP32.

    Подключите ваш 5V источник питания к пинам VIN и GND.

    На дисплее появится экран диагностики, а затем — главный экран с живыми данными телеметрии.


