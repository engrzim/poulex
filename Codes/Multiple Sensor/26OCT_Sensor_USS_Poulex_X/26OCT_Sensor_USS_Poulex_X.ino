// ==================== Code of Sensor Box  ====================
#define SENSOR_ID "SB1"   // on the first UNO
// #define SENSOR_ID "SB2" // on the second UNO

#include <SoftwareSerial.h>
#include <DHT.h>
#include <MQUnifiedsensor.h>
#include "MQEnvShim.h"          // <— our shim with setTemperature/setHumidity

unsigned long startupTime;
const unsigned long preheatDuration = 300000UL; // 5 minutes in milliseconds


/************************Hardware Related Macros************************************/
#define         Board                   ("Arduino Uno")
#define         placa                    "Arduino UNO"
#define         Pin1                     (A0)  //Analog input 2 of your arduino
#define         Pin2                     (A1)  //Analog input 3 of your arduino
/***********************Software Related Macros************************************/
#define         Type1                     ("MQ-4") //MQ4
#define         Type2                      "MQ-135" //MQ135
#define         RatioMQ4CleanAir          (4.4) //RS / R0 = 4.4 ppm for MQ4  
#define         RatioMQ135CleanAir        (3.6) //RS / R0 = 3.6 ppm for MQ135
#define         ADC_Bit_Resolution        (10) // 10 bit ADC 
#define         Voltage_Resolution        (5) // Volt resolution to calc the voltage
/*****************************Globals***********************************************/
//Declare Sensor
// RIGHT (shim adds setTemperature/setHumidity)
MQ4WithEnv   MQ4(Board, Voltage_Resolution, ADC_Bit_Resolution, Pin1, Type1);
MQ135WithEnv MQ135(Board, Voltage_Resolution, ADC_Bit_Resolution, Pin2, Type2);


// Define the MAX485 control pins
#define MAX485_DE 10
#define MAX485_RE 10

// Define the MAX485 TX and RX pins
#define MAX485_TX 9
#define MAX485_RX 11

// Define the DHT sensor pin and type
#define DHTPIN 5
#define DHTTYPE DHT11

// Create a DHT object
DHT dht(DHTPIN, DHTTYPE);

// Create a SoftwareSerial object
SoftwareSerial RS485Serial(MAX485_RX, MAX485_TX);

#define IR_LED_PIN A2

float previousTemp = 22.0;  // Default start temp
float previousHum = 65.0;   // Default start humidity
// Cached values to answer POLL immediately
float methane = 0.0f, ammonia = 0.0f, smoke = 0.0f;
int   fire    = 0;


#define FILTER_SIZE 5

float methaneBuffer[FILTER_SIZE] = {0};
float ammoniaBuffer[FILTER_SIZE] = {0};
float smokeBuffer[FILTER_SIZE] = {0};


// DHT timing control
unsigned long lastDHTRead = 0;
const unsigned long dhtInterval = 2000; // 2 seconds

float updateFilteredValue(float* buffer, float newVal) {
  if (millis() - startupTime < preheatDuration) {
    // During preheat, just return raw value without smoothing
    return newVal;
  } else {
    // After preheat, do moving average smoothing
    for (int i = FILTER_SIZE - 1; i > 0; i--) {
      buffer[i] = buffer[i - 1];
    }
    buffer[0] = newVal;
    float sum = 0;
    for (int i = 0; i < FILTER_SIZE; i++) {
      sum += buffer[i];
    }
    return sum / FILTER_SIZE;
  }
}

// ===================== RS485 Helper Functions ==================================================
// ---- RS485 bus direction on Control Box (ESP32) ----
static inline void rs485RxMode(){
  pinMode(MAX485_DE, OUTPUT);
  pinMode(MAX485_RE, OUTPUT);
  digitalWrite(MAX485_DE, LOW);  // driver off
  digitalWrite(MAX485_RE, LOW);  // receiver on
}

static inline void rs485TxMode(){
  pinMode(MAX485_DE, OUTPUT);
  pinMode(MAX485_RE, OUTPUT);
  digitalWrite(MAX485_RE, HIGH); // receiver off
  digitalWrite(MAX485_DE, HIGH); // driver on
}

static inline void rs485FlushAndRx(){
  RS485Serial.flush();
  digitalWrite(MAX485_DE, LOW);
  digitalWrite(MAX485_RE, LOW);
}

bool gotPollForMe() {
  static String line;
  // collect bytes non-blocking
  while (RS485Serial.available()) {
    char c = (char)RS485Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      // complete line
      bool ok = line.startsWith("POLL:");
      bool mine = ok && (line.substring(5) == SENSOR_ID);
      line = "";
      return mine;
    }
    if (c >= 32 && c <= 126) {
      if (line.length() < 32) line += c;
    }
  }
  return false;
}


void setup() {
  // Start the serial communication
  Serial.begin(9600);
  RS485Serial.begin(9600);
  rs485RxMode();

  Serial.println("Poulex Sense, OCT 2025");
  Serial.print("Sensor ID: "),  Serial.println(SENSOR_ID);

  // Initialize the DHT sensor
  dht.begin();
 
 //Set math model to calculate the PPM concentration and the value of constants
  MQ4.init();
  MQ4.setRegressionMethod(1); //_PPM =  a*ratio^b
  MQ135.init();
  MQ135.setRegressionMethod(1); //_PPM =  a*ratio^b

  /*****************************  MQ Calibration ********************************************/
  //Serial.print("Calibrating MQ4 & MQ135 please wait.");
  // Manually set your calibrated R0 values here:
  // Manually set calibrated R₀ values (replace with your actual calibration results)
  MQ4.setR0(10.56);    // Methane sensor baseline resistance
  MQ135.setR0(11.78);  // Ammonia and smoke sensor baseline resistance
  
  startupTime = millis();  // record the time after preheating
  /*****************************  MQ Calibration ********************************************/
}


void loop() {
  float temperature = previousTemp;
  float humidity = previousHum;
    
    // 7️⃣  Transmit data frame via RS485
    if (gotPollForMe()) {
    // small guard to allow the master to release the bus
    delayMicroseconds(400);  // ~0.4 ms

    rs485TxMode();
    sendData(temperature, humidity, methane, ammonia, smoke, fire);
    rs485FlushAndRx(); // release to RX
  }

  // Enforce DHT minimum read interval
  if (millis() - lastDHTRead >= dhtInterval) {
    lastDHTRead = millis();
    bool validReading = false;
    for (int i = 0; i < 5; i++) {
      float temp = dht.readTemperature();
      float hum = dht.readHumidity();
      if (!isnan(temp) && temp > 0 && !isnan(hum) && hum > 0) {
        temperature = temp;
        humidity = hum;
        previousTemp = temp;
        previousHum = hum;
        validReading = true;
        break;
      }
    }
  }

  // 2️⃣  Apply environmental data to MQ sensors
  MQ4.setTemperature(temperature);
  MQ4.setHumidity(humidity);
  MQ135.setTemperature(temperature);  //c:\Users\mdzia\OneDrive\Documents\Arduino\libraries\MQUnifiedsensor\src\MQUnifiedsensor.h
  MQ135.setHumidity(humidity);


  // 3️⃣  Read MQ‑135 for ammonia (NH₃)
  MQ135.update();
  MQ135.setA(102.2 ); MQ135.setB(-2.473);
  float rawAmmonia = MQ135.readSensor();
  ammonia = updateFilteredValue(ammoniaBuffer, rawAmmonia);

  // 4️⃣  Read MQ‑135 for smoke
  MQ135.setA(110.47);  MQ135.setB(-2.862);
  float rawSmoke = MQ135.readSensor();
  smoke = updateFilteredValue(smokeBuffer, rawSmoke);

  // 5️⃣  Read MQ‑4 for methane (CH₄)
  MQ4.update();
  MQ4.setA(1012.7); MQ4.setB(-2.786);
  float rawMethane = MQ4.readSensor();
  methane = updateFilteredValue(methaneBuffer, rawMethane);
    

  // 6️⃣  Read IR fire sensor
  fire = analogRead(IR_LED_PIN);

  // remove the old delay(1500); keep loop snappy
  delay(5);

}

void sendData(float temperature, float humidity, float methane, float ammonia, float smoke, int fire) {
  
  RS485Serial.print("ID:"); RS485Serial.print(SENSOR_ID); RS485Serial.print(',');
  // Transmit via RS485 to the ControlBox
  RS485Serial.print("Temperature:");
  RS485Serial.print(temperature,1);
  RS485Serial.print(",Humidity:");
  RS485Serial.print(humidity,1);
  RS485Serial.print(",Smoke:");
  RS485Serial.print(smoke,1);
  RS485Serial.print(",Ammonia:");
  RS485Serial.print(ammonia,2);
  RS485Serial.print(",Methane:");
  RS485Serial.print(methane,2);
  RS485Serial.print(",Fire:");
  RS485Serial.println(fire);
}
