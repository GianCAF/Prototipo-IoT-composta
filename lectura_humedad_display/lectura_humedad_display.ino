#include <Arduino.h>
#include "WiFi.h"
#include "LoRaWan_APP.h"
#include <Wire.h>
#include "HT_SSD1306Wire.h"

/********************************* LORA CONFIG *********************************************/
#define RF_FREQUENCY 868000000   // Hz
#define TX_OUTPUT_POWER 10       // dBm
#define LORA_BANDWIDTH 0         // [0: 125 kHz, 1: 250 kHz, 2: 500 kHz, 3: Reserved]
#define LORA_SPREADING_FACTOR 7  // [SF7..SF12]
#define LORA_CODINGRATE 1        // [1: 4/5, 2: 4/6, 3: 4/7, 4: 4/8]
#define LORA_PREAMBLE_LENGTH 8   // Same for Tx and Rx
#define LORA_SYMBOL_TIMEOUT 0    // Symbols
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false

#define RX_TIMEOUT_VALUE 1000
#define BUFFER_SIZE 50  // Tamaño aumentado para más datos
#define DEVICE_ID "TX_Composta_1"    // ID único para este transmisor 
#define TARGET_ID "RX_GATEWAY"   // ID del receptor

char txpacket[BUFFER_SIZE];
char rxpacket[BUFFER_SIZE];

static RadioEvents_t RadioEvents;
void OnTxDone(void);
void OnTxTimeout(void);
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);

typedef enum {
  LOWPOWER,
  STATE_RX,
  STATE_TX
} States_t;

int16_t txNumber;
int16_t rxNumber;
States_t state;
bool sleepMode = false;
int16_t Rssi, rxSize;

String rssi = "RSSI --";
String packSize = "--";
String packet;
String send_num;
String show_lora = "Enviando";

unsigned int counter = 0;
bool receiveflag = false;
long lastSendTime = 0;
int interval = 5000;       // 5 segundos entre envíos
uint64_t chipid;

/********************************* SENSORES *********************************************/

// Pin para sensor de humedad HW-080
const int sensorHumedadPin = 7;  // GPIO 3 

// Variables para humedad
const int NUM_LECTURAS = 10;
int lecturas[NUM_LECTURAS];
int indiceLectura = 0;
int total = 0;
int promedioHumedad = 0;

// Variables para calibración (ajustar según pruebas)
const int AIRE_SECO = 4095;    // Valor cuando el sensor está en aire seco
const int AGUA = 1800;         // Valor cuando el sensor está en agua

// Variables para enviar por LoRa
int humedadPorcentaje = 0;
int temperatura = 25;  // Valor temporal - luego integrar sensor real
int metano = 50;       // Valor temporal - luego integrar sensor real

/********************************* OLED *********************************************/
SSD1306Wire factory_display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);

void logo() {
  factory_display.clear();
  factory_display.drawString(64, 20, "COMPOSTA IoT");
  factory_display.drawString(64, 40, "INICIANDO...");
  factory_display.display();
}

/********************************* LORA FUNCTIONS *********************************************/
void OnTxDone(void) {
  Serial.print("TX done......");
  state = STATE_RX;
}

void OnTxTimeout(void) {
  Radio.Sleep();
  Serial.print("TX Timeout......");
  state = STATE_TX;
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  rxNumber++;
  Rssi = rssi;
  rxSize = size;
  memcpy(rxpacket, payload, size);
  rxpacket[size] = '\0';
  Radio.Sleep();
  Serial.printf("\r\nreceived packet \"%s\" with Rssi %d , length %d\r\n", rxpacket, Rssi, rxSize);
  receiveflag = true;
  state = STATE_TX;
}

void lora_init(void) {
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  txNumber = 0;
  Rssi = 0;
  rxNumber = 0;
  RadioEvents.TxDone = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone = OnRxDone;

  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                    true, 0, 0, LORA_IQ_INVERSION_ON, 3000);

  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                    LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
  state = STATE_TX;
}

/********************************* SENSOR FUNCTIONS *********************************************/

int leerHumedad() {
  int valorRaw = analogRead(sensorHumedadPin);
  
  // Actualizar promedio móvil
  total = total - lecturas[indiceLectura];
  lecturas[indiceLectura] = valorRaw;
  total = total + lecturas[indiceLectura];
  indiceLectura = (indiceLectura + 1) % NUM_LECTURAS;
  promedioHumedad = total / NUM_LECTURAS;
  
  // Convertir a porcentaje
  int humedad = map(promedioHumedad, AIRE_SECO, AGUA, 0, 100);
  return constrain(humedad, 0, 100);
}

String obtenerEstadoHumedad(int humedad) {
  if (humedad < 30) return "SECO";
  else if (humedad < 50) return "OPTIMO";
  else if (humedad < 70) return "HUMEDO";
  else return "SATURADO";
}

void actualizarDisplay() {
  factory_display.clear();
  
  // Encabezado
  factory_display.setFont(ArialMT_Plain_10); //el num de aqui es el tamaño de letra
  factory_display.setTextAlignment(TEXT_ALIGN_CENTER);
  factory_display.drawString(64, 0, "COMPOSTA IoT");
  
  // Línea separadora
  factory_display.drawHorizontalLine(0, 18, 128);
  
  // Datos de sensores
  factory_display.setFont(ArialMT_Plain_10);
  factory_display.setTextAlignment(TEXT_ALIGN_LEFT);
  
  factory_display.drawString(0, 22, "Humedad:");
  factory_display.drawString(50, 22, String(humedadPorcentaje) + "%");
  
  factory_display.drawString(0, 34, "Temp:");
  factory_display.drawString(50, 34, String(temperatura) + "C");
  
  factory_display.drawString(0, 46, "Metano:");
  factory_display.drawString(50, 46, String(metano) + "ppm");
  
  // Estado LoRa
  factory_display.setFont(ArialMT_Plain_10);
  factory_display.setTextAlignment(TEXT_ALIGN_RIGHT);
  factory_display.drawString(128, 22, "TX:" + String(txNumber));

  factory_display.display();
}

void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

void VextOFF(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, HIGH);
}

/********************************* SETUP *********************************************/
void setup() {
  Serial.begin(115200);
  
  // Inicializar pines y display
  VextON();
  delay(100);
  factory_display.init();
  factory_display.clear();
  factory_display.display();
  logo();
  delay(1000);
  factory_display.clear();

  // Configurar ADC
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  
  // Inicializar array para promedio
  for (int i = 0; i < NUM_LECTURAS; i++) {
    lecturas[i] = 0;
  }

  // Inicializar LoRa
  lora_init();
  
  chipid = ESP.getEfuseMac();
  Serial.printf("ESP32ChipID=%04X", (uint16_t)(chipid >> 32));
  Serial.printf("%08X\n", (uint32_t)chipid);
  
  Serial.println("Sistema Composta IoT Iniciado");
  Serial.println("Sensor HW-080 + LoRa");
}

/********************************* LOOP *********************************************/
void loop() {
  // Leer sensores
  humedadPorcentaje = leerHumedad();
  // Aquí luego integrarás temperatura y metano
  
  // Mostrar en Serial
  Serial.print("Humedad: ");
  Serial.print(humedadPorcentaje);
  Serial.print("% | RAW: ");
  Serial.print(promedioHumedad);
  Serial.print(" | Estado: ");
  Serial.println(obtenerEstadoHumedad(humedadPorcentaje));
  
  // Actualizar display
  actualizarDisplay();
  
  // Procesar LoRa
  if (receiveflag) {
    receiveflag = false;
    packet = "Recibido: ";
    for (int i = 0; i < rxSize; i++) {
      packet += rxpacket[i];
    }
    Serial.println(packet);
  }

  switch (state) {
    case STATE_TX:
      delay(1000);
      txNumber++;
      
      // Formato del mensaje LoRa
      sprintf(txpacket, "FROM:%s;TO:%s;H:%d;T:%d;M:%d", 
              DEVICE_ID, TARGET_ID, humedadPorcentaje, temperatura, metano);
              
      Serial.printf("Enviando: \"%s\" , longitud %d\n", txpacket, strlen(txpacket));
      Radio.Send((uint8_t *)txpacket, strlen(txpacket));
      state = LOWPOWER;
      break;
      
    case STATE_RX:
      Serial.println("Modo RX");
      Radio.Rx(0);
      state = LOWPOWER;
      break;
      
    case LOWPOWER:
      Radio.IrqProcess();
      break;
      
    default:
      break;
  }
  
  delay(1000); // Pequeño delay entre ciclos
}