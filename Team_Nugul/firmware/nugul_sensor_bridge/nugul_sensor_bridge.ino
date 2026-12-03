#include <Arduino.h>

const uint32_t SERIAL_BAUD = 115200;

const uint8_t PIN_TEMP_ANALOG = A0;  
const uint8_t PIN_TILT_SWITCH = A1;   
const uint8_t PIN_LED_R       = 11;  
const uint8_t PIN_LED_G       = 10;  


const uint8_t START_BYTE = 0xAA;
const uint8_t END_BYTE_1 = 0xAA;
const uint8_t END_BYTE_2 = 0xEE;


const uint8_t PKT_SENSOR_STATE = 0x31; 
const uint8_t PKT_SET_2COLOR_LED    = 0x41; 
const uint8_t PKT_PING         = 0x7F;

const uint8_t MAX_PAYLOAD_LEN = 32;


float current_temperature = 0.0;
uint8_t tilt_state = 0;
uint8_t led_r_val = 0; // 0 ~ 255
uint8_t led_g_val = 0; // 0 ~ 255

uint8_t tx_sequence = 0;

typedef union
{
    float fval;
    uint8_t cval[4];
} FloatByte;

FloatByte temp;


uint8_t last_tilt_raw = HIGH;
uint8_t stable_tilt_raw = HIGH;
unsigned long last_tilt_change_ms = 0;
const unsigned long TILT_DEBOUNCE_MS = 30;


unsigned long last_publish_ms = 0;
const unsigned long PUBLISH_PERIOD_MS = 100; 


enum ParserState {
  WAIT_START_1, WAIT_START_2, WAIT_START_3,
  READ_PACKET_ID, READ_LENGTH, READ_SEQUENCE,
  READ_PAYLOAD, READ_CHECKSUM, READ_END_1, READ_END_2
};

ParserState parser_state = WAIT_START_1;

uint8_t rx_packet_id = 0;
uint8_t rx_length = 0;
uint8_t rx_sequence = 0;
uint8_t rx_payload[MAX_PAYLOAD_LEN];
uint8_t rx_payload_index = 0;
uint8_t rx_checksum = 0;

uint8_t calcChecksum(uint8_t packet_id, uint8_t length, uint8_t sequence, const uint8_t *payload) {
  uint16_t sum = 0;
  sum += packet_id;
  sum += length;
  sum += sequence;
  for (uint8_t i = 0; i < length; i++) {
    sum += payload[i];
  }
  return (uint8_t)(sum & 0xFF);
}

void sendPacket(uint8_t packet_id, const uint8_t *payload, uint8_t length) {
  uint8_t checksum = calcChecksum(packet_id, length, tx_sequence, payload);

  Serial.write(START_BYTE);
  Serial.write(START_BYTE);
  Serial.write(START_BYTE);

  Serial.write(packet_id);
  Serial.write(length);
  Serial.write(tx_sequence);

  for (uint8_t i = 0; i < length; i++) {
    Serial.write(payload[i]);
  }

  Serial.write(checksum);
  Serial.write(END_BYTE_1);
  Serial.write(END_BYTE_2);

  tx_sequence++;
}


void readTemperature() {
  int raw = analogRead(PIN_TEMP_ANALOG);
  if (raw == 0) raw = 1;
  float R2 = 10000.0 * ((1023.0 - (float)raw) / (float)raw); 
  float logR2 = log(R2);

  float T = 1.0 / (0.001129148 + (0.000234125 + (0.0000000876741 * logR2 * logR2)) * logR2);
  //current_temperature = T - 273.15;
  temp.fval = T - 273.15;
}

void readTiltSwitchDebounced() {
  uint8_t raw = digitalRead(PIN_TILT_SWITCH);
  unsigned long now = millis();

  if (raw != last_tilt_raw) {
    last_tilt_change_ms = now;
    last_tilt_raw = raw;
  }

  if ((now - last_tilt_change_ms) > TILT_DEBOUNCE_MS) {
    stable_tilt_raw = raw;
  }

  tilt_state = (stable_tilt_raw == LOW) ? 1 : 0;
}


void applyLedState(uint8_t r, uint8_t g) {
  led_r_val = r;
  led_g_val = g;
  analogWrite(PIN_LED_R, led_r_val);
  analogWrite(PIN_LED_G, led_g_val);

}


void sendSensorState() {
  uint8_t payload[7];

//  uint8_t *temp_bytes = (uint8_t *)&current_temperature;
//  payload[0] = temp_bytes[0];
//  payload[1] = temp_bytes[1];
//  payload[2] = temp_bytes[2];
//  payload[3] = temp_bytes[3];
  payload[0] = temp.cval[0];
  payload[1] = temp.cval[1];
  payload[2] = temp.cval[2];
  payload[3] = temp.cval[3];
  
  payload[4] = tilt_state;
  payload[5] = led_r_val;
  payload[6] = led_g_val;

  sendPacket(PKT_SENSOR_STATE, payload, 7);
}


void handlePacket(uint8_t packet_id, uint8_t length, uint8_t sequence, const uint8_t *payload) {
  (void)sequence;
  
  if (packet_id == PKT_SET_2COLOR_LED) {
    
    if (length != 2) return;
    
    applyLedState(payload[0],payload[1]);
    sendSensorState();
  }
}

void resetParser() {
  parser_state = WAIT_START_1;
  rx_packet_id = 0;
  rx_length = 0;
  rx_sequence = 0;
  rx_payload_index = 0;
  rx_checksum = 0;
}

void parseByte(uint8_t byte_in) {
  switch (parser_state) {
    case WAIT_START_1: if (byte_in == START_BYTE) parser_state = WAIT_START_2; break;
    case WAIT_START_2: parser_state = (byte_in == START_BYTE) ? WAIT_START_3 : WAIT_START_1; break;
    case WAIT_START_3: parser_state = (byte_in == START_BYTE) ? READ_PACKET_ID : WAIT_START_1; break;
    case READ_PACKET_ID: rx_packet_id = byte_in; parser_state = READ_LENGTH; break;
    case READ_LENGTH: 
      rx_length = byte_in;
      if (rx_length > MAX_PAYLOAD_LEN) { resetParser(); return; }
      rx_payload_index = 0;
      parser_state = READ_SEQUENCE;
      break;
    case READ_SEQUENCE:
      rx_sequence = byte_in;
      parser_state = (rx_length == 0) ? READ_CHECKSUM : READ_PAYLOAD;
      break;
    case READ_PAYLOAD:
      rx_payload[rx_payload_index++] = byte_in;
      if (rx_payload_index >= rx_length) parser_state = READ_CHECKSUM;
      break;
    case READ_CHECKSUM: rx_checksum = byte_in; parser_state = READ_END_1; break;
    case READ_END_1: parser_state = (byte_in == END_BYTE_1) ? READ_END_2 : WAIT_START_1; break;
    case READ_END_2:
      if (byte_in == END_BYTE_2) {
        if (calcChecksum(rx_packet_id, rx_length, rx_sequence, rx_payload) == rx_checksum) {
          handlePacket(rx_packet_id, rx_length, rx_sequence, rx_payload);
        }
      }
      resetParser();
      break;
    default: resetParser(); break;
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    
    parseByte((uint8_t)Serial.read());
    
  }
}

void setup() {
  pinMode(PIN_TILT_SWITCH, INPUT_PULLUP); 
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_LED_G, OUTPUT);

  applyLedState(0, 0); // 처음엔 LED 끄기

  Serial.begin(SERIAL_BAUD);
  delay(500);
  
//  readTemperature();
//  readTiltSwitchDebounced();
  //sendSensorState();
}

void loop() {
  readSerial();               
  readTemperature();          
  readTiltSwitchDebounced();  

  unsigned long now = millis();

  if ((now - last_publish_ms) >= PUBLISH_PERIOD_MS) {
    last_publish_ms = now;
    sendSensorState();
  }
}
