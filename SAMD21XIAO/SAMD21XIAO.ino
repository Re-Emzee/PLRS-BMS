#include <Wire.h>

#define BMS_ADDRESS 0x18 // 7-bit I2C address

// register values
uint8_t sys_stat = 0x00;    // 0x00: SYS_STAT
uint8_t cellbal1 = 0x01;    // 0x01: CELLBAL1
uint8_t cellbal2 = 0x02;    // 0x02: CELLBAL2
uint8_t cellbal3 = 0x03;    // 0x03: CELLBAL3
uint8_t sys_ctrl1 = 0x04;   // 0x04: SYS_CTRL1
uint8_t sys_ctrl2 = 0x05;   // 0x05: SYS_CTRL2
uint8_t protect1 = 0x06;    // 0x06: PROTECT1
uint8_t protect2 = 0x07;    // 0x07: PROTECT2
uint8_t protect3 = 0x08;    // 0x08: PROTECT3
uint8_t ov_trip = 0x09;     // 0x09: OV_TRIP
uint8_t uv_trip = 0x0A;     // 0x0A: UV_TRIP
uint8_t cc_cfg = 0x19;      // 0x0B: CC_CFG (must be 0x19)
uint8_t vc1_hi = 0x27;      // 0x0C: VC1_HI (simulate 3.7V)
uint8_t vc1_lo = 0x39;      // 0x0D: VC1_LO
uint8_t vc2_hi = 0x28;      // 0x0E: VC2_HI (simulate 3.8V)
uint8_t vc2_lo = 0x40;      // 0x0F: VC2_LO
uint8_t vc3_hi = 0x29;      // 0x10: VC3_HI (simulate 3.9V)
uint8_t vc3_lo = 0x47;      // 0x11: VC3_LO
uint8_t vc4_hi = 0x2A;      // 0x12: VC4_HI (simulate 4.0V)
uint8_t vc4_lo = 0x4E;      // 0x13: VC4_LO
uint8_t vc5_hi = 0x00;      // 0x14: VC5_HI (unused for 4-cell configuration)
uint8_t vc5_lo = 0x00;      // 0x15: VC5_LO (unused for 4-cell configuration)
uint8_t bat_hi = 0x30;      // 0x2A: BAT_HI
uint8_t bat_lo = 0x40;      // 0x2B: BAT_LO
uint8_t ts1_hi = 0x10;      // 0x2C: TS1_HI
uint8_t ts1_lo = 0x20;      // 0x2D: TS1_LO
uint8_t cc_hi = 0x00;       // 0x32: CC_HI
uint8_t cc_lo = 0x00;       // 0x33: CC_LO
uint8_t adcgain1 = 0x0C;    // 0x50: ADCGAIN1
uint8_t adcoffset = 0x00;   // 0x51: ADCOFFSET
uint8_t adcgain2 = 0x00;    // 0x59: ADCGAIN2

/* 
Gain is computed as follows:
GAIN = ((adcgain2 & 0xE0) >> 5) | ((adcgain1 & 0x0C) << 1) + 365;
GAIN = ((0x00 & 0xE0) >> 5) | ((0x0C & 0x0C) << 1) + 365 = 0 + 0x18 + 365 = 365 + 24 = 389

*/

// register mappings
uint8_t* bms_registers[90] = {
  &sys_stat,    // 0x00: SYS_STAT
  &cellbal1,    // 0x01: CELLBAL1
  &cellbal2,    // 0x02: CELLBAL2
  &cellbal3,    // 0x03: CELLBAL3
  &sys_ctrl1,   // 0x04: SYS_CTRL1
  &sys_ctrl2,   // 0x05: SYS_CTRL2
  &protect1,    // 0x06: PROTECT1
  &protect2,    // 0x07: PROTECT2
  &protect3,    // 0x08: PROTECT3
  &ov_trip,     // 0x09: OV_TRIP
  &uv_trip,     // 0x0A: UV_TRIP
  &cc_cfg,      // 0x0B: CC_CFG
  &vc1_hi,      // 0x0C: VC1_HI
  &vc1_lo,      // 0x0D: VC1_LO
  &vc2_hi,      // 0x0E: VC2_HI
  &vc2_lo,      // 0x0F: VC2_LO
  &vc3_hi,      // 0x10: VC3_HI
  &vc3_lo,      // 0x11: VC3_LO
  &vc4_hi,      // 0x12: VC4_HI
  &vc4_lo,      // 0x13: VC4_LO
  &vc5_hi,      // 0x14: VC5_HI (unused)
  &vc5_lo,      // 0x15: VC5_LO (unused)
  nullptr,      // 0x16: Reserved
  nullptr,      // 0x17: Reserved
  nullptr,      // 0x18: Reserved
  nullptr,      // 0x19: Reserved
  nullptr,      // 0x1A: Reserved
  nullptr,      // 0x1B: Reserved
  nullptr,      // 0x1C: Reserved
  nullptr,      // 0x1D: Reserved
  nullptr,      // 0x1E: Reserved
  nullptr,      // 0x1F: Reserved
  nullptr,      // 0x20: Reserved
  nullptr,      // 0x21: Reserved
  nullptr,      // 0x22: Reserved
  nullptr,      // 0x23: Reserved
  nullptr,      // 0x24: Reserved
  nullptr,      // 0x25: Reserved
  nullptr,      // 0x26: Reserved
  nullptr,      // 0x27: Reserved
  nullptr,      // 0x28: Reserved
  nullptr,      // 0x29: Reserved
  &bat_hi,      // 0x2A: BAT_HI
  &bat_lo,      // 0x2B: BAT_LO
  &ts1_hi,      // 0x2C: TS1_HI
  &ts1_lo,      // 0x2D: TS1_LO
  nullptr,      // 0x2E: Reserved
  nullptr,      // 0x2F: Reserved
  nullptr,      // 0x30: Reserved
  nullptr,      // 0x31: Reserved
  &cc_hi,       // 0x32: CC_HI
  &cc_lo,       // 0x33: CC_LO
  nullptr,      // 0x34: Reserved
  nullptr,      // 0x35: Reserved
  nullptr,      // 0x36: Reserved
  nullptr,      // 0x37: Reserved
  nullptr,      // 0x38: Reserved
  nullptr,      // 0x39: Reserved
  nullptr,      // 0x3A: Reserved
  nullptr,      // 0x3B: Reserved
  nullptr,      // 0x3C: Reserved
  nullptr,      // 0x3D: Reserved
  nullptr,      // 0x3E: Reserved
  nullptr,      // 0x3F: Reserved
  nullptr,      // 0x40: Reserved
  nullptr,      // 0x41: Reserved
  nullptr,      // 0x42: Reserved
  nullptr,      // 0x43: Reserved
  nullptr,      // 0x44: Reserved
  nullptr,      // 0x45: Reserved
  nullptr,      // 0x46: Reserved
  nullptr,      // 0x47: Reserved
  nullptr,      // 0x48: Reserved
  nullptr,      // 0x49: Reserved
  nullptr,      // 0x4A: Reserved
  nullptr,      // 0x4B: Reserved
  nullptr,      // 0x4C: Reserved
  nullptr,      // 0x4D: Reserved
  nullptr,      // 0x4E: Reserved
  nullptr,      // 0x4F: Reserved
  &adcgain1,    // 0x50: ADCGAIN1
  &adcoffset,   // 0x51: ADCOFFSET
  nullptr,      // 0x52: Reserved
  nullptr,      // 0x53: Reserved
  nullptr,      // 0x54: Reserved
  nullptr,      // 0x55: Reserved
  nullptr,      // 0x56: Reserved
  nullptr,      // 0x57: Reserved
  nullptr,      // 0x58: Reserved
  &adcgain2     // 0x59: ADCGAIN2
};

uint8_t current_register = 0xFF;

void setup() {
  Wire.begin(BMS_ADDRESS);
  Wire.onRequest(requestEvent);
  Wire.onReceive(receiveEvent);
  Serial.begin(9600);
}

void loop() {}

// Handle read requests
void requestEvent() {
  if (current_register < sizeof(bms_registers) / sizeof(bms_registers[0])) {
    uint8_t* reg_ptr = bms_registers[current_register];
    if (reg_ptr != nullptr) {
      Wire.write(*reg_ptr);
      Serial.print("Read Register 0x");
      Serial.print(current_register, HEX);
      Serial.print(": 0x");
      Serial.println(*reg_ptr, HEX);
    } else {
      Wire.write(0xFF); // Default for invalid/unused registers
      Serial.print("Invalid Register 0x");
      Serial.println(current_register, HEX);
    }
  } else {
    Wire.write(0xFF); // Default for out-of-bounds registers
    Serial.print("Out-of-Bounds Register 0x");
    Serial.println(current_register, HEX);
  }
}

// Handle write requests (register address)
void receiveEvent(int howMany) {
  if (howMany > 0) {
    // First byte is the register address
    current_register = Wire.read();
    Serial.print("Set Register Address: 0x");
    Serial.println(current_register, HEX);

    // If more bytes are sent, they are data to write to the register
    if (howMany > 1) {
      uint8_t data = Wire.read();
      if (current_register < sizeof(bms_registers) / sizeof(bms_registers[0])) {
        uint8_t* reg_ptr = bms_registers[current_register];
        if (reg_ptr != nullptr) {
          *reg_ptr = data; // Write data to the register
          Serial.print("Write Register 0x");
          Serial.print(current_register, HEX);
          Serial.print(": 0x");
          Serial.println(data, HEX);
        } else {
          Serial.print("Invalid Register 0x");
          Serial.println(current_register, HEX);
        }
      } else {
        Serial.print("Out-of-Bounds Register 0x");
        Serial.println(current_register, HEX);
      }
    }
  }
}

