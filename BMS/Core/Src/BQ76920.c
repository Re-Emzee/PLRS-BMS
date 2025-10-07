/*******************************************************************************
 * @file        BQ76920.c
 * @brief       C Library for BQ76920 an Analog Front-End Battery Manangement
 System
 * @version     2.0
 * @author      Nawat Kitiphuwadon, extensively modified by Ignatius Djaynurdin
 * @date        2023-7-04
 ********************************************************************************

 MIT License
Copyright (c) 2018 ETA Systems
 Permission is hereby granted, free of charge, to any person obtaining a copy
 of this software and associated documentation files (the "Software"), to deal
 in the Software without restriction, including without limitation the rights
 to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 copies of the Software, and to permit persons to whom the Software is
 furnished to do so, subject to the following conditions:
 The above copyright notice and this permission notice shall be included in all
 copies or substantial portions of the Software.
 THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 SOFTWARE.
 */

#include "BQ76920.h"
#include "kalmanfilter.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/*
 * @brief Initilization for BMS registers. Clears SYS_STAT
 *        registers and configures BMS parameters.
 *
 * @param BQ76920_t *BMS: BMS instance
 * @param I2C_HandleTypeDef *i2cHandle: i2cHandle
 */
void BQ76920_Initialise(BQ76920_t *BMS, I2C_HandleTypeDef *i2cHandle) {
  // Device StartUp
  BMS->i2cHandle = i2cHandle;
  BMS->SOH = 100.0f;

  // Set SYS_STAT to 0xff
  // Bits in SYS_STAT may be cleared by writing a "1" to the corresponding bit
  uint8_t SYS_STAT_VAL = 0xff;
  BQ76920_WriteRegister(BMS, SYS_STAT, &SYS_STAT_VAL);

  // Set CC_CFG to 0x19
  // For optimal performance, these bits should be programmed to 0x19 upon
  // device startup
  uint8_t CC_CFG_REG = 0x19;
  BQ76920_WriteRegister(BMS, CC_CFG, &CC_CFG_REG);

  // Set ADC_EN and TEMP_SEL
  // Enable voltage and temperature ADC readings (also enables OV protection)
  uint8_t SYS_CTRL1_REG = 0x10;
  BQ76920_WriteRegister(BMS, SYS_CTRL1, &SYS_CTRL1_REG);

  // Set CC_EN
  // Coulomb counter continuous operation enable command.
  // Also enables CHG and DSG fets
  uint8_t SYS_CTRL2_REG = 0x43; // Set to 0x43 for CC_EN if no SOC
  BQ76920_WriteRegister(BMS, SYS_CTRL2, &SYS_CTRL2_REG);

  // Read ADCGAIN
  /*
   * The ADCGAIN is a 5 bit value split between two registers.
   * ADCGAIN1 contains bits 4:3 stored in bits 3:2 of the register
   * ADCGAIN2 containing bits 2:0 stored in bits 7:5 of the register
   * ADCGAIN<4:0> is a production-trimmed value for the ADC transfer  function,
   * in units of μV/LSB. The range is 365 μV/LSB to 396 μV/LSB, in steps of
   * 1 μV/LSB, and may be calculated as follows:
   * GAIN = 365 μV/LSB + (ADCGAIN<4:0>in decimal) × (1 μV/LSB)
   */
  uint8_t regData[2] = {0u, 0u}; // declare buffer
  BQ76920_ReadRegister(BMS, ADCGAIN1, &regData[0]);
  BQ76920_ReadRegister(BMS, ADCGAIN2, &regData[1]);
  uint8_t ADCGAIN = (((regData[1] & 0xE0) >> 5) | ((regData[0] & 0x0C) << 1));
  uint16_t GAIN = ADCGAIN + 365;
  BMS->GAIN = GAIN;

  // Read ADCOFFSET
  // ADC offset, stored in 2’s complement format in mV units
  BQ76920_ReadRegister(BMS, ADCOFFSET, &regData[0]);
  int8_t OFFSET = (int8_t)regData[0];
  BMS->OFFSET = OFFSET;

  // Set protect1 regster
  // SCD threshold setting
  uint8_t PROTECT1_REG;
  BQ76920_ReadRegister(BMS, PROTECT1, &PROTECT1_REG);
  // Need to set PROTECT1 register RSNS/bit 7
  PROTECT1_REG = PROTECT1_REG | (SDC_100us_delay << 3);
  PROTECT1_REG = PROTECT1_REG | SCD_Threshold_89mV;
  BQ76920_WriteRegister(BMS, PROTECT1, &PROTECT1_REG);

  // Set protect2 register
  // OCD threshold setting
  uint8_t PROTECT2_REG;
  BQ76920_ReadRegister(BMS, PROTECT2, &PROTECT2_REG);
  PROTECT2_REG = PROTECT2_REG | (ODC_160ms_delay << 5);
  PROTECT2_REG = PROTECT2_REG | (OCD_Threshold_8mV);
  BQ76920_WriteRegister(BMS, PROTECT2, &PROTECT2_REG);

  // Set protect3 register
  uint8_t PROTECT3_REG;
  BQ76920_ReadRegister(BMS, PROTECT3, &PROTECT3_REG);
  PROTECT3_REG = PROTECT3_REG | (UV_Delay_4s << 6);
  PROTECT3_REG = PROTECT3_REG | (OV_Delay_4s << 4);
  BQ76920_WriteRegister(BMS, PROTECT3, &PROTECT3_REG);

  // Set OV_Trip register
  uint16_t OV = grossOV * 1000;
  uint16_t temp =
      (uint16_t)((float)(OV - BMS->OFFSET) / ((float)(BMS->GAIN) / 1000));
  temp = (temp & 0x0ff0) >> 4;
  uint8_t OV_TRIP_FULL = temp & 0xff;
  BQ76920_WriteRegister(BMS, OV_TRIP, &OV_TRIP_FULL);

  // Set UV_Trip register
  uint16_t UV = grossUV * 1000;
  temp = (uint16_t)((float)(UV - BMS->OFFSET) / ((float)(BMS->GAIN) / 1000));
  temp = (temp & 0x0ff0) >> 4;
  uint8_t UV_TRIP_FULL = temp & 0xff;
  BQ76920_WriteRegister(BMS, UV_TRIP, &UV_TRIP_FULL);

  BMS->SOH = 45.0;
  BMS->SOHEnergy = 45.0;
  BMS->SOHCapacity = 45.0;
  BMS->SOHOCV = 45.0;
}

/*
 * @brief Gets the specified voltage of a cell. Note that we filter
 *        for 5 cells since VC3 and VC4 are the same cell internally.
 *
 * @param int cell: cell to read
 * @param BQ76920_t *BMS: BMS instance
 */
float getCellVoltage(BQ76920_t *BMS, int cell) {
  if ((cell == VC1) || (cell == VC2) || (cell == VC3) || (cell == VC4) ||
      (cell == VC5)) {
    uint8_t regData[2] = {0u, 0u};                    // Declare buffer
    BQ76920_ReadRegister(BMS, cell, &regData[0]);     // Read Hi
    BQ76920_ReadRegister(BMS, cell + 1, &regData[1]); // Read Lo
    uint16_t VoltageCellRaw = (((regData[0] & 0x3f) << 8)) | regData[1];
    float VoltageCell = (((float)(BMS->GAIN) / 1000) * ((float)VoltageCellRaw) +
                         (float)(BMS->OFFSET)) /
                        1000;
    // Stored data in struct for balance Cell
    switch (cell) {
    case VC1:
      BMS->Vcell[0] = VoltageCell;
      break;
    case VC2:
      BMS->Vcell[1] = VoltageCell;
      break;
    case VC3:
      BMS->Vcell[2] = VoltageCell;
      break;
    case VC4:
      BMS->Vcell[2] = VoltageCell;
      break;
    case VC5:
      BMS->Vcell[3] = VoltageCell;
      break;
    default:
      break;
    }
    // Return float value of requested cell
    return VoltageCell;
  } else {
    return -1;
  }
}

/*
 * @brief Gets the pack voltage using BAT_LO and BAT_HI register
 *        values.
 *
 * @param BQ76920_t *BMS: BMS instace
 */
float getPackVoltage(BQ76920_t *BMS) {
  uint8_t regData[2] = {0u, 0u}; // Declare buffer
  BQ76920_ReadRegister(BMS, BAT_LO,
                       &regData[0]); // Read data in BAT_LO register
  BQ76920_ReadRegister(BMS, BAT_HI,
                       &regData[1]); // Read data in BAT_HI register
  // Return float value of Vpack
  BMS->Vpack =
      (float)((regData[1] << 8) | regData[0]) * 4 * (BMS->GAIN / 1000000.0f) +
      (4 * (BMS->OFFSET) / 1000);
  return BMS->Vpack;
}

/*
 * @depreciated
 * @brief Gets the pack temperature using thermoresister extrapolation
 *        values.
 *
 * @param BQ76920_t *BMS: BMS instace
 */
float getPackTemperature(BQ76920_t *BMS) {
  // Temperature Data
  uint8_t regData[2] = {0u, 0u};
  BQ76920_ReadRegister(BMS, TS1_LO, &regData[0]);
  BQ76920_ReadRegister(BMS, TS1_HI, &regData[1]);
  uint16_t TS1_ADC = ((regData[1] & 0x3F) << 8) | regData[0];
  float tsVoltage = TS1_ADC * 0.000382;
  float tsResistatnce = (float)tsVoltage / (3.3f - tsVoltage) * 10000.0f;
  float packTemp =
      (float)106 * exp(-0.148f * tsResistatnce / 1000.0f); // refer to graph
  return packTemp; // https://docs.google.com/spreadsheets/d/10ehuFy9L4GOMaThDlQBJ7hixACAE8jFCZWRuXz3E1Tk/edit?usp=sharing
}

/*
 * @brief gets the pack current
 *
 * @param BQ76920_t *BMS BMS instace
 */
float getCurrent(BQ76920_t *BMS) {
  uint8_t regData[2] = {0u, 0u}; // Declare buffer
  BQ76920_ReadRegister(BMS, CC_LO, &regData[0]);
  BQ76920_ReadRegister(BMS, CC_HI, &regData[1]);

  int16_t CurrentRaw = (int16_t)((regData[1] << 8) | regData[0]);

  // Check if CurrentRaw is negative
  if (CurrentRaw & 0x8000) {
    // Perform 2's complement conversion
    CurrentRaw = -(~CurrentRaw + 1);
  }

  if (CurrentRaw == 1 || CurrentRaw == -1) {
    CurrentRaw = 0;
  }

  float Current = (float)CurrentRaw * 8.44; // in uV
  Current = Current / RSENSE;               // in mA

  return Current; // in mA
}

/*
 * @depreciated
 * @brief calculates the state of charge of the pack.
 *        Note, this is the default library Implementation and is
 *        not being implemented in PLRS
 */
float SOCPack(BQ76920_t *BMS, float PackCurrent, float Vpack) {
  // Determine threshold.
  float fullCapacityEnergy =
      grossCapacity * 3600 * 4 * nominalPackV * (BMS->SOH / 100.0f); // in mW
  float fullCapacityCurrent =
      grossCapacity * 3600 * 4 * (BMS->SOH / 100.0f); // in mA

  // Take account for Round Trip Efficiency
  if (PackCurrent > 0) {
    PackCurrent = PackCurrent * ROUND_TRIP_EFFICIENCY;
  }

  // Sensor Reading
  BMS->wattUsage += PackCurrent * Vpack;
  BMS->currentUsage += PackCurrent;

  // Calculation
  BMS->SOCEnergy = (float)((fullCapacityEnergy + BMS->wattUsage) * 100.0f /
                           fullCapacityEnergy);
  BMS->SOCCapacity = (float)((fullCapacityCurrent + BMS->currentUsage) *
                             100.0f / fullCapacityCurrent);

  // Kalman Filter
  KalmanFilter kf_soc;
  kalman_filter_init(
      &kf_soc, BMS->SOCEnergy, 1.0f,
      0.05f); // Tune the initial_estimate_error_cov value based on the system
  float fused_soc = kalman_filter_update(&kf_soc, BMS->SOCCapacity, 0.05f);
  BMS->SOC = fused_soc;

  // Return
  return BMS->SOC;
}

float SOHPack(BQ76920_t *BMS) {
  // Determine threshold.
  int32_t EnergyCapacity = grossCapacity * 3600 * 4 * nominalPackV;
  int32_t AmpereCapacity = grossCapacity * 3600 * 4;
  float FullOCV = netOV;

  // Determine the lowest value to be the new indicator for full Value. For
  // SOHOCV.
  for (int i = 0; i <= 3; i++) {
    if (BMS->Vcell[i] < FullOCV) {
      BMS->smallestV = BMS->Vcell[i];
    }
  }

  // Calculation
  BMS->SOHEnergy = (float)(BMS->wattUsage * 100.0f / EnergyCapacity);
  BMS->SOHCapacity = (float)(BMS->currentUsage * 100.0f / AmpereCapacity);
  BMS->SOHOCV = (float)(BMS->smallestV * 100.0f / FullOCV);

  // Kalman Filter
  KalmanFilter kf_soh;
  kalman_filter_init(
      &kf_soh, BMS->SOHEnergy, 1.0f,
      0.05f); // Tune the initial_estimate_error_cov value based on the system
  float fused_soh = kalman_filter_update(&kf_soh, BMS->SOHCapacity, 0.05f);
  fused_soh = kalman_filter_update(&kf_soh, BMS->SOHOCV, 0.05f);
  BMS->SOH = fused_soh;

  // Reset
  BMS->wattUsage = 0;
  BMS->currentUsage = 0;

  // Return
  return BMS->SOH;
}

void readAlert(BQ76920_t *BMS) {
  uint8_t temp;
  BQ76920_ReadRegister(BMS, SYS_STAT, &temp);
  for (int i = 0; i <= 7; i++) {
    uint8_t tmp = temp;
    BMS->Alert[i] = (tmp >> i) & 1;
  }
}

void EnableBalanceCell(BQ76920_t *BMS, float PackCurrent) {
  if (PackCurrent <= 0.0f) {
    uint8_t notBalancing = 0x00;
    BQ76920_WriteRegister(BMS, CELLBAL1, &notBalancing);
  } else {
    float minVolatage = 100;
    // Iterate over the array and find the maximum difference
    for (int i = 0; i < NUMBER_OF_CELLS; i++) {
      if (BMS->Vcell[i] < minVolatage) {
        minVoltage = BMS->Vcell[i];
      }
    }

    /*
     * Build balancing request mask
     * uint8_t gives an 8 bit mask for the CELLBAL register
     * the first 5 bits correspond to the cell index: ie bit 0 is cell 0
     * A request for balancing to 3 and 4 looks like:
     * 0b00011000
     */
    uint8_t mask = 0x00;
    for (int i = 0; i < NUMBER_OF_CELLS; i++) {
      if (i == 4) {
        continue;
      }
      if ((BMS->Vcell[i] - minVolatage) > balanceThreshold) {
        // request balancing for cell i
        mask |= (1 << i);
      }
    }

    /*
     * Clear balance requests for adjacent cells as per datasheet req
     * ie: if a request for 3 and 4 is in place, we prevent
     * both to be balanced at the same time.
     */
    mask &= ~(mask << 1); // clear conflicts prefer lower index cell
    BQ76920_WriteRegister(BMS, CELLBAL1, &mask);
  }
}

void turnCHGOn(BQ76920_t *BMS) {
  uint8_t temp;
  BQ76920_ReadRegister(BMS, SYS_CTRL2, &temp);
  temp = temp | 1;
  BQ76920_WriteRegister(BMS, SYS_CTRL2, &temp);
}

void turnDSGOn(BQ76920_t *BMS) {
  uint8_t temp;
  BQ76920_ReadRegister(BMS, SYS_CTRL2, &temp);
  temp = temp | 2;
  BQ76920_WriteRegister(BMS, SYS_CTRL2, &temp);
}

void turnCHGOff(BQ76920_t *BMS) {
  uint8_t temp;
  BQ76920_ReadRegister(BMS, SYS_CTRL2, &temp);
  temp = temp & 254;
  BQ76920_WriteRegister(BMS, SYS_CTRL2, &temp);
}

void turnDSGOff(BQ76920_t *BMS) {
  uint8_t temp;
  BQ76920_ReadRegister(BMS, SYS_CTRL2, &temp);
  temp = temp & 253;
  BQ76920_WriteRegister(BMS, SYS_CTRL2, &temp);
}

void CLEAR_SYS_STAT(BQ76920_t *BMS) {
  uint8_t temp = 0xff;
  BQ76920_WriteRegister(BMS, SYS_STAT, &temp);
}

uint8_t getAlert(BQ76920_t *BMS, uint8_t k) { return BMS->Alert[k]; }

uint8_t checkUV(float Vcell[4]) {
  if (Vcell[0] <= netUV || Vcell[1] <= netUV || Vcell[2] <= netUV ||
      Vcell[3] <= netUV) {
    return 1;
  }
  return 0;
}

uint8_t checkNotUV(float Vcell[4], uint8_t UV) {
  if (UV && Vcell[0] >= netUV + thresholdRange &&
      Vcell[1] >= netUV + thresholdRange &&
      Vcell[2] >= netUV + thresholdRange &&
      Vcell[3] >= netUV + thresholdRange) {
    return 1;
  }
  return 0;
}

uint8_t checkOV(float Vcell[4]) {
  if (Vcell[0] >= grossOV || Vcell[1] >= grossOV || Vcell[2] >= grossOV ||
      Vcell[3] >= grossOV) {
    return 1;
  }
  return 0;
}

uint8_t checkNotOV(float Vcell[4], uint8_t OV) {
  if (OV && Vcell[0] <= grossOV - thresholdRange &&
      Vcell[1] <= grossOV - thresholdRange &&
      Vcell[2] <= grossOV - thresholdRange &&
      Vcell[3] <= grossOV - thresholdRange) {
    return 1;
  }
  return 0;
}

// Debug
void justWrite1(BQ76920_t *BMS) { // For Debug
  uint8_t temp = 0xcd;
  BQ76920_WriteRegister(BMS, CC_CFG, &temp);
}

float justGetter1(BQ76920_t *BMS) { // For Debug
  return BMS->SOCEnergy;
}

float justGetter2(BQ76920_t *BMS) { // For Debug
  return BMS->SOCCapacity;
}

float justGetter3(BQ76920_t *BMS) { // For Debug
  return BMS->SOH;
}

float justGetter4(BQ76920_t *BMS) { // For Debug
  return BMS->SOHEnergy;
}

float justGetter5(BQ76920_t *BMS) { // For Debug
  return BMS->SOHCapacity;
}

float justGetter6(BQ76920_t *BMS) { // For Debug
  return BMS->SOHOCV;
}

int32_t justGetter7(BQ76920_t *BMS) { // For Debug
  return BMS->wattUsage;
}

int32_t justGetter8(BQ76920_t *BMS) { // For Debug
  return BMS->currentUsage;
}

uint8_t justRead1(BQ76920_t *BMS) { // For Debug
  uint8_t temp;
  BQ76920_ReadRegister(BMS, CELLBAL1, &temp);
  return temp;
}

uint8_t justRead2(BQ76920_t *BMS) { // For Debug
  uint8_t temp;
  BQ76920_ReadRegister(BMS, SYS_CTRL2, &temp);
  return temp;
}

// Low Level Implementation
void BQ76920_ReadRegister(BQ76920_t *BMS, uint8_t reg, uint8_t *data) {
  // Phase 1: Write register address
  HAL_StatusTypeDef status =
      HAL_I2C_Master_Transmit(BMS->i2cHandle, BQ76920_ADDRESS, &reg, 1, 200);
  if (status != HAL_OK) {
    printf("I2C Write Error: Register 0x%02X, Status: %d\n", reg, status);
    return;
  }

  // Phase 2: Read data
  status =
      HAL_I2C_Master_Receive(BMS->i2cHandle, BQ76920_ADDRESS, data, 1, 200);
  if (status != HAL_OK) {
    printf("I2C Read Error: Register 0x%02X, Status: %d\n", reg, status);
  } else {
    printf("I2C Read Success: Register 0x%02X, Data: 0x%02X\n", reg, *data);
  }
}

void BQ76920_WriteRegister(BQ76920_t *BMS, uint8_t reg, uint8_t *data) {
  HAL_I2C_Mem_Write(BMS->i2cHandle, BQ76920_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                    data, 1, 200);
}
