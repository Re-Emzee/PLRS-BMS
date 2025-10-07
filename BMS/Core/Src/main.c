/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : POLARIS BMS interface. Below is the firmware used to
 *                   collect information of the BMS BQ76920 and the cell
 *                   readings. Data is interfaceed using I2C for the BMS,
 *                   set at 100kHz and 100bits/s The polling rate of battery
 *                   information is set for 1call/hr
 *
 * @author         : Molave Liggayu
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include "main.h"
#include "BQ76920.h"
#include <stdint.h>
#include <stdio.h>

/* Global Variables*/
// #define CELL_COUNT 4
#define DEBUG 1
#define POLL_RATE_MS 3600000
#define SECONDARY_POLL_RATE 600000
#define ALERT_PIN GPIO_PIN_7

/* This section is for library setup and prototypes. Most of this is sourced
from the BQ76920 libary and shouldnt need to be modified. Cell values and
debugging stats are also initialized here.*/
// Library and IO setups
COM_InitTypeDef BspCOMInit;
__IO uint32_t BspButtonState = BUTTON_RELEASED;
I2C_HandleTypeDef hi2c2;
BQ76920_t BMS;
// Cell Data
float Vcell[NUMBER_OF_CELLS];
float Vpack;
float SOC;
float SOH;
// Temperature Data
float Tpack;
// Current Data
float PackCurrent = 0;
// Alert setup
uint8_t CC_READY = 0;
uint8_t DEVICE_XREADY = 0;
uint8_t OVRD_ALERT = 0;
uint8_t UV = 0;
uint8_t OV = 0;
uint8_t SCD = 0;
uint8_t OCD = 0;
uint8_t CHECK_SOH = 1;
uint8_t UPDATE_SOH = 1;
// Buffer data
uint32_t timeTask_30000ms = 0; // Variable to track time for 30000ms task
uint32_t last_tick = 0;        // Used for tracking instance ticks
int32_t DATAWattUsage;
int32_t DATACurrentUsage;
int32_t DATAPackCurrent;
int16_t DATAVcell1;
int16_t DATAVcell2;
int16_t DATAVcell3;
int16_t DATAVcell4;
int16_t DATAVpack;
int16_t DATASOHDebug;
int16_t DATASOHEnergy;
int16_t DATASOHCapacity;
int16_t DATASOHOCV;
int16_t DATASOC;
int16_t DATASOCEnergy;
int16_t DATASOCCapacity;
int8_t buffer[80];
// Debug information
uint8_t CELL_BAL1;
uint8_t SYS_CTRL2_VAL;
float SOHDebug, SOHEnergy, SOHCapacity, SOHOCV, SOCEnergy, SOCCapacity;

/* Private function prototypes */
void SystemClock_Config(void);
static void SystemPower_Config(void);
static void MX_GPIO_Init(void);
static void MX_ICACHE_Init(void);
static void MX_I2C2_Init(void);

/**
 * @brief  The application entry point.
 *         Enter debug mode by setting DEBUG to 1
 *         Polling is set by POLL_RATE_MS and SECONDARY_POLL_RATE
 */
int main(void) {
  /**
   * MCU Configuration. Reset of all peripherals
   * and initializes the Flash interface/Systick.
   */
  HAL_Init();
  SystemPower_Config();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_ICACHE_Init();
  MX_I2C2_Init();

  /* BMS Initialization */
  BMS.i2cHandle = &hi2c2;
  BQ76920_Initialise(&BMS, &hi2c2);

  /* Main Loop */
  while (1) {
    /* Initialization */
    uint32_t current_tick = HAL_GetTick();

    /**
     *  Primary Poll Rate (defualt at hourly)
     *  Cell voltage update
     *  Overall pack voltage readings
     */
    if (current_tick - last_tick >= POLL_RATE_MS || DEBUG) {
      last_tick = current_tick;
      for (int i = 0; i < NUMBER_OF_CELLS; i++) {
        Vcell[i] = getCellVoltage(&BMS, 12 + (2 * i));
      }
      Vpack = getPackVoltage(&BMS);
    }

    /**
     *  Secondary Poll Rate (every 10 min)
     *  Temperature update
     *  Current sense readings
     */
    if (current_tick - last_tick >= SECONDARY_POLL_RATE || DEBUG) {
      Tpack = getPackTemperature(&BMS);
      PackCurrent = getCurrent(&BMS);
    }

    /**
     *  Alert pin check, ignores poll rate.
     */
    if (HAL_GPIO_ReadPin(GPIOB,
                         ALERT_PIN)) { // Read Alert (every 250ms normally).
      readAlert(&BMS);
      if (getAlert(&BMS, 7)) {          // CC_READY.
        PackCurrent = getCurrent(&BMS); // in mA
        /* SOC = SOCPack(&BMS, PackCurrent, Vpack); */
        EnableBalanceCell(&BMS, PackCurrent); // Dynamically enable balancing.
        CC_READY += 1;
      }
      if (getAlert(&BMS, 5)) { // DEVICE_XREADY.
        DEVICE_XREADY += 1;
        HAL_Delay(3000); // Wait 3s.
      }
      if (getAlert(&BMS, 4)) { // OVRD_ALERT.
        OVRD_ALERT += 1;
      }
      if (checkUV(Vcell)) { // UV.
        CHECK_SOH = 0;
        UV += 1;
        turnDSGOff(&BMS);
      } else if (checkNotUV(Vcell, UV)) {
        UV = 0;
        turnDSGOn(&BMS);
      }
      if (checkOV(Vcell)) { // OV.
        OV += 1;

        if (PackCurrent >= 0 && !CHECK_SOH) { // Update SOH every UV.
          SOH = SOHPack(&BMS);
          CHECK_SOH++;
          UPDATE_SOH = 0;
        }

        turnCHGOff(&BMS);
      } else if (checkNotOV(Vcell, OV)) {
        OV = 0;
        turnCHGOn(&BMS);
      }
      if (getAlert(&BMS, 1)) { // SCD.
        SCD += 1;
        turnDSGOff(&BMS);
      }
      if (getAlert(&BMS, 0)) { // OCD.
        OCD += 1;
        turnDSGOff(&BMS);
      }
      if (!(DEVICE_XREADY || OVRD_ALERT || SCD || OCD)) {
        CLEAR_SYS_STAT(&BMS);
      }
    }
    if (PackCurrent < 0.0f && !UV && UPDATE_SOH) {
      CHECK_SOH++;
    }

    /**
     * Debug information. Add alert pin and debug stats to print buffer.
     */
    if (DEBUG) {
      if (current_tick - timeTask_30000ms >= 30000) { // Do every 3s.
        log_data();
        timeTask_30000ms = current_tick; // Reset the timer
      }
      CELL_BAL1 = justRead1(&BMS);
      SYS_CTRL2_VAL = justRead2(&BMS);
      SOCEnergy = justGetter1(&BMS);
      SOCCapacity = justGetter2(&BMS);
      SOHDebug = justGetter3(&BMS);
      SOHEnergy = justGetter4(&BMS);
      SOHCapacity = justGetter5(&BMS);
      SOHOCV = justGetter6(&BMS);
    }
  }
}

/* STM32 configuration*/
/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE4) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_4;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                                RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief Power Configuration
 * @retval None
 */
static void SystemPower_Config(void) {

  /*
   * Disable the internal Pull-Up in Dead Battery pins of UCPD peripheral
   */
  HAL_PWREx_DisableUCPDDeadBattery();

  /*
   * Switch to SMPS regulator instead of LDO
   */
  if (HAL_PWREx_ConfigSupply(PWR_SMPS_SUPPLY) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN PWR */
  /* USER CODE END PWR */
}

/**
 * @brief I2C2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C2_Init(void) {

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x00000E14;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
    Error_Handler();
  }

  /** Configure Analogue filter
   */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK) {
    Error_Handler();
  }

  /** Configure Digital filter
   */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */
}

/**
 * @brief ICACHE Initialization Function
 * @param None
 * @retval None
 */
static void MX_ICACHE_Init(void) {

  /* USER CODE BEGIN ICACHE_Init 0 */

  /* USER CODE END ICACHE_Init 0 */

  /* USER CODE BEGIN ICACHE_Init 1 */

  /* USER CODE END ICACHE_Init 1 */

  /** Enable instruction cache in 1-way (direct mapped cache)
   */
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_ICACHE_Enable() != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN ICACHE_Init 2 */

  /* USER CODE END ICACHE_Init 2 */
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* Data logging for cell usage*/
void log_data() {
  DATAWattUsage = (int32_t)(justGetter7(&BMS));
  if (DATAWattUsage & 0x80000000) {
    // Perform 2's complement conversion
    DATAWattUsage = -(~DATAWattUsage + 1);
  }
  DATACurrentUsage = (int32_t)(justGetter8(&BMS));
  if (DATACurrentUsage & 0x80000000) {
    // Perform 2's complement conversion
    DATACurrentUsage = -(~DATACurrentUsage + 1);
  }
  DATAPackCurrent = (int32_t)(PackCurrent * 100);
  if (DATAPackCurrent & 0x80000000) {
    // Perform 2's complement conversion
    DATAPackCurrent = -(~DATAPackCurrent + 1);
  }
  DATAVpack = (int16_t)(Vpack * 100);
  DATAVcell1 = (int16_t)(Vcell[0] * 100);
  DATAVcell2 = (int16_t)(Vcell[1] * 100);
  DATAVcell3 = (int16_t)(Vcell[2] * 100);
  DATAVcell4 = (int16_t)(Vcell[3] * 100);

  DATASOHDebug = (int16_t)(SOHDebug);
  DATASOHEnergy = (int16_t)(SOHEnergy);
  DATASOHCapacity = (int16_t)(SOHCapacity);
  DATASOHOCV = (int16_t)(SOHOCV);
  DATASOC = (int16_t)(SOC);
  DATASOCEnergy = (int16_t)(SOCEnergy);
  DATASOCCapacity = (int16_t)(SOCCapacity);

  sprintf(buffer,
          "%010ld %010ld %07ld %04d %03d %03d %03d %03d %03d %03d %03d %03d "
          "%03d %03d %03d\n",
          DATAWattUsage, DATACurrentUsage, DATAPackCurrent, DATAVpack,
          DATAVcell1, DATAVcell2, DATAVcell3, DATAVcell4, DATASOHDebug,
          DATASOHEnergy, DATASOHCapacity, DATASOHOCV, DATASOC, DATASOCEnergy,
          DATASOCCapacity);
  // HAL_UART_Transmit(&huart2, buffer, 78, 10);
}

/* Callback and Error Handling*/
/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM17 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM17) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
 * @brief BSP Push Button callback
 * @param Button Specifies the pressed button
 * @retval None
 */
void BSP_PB_Callback(Button_TypeDef Button) {
  if (Button == BUTTON_USER) {
    BspButtonState = BUTTON_PRESSED;
  }
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
