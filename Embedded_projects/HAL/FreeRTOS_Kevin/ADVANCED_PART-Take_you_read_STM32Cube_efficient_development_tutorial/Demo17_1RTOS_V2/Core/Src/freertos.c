/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ff.h"
#include "fatfs.h"

#include "lcd.h"
#include "keyled.h"
#include "file_opera.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for TaskMain */
osThreadId_t TaskMainHandle;
const osThreadAttr_t TaskMain_attributes = {
        .name = "TaskMain",
        .stack_size = 1024 * 4,
        .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void App_TaskMain(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* USER CODE BEGIN RTOS_MUTEX */
    /* add mutexes, ... */
    /* USER CODE END RTOS_MUTEX */

    /* USER CODE BEGIN RTOS_SEMAPHORES */
    /* add semaphores, ... */
    /* USER CODE END RTOS_SEMAPHORES */

    /* USER CODE BEGIN RTOS_TIMERS */
    /* start timers, add new ones, ... */
    /* USER CODE END RTOS_TIMERS */

    /* USER CODE BEGIN RTOS_QUEUES */
    /* add queues, ... */
    /* USER CODE END RTOS_QUEUES */

    /* Create the thread(s) */
    /* creation of TaskMain */
    TaskMainHandle = osThreadNew(App_TaskMain, NULL, &TaskMain_attributes);

    /* USER CODE BEGIN RTOS_THREADS */
    /* add threads, ... */
    /* USER CODE END RTOS_THREADS */

    /* USER CODE BEGIN RTOS_EVENTS */
    /* add events, ... */
    /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_App_TaskMain */
/**
  * @brief  Function implementing the TaskMain thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_App_TaskMain */
void App_TaskMain(void *argument) {
    /* USER CODE BEGIN App_TaskMain */
    if (f_mount(&SDFatFS, "0:", 1) == FR_OK) {
        lcd_show_str(10, 10 + 15 * 1, 12, "FatFs is mounted, OK", RED);
    } else {
        lcd_show_str(10, 10 + 15 * 1, 12, "No file system, to format", RED);
    }

    lcd_show_str(10, 10 + 15 * 2, 12, "[1]KeyUp    = Format SD Card", RED);
    lcd_show_str(10, 10 + 15 * 3, 12, "[2]KeyLeft  = Create files", RED);
    lcd_show_str(10, 10 + 15 * 4, 12, "[3]KeyRight = List all entries", RED);
    lcd_show_str(10, 10 + 15 * 5, 12, "[4]KeyDown  = Delete files", RED);
    KEYS waitKey;
    /* Infinite loop */
    for (;;) {
        waitKey = ScanPressedKey(50);
        if (waitKey == KEY_NONE) {
            vTaskDelay(10);
            continue;
        }
        if (waitKey == KEY_UP) {
            lcd_fill(0, 10 + 7 * 15, 239, 319, WHITE);
            DWORD clusterSize = 0;
            BYTE workBuffer[4 * BLOCKSIZE];
            lcd_show_str(10, 10 + 15 * 6, 12, "Formatting (10sec)...", RED);
            if (f_mkfs("0:", FM_FAT32, clusterSize, workBuffer, 4 * BLOCKSIZE) == FR_OK) {
                lcd_show_str(10, 10 + 15 * 7, 12, "Format OK, to reset", RED);
            } else {
                lcd_show_str(10, 10 + 15 * 7, 12, "Format fail, to reset", RED);z
            }
        } else if (waitKey == KEY_LEFT) {
            lcd_fill(0, 10 + 7 * 15, 239, 319, WHITE);
            fatTest_WriteTXTFile("RTOS_readme.txt", 2025, 1, 1);
            fatTest_WriteBinFile("RTOS_ADC1000.dat", 50, 200);
            f_mkdir("0:/RTOS_SubDir");
        } else if (waitKey == KEY_RIGHT) {
            lcd_fill(0, 10 + 7 * 15, 239, 319, WHITE);
            fatTest_ScanDir("0:/");
        } else if (waitKey == KEY_DOWN) {
            lcd_fill(0, 10 + 7 * 15, 239, 319, WHITE);
            fatTest_RemoveAll();
        }
        lcd_show_str(10, 10 + 15 * 15, 12, "Reselect menu item or reset", RED);
        vTaskDelay(500);
    }
    /* USER CODE END App_TaskMain */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

