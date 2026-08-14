/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "main.h"
#include "usb_host.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbh_hid.h"
#include "stdio.h"
#include "math.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

#define MAX_VOICES 8

typedef struct{
	uint8_t active; //1 for active, 0 for silent
	uint8_t scancode; //ASCII key
	float frequency; //pitch in Hz
	float phase; ////phase accumulator that tracks how far through the sine wave we are (our position in terms of radians)
} Voice;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

I2S_HandleTypeDef hi2s3;
DMA_HandleTypeDef hdma_spi3_tx;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t last_key_pressed = 0;   // Stores the ASCII char
volatile uint16_t key_count = 0;   // Increments every time a key is detected
volatile uint8_t shift1 = 0;
volatile float sampleFrequency = 44100.0f;
volatile uint16_t Device_Address = 0x94;

Voice voices[MAX_VOICES]; //pre-allocated fixed array for tracking active notes

#define BUFFER_SIZE 512
int16_t audioBuffer[BUFFER_SIZE]; //16-bit audio output RAM buffer read continuously by DMA to feed the DAC/I2S

#define LUT_SIZE 1024
float sine_lut[LUT_SIZE]; //Pre-computed sine values (-1.0f to +1.0f) to eliminate expensive sinf() math

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2S3_Init(void);
void MX_USB_HOST_Process(void);

/* USER CODE BEGIN PFP */

//function used to map a frequency to a key based on its scancode and if the shift key was pressed (for higher octave)

float Calculate_Frequency(uint8_t scancode, uint8_t shift) {

	uint8_t midi = 0;

	switch(scancode) {
	        // Lower Row / White Keys (USB HID Scancodes)
	        case 0x1D: midi = 60; break; // Z -> C4
	        case 0x1B: midi = 62; break; // X -> D4
	        case 0x06: midi = 64; break; // C -> E4
	        case 0x19: midi = 65; break; // V -> F4
	        case 0x05: midi = 67; break; // B -> G4
	        case 0x11: midi = 69; break; // N -> A4
	        case 0x10: midi = 71; break; // M -> B4

	        // Upper Row / Black Keys (USB HID Scancodes)
	        case 0x16: midi = 61; break; // S -> C#4
	        case 0x07: midi = 63; break; // D -> D#4
	        case 0x0A: midi = 66; break; // G -> F#4
	        case 0x0B: midi = 68; break; // H -> G#4
	        case 0x0D: midi = 70; break; // J -> A#4

	        default: return 0.0f; // Not a synth key
	    }

	if (midi == 0) return 0.0f; // Don't calculate if no valid note was mapped

	float freq = (440.0f * powf(2.0f, ((float)midi - 69.0f)/12.0f));

	if (shift){ //if left shift or right shift is pressed
		freq *= 2.0;
	}

	return freq;

}

//initialize look up table
//Pre-calculates one full cycle (0 to 2pi) of a sine wave into RAM.

void Init_Sine_LUT(void) {
    for (int i = 0; i < LUT_SIZE; i++) { // Map index 'i' (0 to 1023) to a point on the unit circle (0 to 2*PI radians)
        sine_lut[i] = sinf((2.0f * (float)M_PI * (float)i) / (float)LUT_SIZE); //Calculate and store sine amplitude (-1.0f to +1.0f) into the lookup table
    }
}

// function for handling multiple voices
// Generates a single mixed 16-bit audio sample from all active voices

int16_t mixed_sample(void){

	float mixed_wave = 0.0f; //Accumulator for summing wave amplitudes
	uint8_t active_count = 0; //tracks how many notes are active

	for (int i = 0; i < MAX_VOICES; i++){
		if (voices[i].active){
			float step = (voices[i].frequency * (float)LUT_SIZE) / sampleFrequency; //calculates how far along we are on wave per sample, converts it to how far we are in LUT array by multiplying by 1024
			voices[i].phase += step; //add step to update phase position

			if (voices[i].phase >= (float)LUT_SIZE){ //if reach end of wave, wrap back around and reset oscillator
				voices[i].phase -= (float)LUT_SIZE;
			}

			uint16_t index = (uint16_t)voices[i].phase; //converts current phase to integer
			mixed_wave += sine_lut[index]; //fetches precalculated sine amplitude from LUT and adds
			active_count++;
		}
	}

	if (active_count == 0) return 0; //if no notes are being played, return 0

	mixed_wave = (mixed_wave / (float)active_count); //averages combined signal to stay in range of -1.0 to 1.0

	return (int16_t)(mixed_wave * 32767.0f); //converts to 16 bit integer I2S value that the DAC reads


}



/* USER CODE END  */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

char buffer[100]; // Global array to store strings before sending them to the PC, temporary memory space

void USBH_HID_EventCallback(USBH_HandleTypeDef *phost){


	// Check if the connected USB device is actually a keyboard (ignores other USB devices)
	if (USBH_HID_GetDeviceType(phost) == HID_KEYBOARD){

		// Fetch the current state of the keyboard (which keys are down, esp modifiers like shift, ctrl, alt)
		HID_KEYBD_Info_TypeDef* Keyboard_Info; //create pointer to keyboard data structure]

		//use library command to get current state of the keyboard, like what keys are pressed, accounts for modifiers such as ctrl, alt, shift
		Keyboard_Info = USBH_HID_GetKeybdInfo(phost);

		// Convert the first detected scancode into a standard ASCII character (e.g., 0x04 -> 'a')
		char key = USBH_HID_GetASCIICode(Keyboard_Info);

		if (Keyboard_Info -> lshift || Keyboard_Info -> rshift){
			shift1 = 1;
		}
		else
			shift1 = 0;

		//deactivate voices who's keys are no longer being pressed

		for (int i = 0; i < MAX_VOICES; i++) {
			if (voices[i].active) {
				int still_pressed = 0;
				for (int k = 0; k < 6; k++) {
					if (Keyboard_Info->keys[k] == voices[i].scancode) { //check if key is still being pressed
						still_pressed = 1;
						break;
					}
				}
				if (!still_pressed) {
					voices[i].active = 0; // Key released!
		                }
		            }
		        }

		       //Allocate new voices for currently pressed keys

		        for (int k = 0; k < 6; k++) {
		            uint8_t sc = Keyboard_Info->keys[k]; //maps the scancode retrieved in keys array of USB host library to a temp variable
		            if (sc == 0) continue;

		            float freq = Calculate_Frequency(sc, shift1);
		            if (freq > 0.0f) {

		                // Check if key is already playing
		                int already_playing = 0;
		                for (int i = 0; i < MAX_VOICES; i++) {
		                    if (voices[i].active && voices[i].scancode == sc) {
		                        already_playing = 1;
		                        voices[i].frequency = freq; // Update pitch if shift state changed
		                        break;
		                    }
		                }

		                // If new key, find an unused voice slot
		                if (!already_playing) {
		                    for (int i = 0; i < MAX_VOICES; i++) {
		                        if (!voices[i].active) {
		                            voices[i].scancode = sc;
		                            voices[i].frequency = freq;
		                            voices[i].phase = 0.0f; // Reset phase accumulator
		                            voices[i].active = 1;
		                            break;
		                        }
		                    }
		                }
		            }
		        }


			last_key_pressed = key; // Store the character
		    key_count++;            // Increment the counter so we know a hit occurred (live expressions)
		    // Format a string with the detected key to make it readable for humans
		    int len = sprintf(buffer, "Key Pressed = %c\n", key);

		   // Physically send the string out through the UART2 pins to your Serial Monitor
		    // 1000 is the timeout in milliseconds; if it takes longer than 1s to send, it gives up.
//		    HAL_UART_Transmit(&huart2, (uint8_t*)buffer, len, 1000);
		}
	}

void DAC_PowerUp(void){

	  HAL_GPIO_WritePin(RESET_LOW_GPIO_Port, RESET_LOW_Pin, GPIO_PIN_RESET); //power down first
	  HAL_Delay(10);
	  HAL_GPIO_WritePin(RESET_LOW_GPIO_Port, RESET_LOW_Pin, GPIO_PIN_SET); //power up
	  HAL_Delay(10);


  ////need to transmit to DAC for initialization and configuration

	  uint8_t i2c_data[][2] = {
			  {0x02, 0x01}, //power control 1 register

			  //need desired register settings here (probably for audio and other stuff, need to look at those registers
			  {0x05, 0x81}, //clocking control 1
			  {0x06, 0x07}, //interface control 1
			  {0x0A, 0x00}, //analog zero cross and soft ramp settings
			  {0x0D, 0x60}, //playback control 1
			  {0x0F, 0x00}, //playback control 2
			  {0x1A, 0x00}, //PCMA Vol
			  {0x1B, 0x00}, //PCMB Vol
			  {0x20, 0x00}, //Master A Vol
			  {0x21, 0x00}, //Master B Vol
			  {0x22, 0x00}, //Headphone A Vol
			  {0x23, 0x00}, //Headphone B Vol
			  {0x24, 0xFF}, //Speaker A Vol
			  {0x25, 0xFF}, //Speaker B Vol
			  {0x26, 0x00}, //PCM channel swap
			  {0x27, 0x00}, //limiter control 1
			  {0x28, 0xFF}, //limiter control 2
			  {0x29, 0x00}, //limiter attack rate
			  {0x34, 0xF0}, //charge pump frequency



			  {0x00, 0x99}, //initialization registers
			  {0x47, 0x80},
			  {0x32, 0xBB},
			  {0x32, 0x3B},
			  {0x00, 0x00},

	  };


	  for (int i = 0; i < (sizeof(i2c_data) / sizeof(i2c_data[0])); i++) {
		  HAL_I2C_Master_Transmit(&hi2c1, Device_Address, i2c_data[i], 2, HAL_MAX_DELAY); //transmit data to DAC
	  }

	  //apply Mclk of 11.2896 here after
	  HAL_I2S_Transmit_DMA(&hi2s3, (uint16_t*)audioBuffer, 512); //starts I2S peripheral and DMA to continuously send I2S data from audioBuffer to DAC (partitioned into ping pong buffering)


	  uint8_t wake_up[][2] = {{0x02, 0x9E}};
	  HAL_I2C_Master_Transmit(&hi2c1, Device_Address, wake_up[0], 2, HAL_MAX_DELAY); //specifically tells the power control to turn on DAC output and unmute


  }

// power down

  void DAC_PowerDown(void){


	  uint8_t muteOutputs[][2] = {{0x04, 0xFF}}; // Register 0x04, Value 0xAF
	  HAL_I2C_Master_Transmit(&hi2c1, Device_Address, muteOutputs[0], 2, HAL_MAX_DELAY);

	  uint8_t disableTransitions[][2] = {
			  {0x0A, 0x00},
			  {0x0E, 0x00},
			  {0x02, 0x9F}
	  }; // Register 0x0A, Value 0x00
	  for (int i = 0; i < 3; i++) {
		  HAL_I2C_Master_Transmit(&hi2c1, Device_Address, disableTransitions[i], 2, HAL_MAX_DELAY);
	  }

	  HAL_Delay(10);

	  HAL_I2S_DMAStop(&hi2s3);

	  HAL_GPIO_WritePin(RESET_LOW_GPIO_Port, RESET_LOW_Pin, GPIO_PIN_RESET); //power down first

  }

  void HAL_I2S_TxHalfCpltCallback(I2S_HandleTypeDef *hi2s) { //understand weak functoin declarations and why we reused the function here
      for (int i = 0; i < BUFFER_SIZE / 2; i += 2) {
          int16_t sample = mixed_sample();
          audioBuffer[i]   = sample; // Left Channel
          audioBuffer[i+1] = sample; // Right Channel
      }
  }

  void HAL_I2S_TxCpltCallback(I2S_HandleTypeDef *hi2s) {
      for (int i = BUFFER_SIZE / 2; i < BUFFER_SIZE; i += 2) {
          int16_t sample = mixed_sample();
          audioBuffer[i]   = sample; // Left
          audioBuffer[i+1] = sample; // Right
      }
  }


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_USB_HOST_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  /* USER CODE BEGIN 2 */

  Init_Sine_LUT();

  for (int i = 0; i < MAX_VOICES; i++){
	  voices[i].active = 0;
	  voices[i].scancode = 0;
	  voices[i].frequency = 0.0f;
	  voices[i].phase = 0.0f;
  }




  // zero out the buffer incase of any random static noise
  for (int i = 0; i < BUFFER_SIZE; i++) {
        audioBuffer[i] = 0;
    }

//power up sequence

  HAL_GPIO_WritePin(USB_POWER_LOW_GPIO_Port, USB_POWER_LOW_Pin, GPIO_PIN_RESET); //set PC0 pin low so that VBUS (power to USB) is on

  DAC_PowerUp();



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    MX_USB_HOST_Process();

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
   DAC_PowerDown();
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2S3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S3_Init(void)
{

  /* USER CODE BEGIN I2S3_Init 0 */

  /* USER CODE END I2S3_Init 0 */

  /* USER CODE BEGIN I2S3_Init 1 */

  /* USER CODE END I2S3_Init 1 */
  hi2s3.Instance = SPI3;
  hi2s3.Init.Mode = I2S_MODE_MASTER_TX;
  hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s3.Init.DataFormat = I2S_DATAFORMAT_16B;
  hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
  hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_44K;
  hi2s3.Init.CPOL = I2S_CPOL_LOW;
  hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S3_Init 2 */

  /* USER CODE END I2S3_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_POWER_LOW_GPIO_Port, USB_POWER_LOW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15
                          |RESET_LOW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USB_POWER_LOW_Pin */
  GPIO_InitStruct.Pin = USB_POWER_LOW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_POWER_LOW_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PD12 PD13 PD14 PD15
                           RESET_LOW_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15
                          |RESET_LOW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
