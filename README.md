# STM32-Based Polyphonic Synthesizer

This project interfaces a standard USB HID keyboard with an STM32 ARM Cortex-M4 microcontroller (STM32 Discovery Board) to create a real-time, 6-voice polyphonic synthesizer capable of low-latency audio generation, dynamic voice allocation, and pattern sequencing. It imitates a set of 12 keys used for an octave on a piano (7 white keys, 5 black keys).

<img width="1060" height="602" alt="image" src="https://github.com/user-attachments/assets/a7d90007-4612-47d5-a525-99b9464a6531" />


## Overview

The system captures USB HID keyboard reports in real time to trigger polyphonic audio notes. Scancodes from keyboard inputs are mapped to musical frequencies, and can be mapped to an octave above while pressing the shift key. A direct digital synthesis (DDS) engine uses a precomputed 1024-point sine wave lookup table (LUT) and 6 independent phase accumulators to synthesize audio, eliminating floating-point calculation overhead in the time-critical interrupt path.

Synthesized voices are mixed, normalized, and written into a 512-sample ping-pong RAM buffer. A DMA (direct memory access) controller streams audio continuously over I2S to an onboard CS43L22 stereo DAC configured via an I2C driver.


<img width="932" height="717" alt="image" src="https://github.com/user-attachments/assets/42cb34f4-80df-4f05-9bab-640b738c6894" />


## Features

- USB Host HID Interface: Utilizes the STM32 host library to manage the keyboard as a primary input peripheral, tracking simultaneous key presses and note release events.
- 6-Voice Polyphony: Dynamically allocates and mixes up to 6 simultaneous keys to fully utilize standard USB HID 6-key rollover reports, featuring voice stealing and when keys are released for seamless note transitions.
- Efficient DDS Engine: Generates smooth audio waveforms using a pre-calculated 1024-entry sine lookup table (LUT) and phase accumulators, minimizing CPU utilization during sample generation.
- I2S + DMA Audio Engine: Streams 44.1 kHz, 16-bit stereo audio using ping-pong double-buffering to deliver glitch-free, continuous playback without stalling the CPU.
- CS43L22 Audio DAC: Converts digital I2S audio streams from the synthesizer engine into analog signals, sending sound through an audio jack to drive an external speaker for playback.

## Tools and Technologies

- STM32CubeIDE, STM32CubeMX
- Languages: C (Embedded C)
- STM32F407VG MCU (STM32 Discovery Board)
- CS43L22 Stereo Audio DAC 
- Peripherals: I2S (Audio Stream), DMA1 (TX Stream), I2C (DAC Control), USB OTG FS (Host Mode)
- Software Libraries: STM32 HAL, STM32 USB Host Library (HID Class)

## Additional Resources

- [Final Report]()
- [Discovery Board User Manual](https://www.st.com/resource/en/user_manual/um1472-discovery-kit-with-stm32f407vg-mcu-stmicroelectronics.pdf)
- [CS43L22 Datasheet](https://statics.cirrus.com/pubs/proDatasheet/CS43L22_F2.pdf)
