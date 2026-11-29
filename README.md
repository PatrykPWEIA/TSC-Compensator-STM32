# TSC-Compensator-STM32
Laboratory demonstrator of a 3-step SVC-TSC reactive power compensator (24 V AC) based on STM32 Nucleo-F401RE, including a MATLAB/Simulink verification model.

This repository contains the microcontroller firmware, simulation model, and experimental measurement datasets for a laboratory demonstrator of an automatic **SVC-TSC** (*Static Var Compensator – Thyristor Switched Capacitor*) reactive power compensator, developed as part of an Engineering B.Sc. Thesis.

The system operates at a safe low voltage of **24 V AC (50 Hz)** and performs discrete, 3-step reactive power compensation of a variable inductive motor load while strictly preventing capacitive overcompensation.

---

## Repository Structure

```text
├── stm32/                       # STM32CubeIDE firmware project for STM32F401RE
│   ├── Core/
│   │   ├── Inc/                 # Header files (.h)
│   │   └── Src/                 # Control algorithm & ADC acquisition source code (main.c)
│   ├── KMB.ioc                  # Peripheral and clock configuration (STM32CubeMX)
│   └── STM32F401RETX_FLASH.ld   # Linker script
├── matlab_simulink/             # Verification model and analysis scripts in MATLAB/Simulink
│   └── sprawdzenie_KMB.slx      # Circuit model (Simscape Electrical) with embedded C code block
├── measurements/                # Experimental measurement logs (.csv) from the physical testbench
└── README.md
