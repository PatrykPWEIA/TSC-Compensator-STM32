/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - Kompensator mocy biernej SVC-TSC
  *                   (pętla zamknięta ADC 1 kHz, zakres stopni k = 0..7,
  *                    czas podtrzymania MIN_HOLD_MS i wygaszanie przełączeń)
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>   // sqrtf(), fabsf(), sinf(), cosf()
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
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

// ============================================================================
// 1. POLARYZACJA PRZEKAŹNIKÓW I TRIAKÓW
// ============================================================================
// Moduł przekaźników 5V Active LOW sterowany w trybie Open-Drain (PC2, PC3)
#define RELAY_ACTIVE_LOW  1

#if (RELAY_ACTIVE_LOW == 1)
  #define RELAY_ON   GPIO_PIN_RESET
  #define RELAY_OFF  GPIO_PIN_SET
#else
  #define RELAY_ON   GPIO_PIN_SET
  #define RELAY_OFF  GPIO_PIN_RESET
#endif

#define TRIAC_ON   GPIO_PIN_SET
#define TRIAC_OFF  GPIO_PIN_RESET

// ============================================================================
// 2. PRÓBKOWANIE SYNCHRONICZNE NA HAL_GetTick() (1 kHz = 20 próbek / okres 50 Hz)
// ============================================================================
#define SAMPLES_PER_PERIOD     20U           // 20 ms przy T_s = 1 ms (f_s = 1 kHz)
#define QUARTER_PERIOD_SAMPLES 5U            // T/4 = 5 ms (przesunięcie 90 deg dla Q)
#define SAMPLES_COUNT          40U           // 2 pełne okresy sieci = dokładnie 40 ms

#define ADC_MAX_VAL            4095.0f
#define VREF                   3.3f
#define TWO_PI                 6.283185307f
#define TWO_PI_F               314.159265f   // 2 * pi * 50 Hz

// Czasy regulacji, podtrzymania stopnia i długość sekwencji testowej
#define COMPENSATOR_PERIOD_MS  80U           // Decyzja regulatora co 80 ms (2 pełne okna ADC)
#define MIN_HOLD_MS            250U          // Minimalny czas podtrzymania stopnia po przełączeniu
#define STEP_TIME_SCALE        1U            // 1U = cykl 42 s (5s/krok), 2U = cykl 84 s (10s/krok)

// Zabezpieczenie STOP przy trwałym zaniku obciążenia (0U podczas testu cyklicznego z pauzami)
#define STOP_GRACE_MS          2000U
#define STOP_CONFIRM_COUNT     5U
#define ENABLE_LOW_Q_STOP      0U

// Pojemności trzech stopni baterii TSC w mikrofaradach [uF]
#define C1_UF           4.0f                 // Stopień 1 -> PC9 (TRIAC_1) [uF]
#define C2_UF           10.0f                // Stopień 2 -> PC8 (TRIAC_2) [uF]
#define C3_UF           20.0f                // Stopień 3 -> PC6 (TRIAC_3) [uF]

// Progi decyzyjne regulatora (cel: utrzymanie dodatniego zapasu indukcyjnego w sieci)
#define Q_DEADBAND_IND  0.35f  // Próg zatrzymania przy zaniku obciążenia [var]
#define Q_RESERVE       0.35f  // Minimalny zapas indukcyjny w sieci (0.25..0.50 var)
#define Q_HYST_UP       0.10f  // Próg wejścia w górę: Q_C(k) + 0.45 var <= Q_0
#define Q_HYST_DOWN     0.20f  // Próg zejścia w dół:  Q_0 < Q_C(k) + 0.15 var
#define Q_CAP_LIMIT    -0.15f  // Natychmiastowy zrzut przy wykryciu Q pojemnościowej [var]
#define P_IDLE_OFF      0.60f  // Brak aktywnego obciążenia (P < 0.6 W) -> natychmiast k = 0


// Progi odcięcia szumu na biegu jałowym (dla czystego cos_phi i THD_I)
#define S_MIN_COSPHI    0.50f                // Poniżej 0.50 VA cos_phi = 1.0 (brak obciążenia)
#define I1_MIN_THD      0.06f                // Poniżej 60 mA THD_I = 0% (szum kwantyzacji ACS712)

// ============================================================================
// KALIBRACJA TORÓW POMIAROWYCH
// ============================================================================
float U_SCALE        = 560.0f;               // Skalibrowane pod ~24.4 V RMS z multimetru
float I_SCALE        = 5.4054f;              // ACS712-05B: 1 / 0.185 V/A = 5.4054 A/V
float CURRENT_SIGN   = 1.0f;                 // 1.0f lub -1.0f (P_active przy silnikach > 0)
float PQ_EMA_ALPHA   = 0.50f;                // Wygładzanie wykładnicze P i Q

// ============================================================================
// 3. ZMIENNE GLOBALNE DO WYKRESÓW W STM32CUBEMONITOR
// ============================================================================
// A) Wielkości Z KOMPENSATOREM (rzeczywiste, mierzone z PA0 i PA1)
float U_rms      = 0.0f;  // Napięcie skuteczne sieci [V]
float I_rms      = 0.0f;  // Prąd skuteczny sieci Z KOMPENSATOREM [A]
float P_active   = 0.0f;  // Moc czynna P [W]
float Q_reactive = 0.0f;  // Moc bierna ZE ZNAKIEM w sieci Z KOMPENSATOREM [var]
float S_apparent = 0.0f;  // Moc pozorna S Z KOMPENSATOREM [VA]
float cos_phi    = 1.0f;  // Współczynnik mocy cos(fi) Z KOMPENSATOREM [-]

// B) Wielkości estymowane BEZ KOMPENSATORA (wyliczone z Q_0 = Q_sieci + Q_C)
float Q_uncompensated       = 0.0f;  // Estymowana moc bierna obciążenia Q_0 [var]
float cos_phi_uncompensated = 1.0f;  // Estymowany cos(fi) BEZ kompensatora [-]
float I_rms_uncompensated   = 0.0f;  // Estymowany prąd BEZ kompensatora [A]
float Q_capacitors          = 0.0f;  // Moc bierna załączonej baterii Q_C(k) [var]
float C_active_uF           = 0.0f;  // Aktualnie załączona pojemność [uF]

// C) Stany stopni i przekaźników
uint8_t current_cap_stage = 0; // Załączony stopień kondensatorów (0..7)
uint8_t triac_1_state     = 0; // Stan triaka T1 (0 lub 1)
uint8_t triac_2_state     = 0; // Stan triaka T2 (0 lub 1)
uint8_t triac_3_state     = 0; // Stan triaka T3 (0 lub 1)
uint8_t motor_1_state     = 0; // Stan przekaźnika Silnika 1 (tylko sekwencja testowa)
uint8_t motor_2_state     = 0; // Stan przekaźnika Silnika 2 (tylko sekwencja testowa)

// D) Jakość zasilania (rzeczywiste THD prądu z DFT) i rzeczywista energia
float THD_I                 = 0.0f;  // Rzeczywiste THD prądu [%] (tw. Parsevala)
float Active_Energy_Wh      = 0.0f;  // Rzeczywista energia czynna [Wh]
float Reactive_Energy_Varh  = 0.0f;  // Rzeczywista energia bierna [varh]
uint32_t last_energy_tick   = 0;

// E) Diagnostyka ADC i pętli
uint32_t meas_counter   = 0;
uint16_t adc_u_min      = 4095, adc_u_max = 0;
uint16_t adc_i_min      = 4095, adc_i_max = 0;
uint8_t  system_stopped = 0;

// ============================================================================
// 4. BUFORY PRÓBKOWANIA I ZEGARY SYSTEMOWE
// ============================================================================
static uint16_t u_buf[SAMPLES_COUNT];
static uint16_t i_buf[SAMPLES_COUNT];
static float    cos_lut[SAMPLES_PER_PERIOD];
static float    sin_lut[SAMPLES_PER_PERIOD];

static uint8_t  sample_idx     = 0;
static uint8_t  meas_ready     = 0;
static uint8_t  low_q_counter  = 0;
static uint32_t last_sample_ms = 0;

static uint8_t  settle_windows = 0;  // Liczba okien 40 ms pomijanych po przełączeniu
static uint8_t  reset_ema_next = 0;  // Natychmiastowy reset filtru EMA po zmianie stopnia
static uint32_t last_switch_ms = 0;  // Czas ostatniego przełączenia stopnia

uint8_t  motor_step        = 0;
uint8_t  completed_cycles  = 0;
uint32_t motor_timer       = 0;
uint32_t compensator_timer = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void Init_DFT_LUT(void)
{
    for (uint32_t n = 0; n < SAMPLES_PER_PERIOD; n++)
    {
        float angle = (TWO_PI * (float)n) / (float)SAMPLES_PER_PERIOD;
        cos_lut[n] = cosf(angle);
        sin_lut[n] = sinf(angle);
    }
}

static uint16_t Read_ADC_Single(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 2);
    uint16_t val = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
}

uint16_t Read_ADC_Channel(uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = channel;
    sConfig.Rank         = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    // Pusty odczyt po przełączeniu multipleksera ADC (eliminuje przesłuch PA0 <-> PA1)
    (void)Read_ADC_Single();

    // 3 szybkie odczyty + mediana (wycina szpilki zakłóceń bez opóźnienia fazy)
    uint16_t a = Read_ADC_Single();
    uint16_t b = Read_ADC_Single();
    uint16_t c = Read_ADC_Single();

    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }

    return b;
}

void Set_Capacitor_Bank(uint8_t stage)
{
    if (stage > 7) stage = 7;
    current_cap_stage = stage;

    triac_1_state = (stage & 0x01) ? 1 : 0;
    triac_2_state = (stage & 0x02) ? 1 : 0;
    triac_3_state = (stage & 0x04) ? 1 : 0;

    // Stopień 1 (C1_UF) -> PC9 (TRIAC_1)
    HAL_GPIO_WritePin(TRIAC_1_GPIO_Port, TRIAC_1_Pin, triac_1_state ? TRIAC_ON : TRIAC_OFF);
    // Stopień 2 (C2_UF) -> PC8 (TRIAC_2)
    HAL_GPIO_WritePin(TRIAC_2_GPIO_Port, TRIAC_2_Pin, triac_2_state ? TRIAC_ON : TRIAC_OFF);
    // Stopień 3 (C3_UF) -> PC6 (TRIAC_3)
    HAL_GPIO_WritePin(TRIAC_3_GPIO_Port, TRIAC_3_Pin, triac_3_state ? TRIAC_ON : TRIAC_OFF);

    // Aktualnie załączona pojemność wypadkowa [uF]
    C_active_uF = ((float)triac_1_state * C1_UF) +
                  ((float)triac_2_state * C2_UF) +
                  ((float)triac_3_state * C3_UF);
}

/* Przetwarzanie pełnego okna 40 próbek (2 okresy sieci 50 Hz = 40 ms) */
static void Compute_Power_Parameters(void)
{
    // Odrzucenie okna ze stanem przejściowym po przełączeniu triaków
    if (settle_windows > 0U)
    {
        settle_windows--;
        last_energy_tick = HAL_GetTick();
        return;
    }

    float u_ac[SAMPLES_COUNT];
    float i_ac[SAMPLES_COUNT];

    float sum_u_raw = 0.0f;
    float sum_i_raw = 0.0f;
    uint16_t u_min = 4095, u_max = 0;
    uint16_t i_min = 4095, i_max = 0;

    // 1. Wyznaczenie składowych stałych (offsetów) oraz skrajnych wartości ADC
    for (uint32_t n = 0; n < SAMPLES_COUNT; n++)
    {
        uint16_t ur = u_buf[n];
        uint16_t ir = i_buf[n];

        sum_u_raw += (float)ur;
        sum_i_raw += (float)ir;

        if (ur < u_min) u_min = ur;
        if (ur > u_max) u_max = ur;
        if (ir < i_min) i_min = ir;
        if (ir > i_max) i_max = ir;
    }
    adc_u_min = u_min; adc_u_max = u_max;
    adc_i_min = i_min; adc_i_max = i_max;

    const float u_offset = sum_u_raw / (float)SAMPLES_COUNT;
    const float i_offset = sum_i_raw / (float)SAMPLES_COUNT;
    const float k_u      = (VREF / ADC_MAX_VAL) * U_SCALE;
    const float k_i      = (VREF / ADC_MAX_VAL) * I_SCALE * CURRENT_SIGN;

    // 2. Odjęcie offsetu, wyznaczenie U_rms, I_rms, P oraz 1. harmonicznej prądu (DFT)
    float sum_u2 = 0.0f;
    float sum_i2 = 0.0f;
    float sum_p  = 0.0f;
    float a1     = 0.0f;
    float b1     = 0.0f;

    for (uint32_t n = 0; n < SAMPLES_COUNT; n++)
    {
        float u = ((float)u_buf[n] - u_offset) * k_u;
        float i = ((float)i_buf[n] - i_offset) * k_i;

        u_ac[n] = u;
        i_ac[n] = i;

        sum_u2 += (u * u);
        sum_i2 += (i * i);
        sum_p  += (u * i);

        uint32_t lut_idx = n % SAMPLES_PER_PERIOD;
        a1 += i * cos_lut[lut_idx];
        b1 += i * sin_lut[lut_idx];
    }

    // 3. Moc bierna ZE ZNAKIEM przez opóźnienie napięcia o T/4 (5 próbek = 5 ms)
    //    Indukcyjna -> Q_inst > 0 | Pojemnościowa -> Q_inst < 0
    float sum_q = 0.0f;
    for (uint32_t n = 0; n < SAMPLES_COUNT; n++)
    {
        uint32_t n_del = (n + SAMPLES_COUNT - QUARTER_PERIOD_SAMPLES) % SAMPLES_COUNT;
        sum_q += u_ac[n_del] * i_ac[n];
    }

    const float inv_N  = 1.0f / (float)SAMPLES_COUNT;
    const float u_inst = sqrtf(sum_u2 * inv_N);
    const float i_inst = sqrtf(sum_i2 * inv_N);
    const float p_inst = sum_p * inv_N;
    const float q_inst = sum_q * inv_N;

    // 4. Wygładzanie wykładnicze pomiarów (z natychmiastowym dopasowaniem po przełączeniu)
    if (!meas_ready || reset_ema_next)
    {
        U_rms          = u_inst;
        I_rms          = i_inst;
        P_active       = p_inst;
        Q_reactive     = q_inst;
        meas_ready     = 1;
        reset_ema_next = 0;
    }
    else
    {
        const float a = PQ_EMA_ALPHA;
        U_rms      = (a * u_inst) + ((1.0f - a) * U_rms);
        I_rms      = (a * i_inst) + ((1.0f - a) * I_rms);
        P_active   = (a * p_inst) + ((1.0f - a) * P_active);
        Q_reactive = (a * q_inst) + ((1.0f - a) * Q_reactive);
    }

    // 5. Moc pozorna i współczynnik mocy PO KOMPENSACJI (z odcięciem szumu jałowego)
    S_apparent = sqrtf((P_active * P_active) + (Q_reactive * Q_reactive));
    if (S_apparent > S_MIN_COSPHI)
    {
        float c = fabsf(P_active) / S_apparent;
        cos_phi = (c > 1.0f) ? 1.0f : c;
    }
    else
    {
        cos_phi = 1.0f;
    }

    // 6. Estymacja mocy biernej samego obciążenia: Q_0 = Q_sieci + Q_C(k)
    Q_capacitors    = TWO_PI_F * (U_rms * U_rms) * (C_active_uF * 1.0e-6f);
    Q_uncompensated = Q_reactive + Q_capacitors;

    float s_uncomp      = sqrtf((P_active * P_active) + (Q_uncompensated * Q_uncompensated));
    I_rms_uncompensated = (U_rms > 1.0f) ? (s_uncomp / U_rms) : 0.0f;
    if (s_uncomp > S_MIN_COSPHI)
    {
        float cu = fabsf(P_active) / s_uncomp;
        cos_phi_uncompensated = (cu > 1.0f) ? 1.0f : cu;
    }
    else
    {
        cos_phi_uncompensated = 1.0f;
    }

    // 7. Rzeczywiste THD prądu [%] z twierdzenia Parsevala (odcięte dla prądów szumu < 60 mA)
    const float scale_dft = 2.0f * inv_N;
    a1 *= scale_dft;
    b1 *= scale_dft;
    const float i1_rms = sqrtf(0.5f * ((a1 * a1) + (b1 * b1)));

    if (i1_rms > I1_MIN_THD)
    {
        float i_harm_sq = (i_inst * i_inst) - (i1_rms * i1_rms);
        THD_I = (i_harm_sq > 0.0f) ? (sqrtf(i_harm_sq) / i1_rms * 100.0f) : 0.0f;
    }
    else
    {
        THD_I = 0.0f;
    }

    // 8. Rzeczywiste całkowanie energii czynnej [Wh] i biernej [varh]
    uint32_t current_tick = HAL_GetTick();
    float dt_sec = (float)(current_tick - last_energy_tick) / 1000.0f;
    if (!system_stopped && dt_sec > 0.0f && dt_sec < 2.0f)
    {
        float dt_hours = dt_sec / 3600.0f;
        Active_Energy_Wh     += fabsf(P_active)   * dt_hours;
        Reactive_Energy_Varh += fabsf(Q_reactive) * dt_hours;
    }
    last_energy_tick = current_tick;

    // 9. Zliczanie kolejnych okien poniżej progu zatrzymania Q_0 < Q_DEADBAND_IND
    if (Q_uncompensated < Q_DEADBAND_IND)
    {
        if (low_q_counter < 255U) low_q_counter++;
    }
    else
    {
        low_q_counter = 0;
    }

    meas_counter++;
}

/* ============================================================================
 * AUTONOMICZNY REGULATOR MOCY BIERNEJ (k = 0..7, ZERO PRZEKOMPENSOWANIA)
 * Steruje wyłącznie na podstawie zmierzonego U_rms, Q_reactive oraz Q_0
 * ============================================================================ */
void Auto_Compensate_Reactive_Power(void)
{
    if (!meas_ready || system_stopped || (settle_windows > 0U)) return;

    static const float C_STAGES_UF[8] = {
        0.0f, C1_UF, C2_UF, C1_UF + C2_UF,
        C3_UF, C1_UF + C3_UF, C2_UF + C3_UF, C1_UF + C2_UF + C3_UF
    };

    const uint32_t now = HAL_GetTick();

    // 1. Natychmiastowe odłączenie baterii po wyłączeniu obciążenia (P < 0.60 W)
    if (fabsf(P_active) < P_IDLE_OFF)
    {
        if (current_cap_stage != 0)
        {
            Set_Capacitor_Bank(0);
            last_switch_ms = now;
            sample_idx     = 0;
            settle_windows = 1U;
            reset_ema_next = 1U;
        }
        return;
    }

    const uint8_t hold_elapsed  = ((now - last_switch_ms) >= MIN_HOLD_MS) ? 1U : 0U;
    const uint8_t cap_emergency = (Q_reactive < Q_CAP_LIMIT) ? 1U : 0U;

    if (!hold_elapsed && !cap_emergency) return;

    const float k_qc = TWO_PI_F * (U_rms * U_rms) * 1.0e-6f;
    uint8_t next_k   = current_cap_stage;

    // 2. Przejście W GÓRĘ: pozostawia min. (Q_RESERVE + Q_HYST_UP) = 0.45 var zapasu
    uint8_t up_k = current_cap_stage;
    for (uint8_t k = current_cap_stage + 1; k <= 7; k++)
    {
        if ((k_qc * C_STAGES_UF[k] + Q_RESERVE + Q_HYST_UP) <= Q_uncompensated)
        {
            up_k = k;
        }
    }

    if (up_k > current_cap_stage && !cap_emergency)
    {
        next_k = up_k;
    }
    else if (cap_emergency ||
             (Q_uncompensated < (k_qc * C_STAGES_UF[current_cap_stage] + Q_RESERVE - Q_HYST_DOWN)))
    {
        // 3. Przejście W DÓŁ: dobiera najwyższy stopień z zapasem >= Q_RESERVE
        uint8_t down_k = 0;
        for (uint8_t k = 0; k <= 7; k++)
        {
            if ((k_qc * C_STAGES_UF[k] + Q_RESERVE) <= Q_uncompensated)
            {
                down_k = k;
            }
        }
        if (cap_emergency && (down_k >= current_cap_stage) && (current_cap_stage > 0))
        {
            down_k = current_cap_stage - 1;
        }
        next_k = down_k;
    }

    if (next_k != current_cap_stage)
    {
        Set_Capacitor_Bank(next_k);
        last_switch_ms = now;
        sample_idx     = 0;
        settle_windows = 1U;
        reset_ema_next = 1U;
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
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  Init_DFT_LUT();

  // Stan początkowy: oba silniki wyłączone, wszystkie kondensatory odłączone (k = 0)
  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_OFF);
  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_OFF);
  motor_1_state = 0;
  motor_2_state = 0;
  Set_Capacitor_Bank(0);

  uint32_t now      = HAL_GetTick();
  motor_timer       = now;
  compensator_timer = now;
  last_energy_tick  = now;
  last_sample_ms    = now;
  last_switch_ms    = now;
  motor_step        = 0;
  sample_idx        = 0;
  meas_ready        = 0;
  low_q_counter     = 0;
  settle_windows    = 0;
  reset_ema_next    = 0;
  system_stopped    = 0;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t current_time = HAL_GetTick();

      // ======================================================================
      // 1. PRÓBKOWANIE SYNCHRONICZNE CO 1 ms (f_s = 1 kHz, okno 40 ms)
      // ======================================================================
      if ((current_time - last_sample_ms) >= 1U)
      {
          last_sample_ms = current_time;
          u_buf[sample_idx] = Read_ADC_Channel(ADC_CHANNEL_0); // PA0 (ZMPT101B)
          i_buf[sample_idx] = Read_ADC_Channel(ADC_CHANNEL_1); // PA1 (ACS712)
          sample_idx++;

          if (sample_idx >= SAMPLES_COUNT)
          {
              sample_idx = 0;
              Compute_Power_Parameters();
          }
      }

      if (system_stopped)
      {
          continue;
      }

      // ======================================================================
      // 2. SEKWENCJA TESTOWA OBCIĄŻENIA (42 s * STEP_TIME_SCALE)
      // ======================================================================
      switch (motor_step)
      {
          case 0: // 0..3s: oba wyłączone -> załącz SILNIK 1
              if ((current_time - motor_timer) >= (3000U * STEP_TIME_SCALE))
              {
                  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_ON);
                  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_OFF);
                  motor_1_state = 1;
                  motor_2_state = 0;

                  motor_timer   = current_time;
                  motor_step    = 1;
              }
              break;

          case 1: // 3..8s: Silnik 1 -> dołącz SILNIK 2 (oba)
              if ((current_time - motor_timer) >= (5000U * STEP_TIME_SCALE))
              {
                  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_ON);
                  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_ON);
                  motor_1_state = 1;
                  motor_2_state = 1;

                  motor_timer   = current_time;
                  motor_step    = 2;
              }
              break;

          case 2: // 8..13s: oba -> wyłącz SILNIK 1 (zostaje Silnik 2)
              if ((current_time - motor_timer) >= (5000U * STEP_TIME_SCALE))
              {
                  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_OFF);
                  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_ON);
                  motor_1_state = 0;
                  motor_2_state = 1;

                  motor_timer   = current_time;
                  motor_step    = 3;
              }
              break;

          case 3: // 13..18s: Silnik 2 -> wyłącz oba
              if ((current_time - motor_timer) >= (5000U * STEP_TIME_SCALE))
              {
                  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_OFF);
                  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_OFF);
                  motor_1_state = 0;
                  motor_2_state = 0;

                  motor_timer   = current_time;
                  motor_step    = 4;
              }
              break;

          case 4: // 18..23s: postój -> załącz OBA naraz
              if ((current_time - motor_timer) >= (5000U * STEP_TIME_SCALE))
              {
                  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_ON);
                  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_ON);
                  motor_1_state = 1;
                  motor_2_state = 1;

                  motor_timer   = current_time;
                  motor_step    = 5;
              }
              break;

          case 5: // 23..33s: oba -> wyłącz SILNIK 2 (zostaje Silnik 1)
              if ((current_time - motor_timer) >= (10000U * STEP_TIME_SCALE))
              {
                  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_ON);
                  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_OFF);
                  motor_1_state = 1;
                  motor_2_state = 0;

                  motor_timer   = current_time;
                  motor_step    = 6;
              }
              break;

          case 6: // 33..38s: Silnik 1 -> wyłącz oba
              if ((current_time - motor_timer) >= (5000U * STEP_TIME_SCALE))
              {
                  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_OFF);
                  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_OFF);
                  motor_1_state = 0;
                  motor_2_state = 0;

                  motor_timer   = current_time;
                  motor_step    = 7;
              }
              break;

          case 7: // 38..42s: stan jałowy -> powrót do kroku 0
              if ((current_time - motor_timer) >= (4000U * STEP_TIME_SCALE))
              {
                  completed_cycles++;
                  motor_timer = current_time;
                  motor_step  = 0;
              }
              break;
      }

      // ======================================================================
      // 3. AUTONOMICZNY REGULATOR CO 80 ms (k = 0..7, podtrzymanie 250 ms)
      // ======================================================================
      if ((current_time - compensator_timer) >= COMPENSATOR_PERIOD_MS)
      {
          compensator_timer = current_time;
          Auto_Compensate_Reactive_Power();
      }

      // ======================================================================
      // 4. WARUNEK STOP (aktywuj ENABLE_LOW_Q_STOP = 1 tylko bez pauz jałowych)
      // ======================================================================
      if (ENABLE_LOW_Q_STOP && meas_ready && (current_time > STOP_GRACE_MS) && (low_q_counter >= STOP_CONFIRM_COUNT))
      {
          HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_OFF);
          HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_OFF);
          motor_1_state = 0;
          motor_2_state = 0;
          Set_Capacitor_Bank(0);
          system_stopped = 1;
      }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */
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
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Bezpieczny stan początkowy przed konfiguracją wyjść */
  HAL_GPIO_WritePin(RELAY_1_GPIO_Port, RELAY_1_Pin, RELAY_OFF);
  HAL_GPIO_WritePin(RELAY_2_GPIO_Port, RELAY_2_Pin, RELAY_OFF);
  HAL_GPIO_WritePin(GPIOC, TRIAC_3_Pin|TRIAC_2_Pin|TRIAC_1_Pin, TRIAC_OFF);

  /* Przycisk USER B1 */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /* Przekaźniki 5V (Active LOW) -> Open-Drain (PC2, PC3) */
  GPIO_InitStruct.Pin = RELAY_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RELAY_1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = RELAY_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RELAY_2_GPIO_Port, &GPIO_InitStruct);

  /* Triaki (Active HIGH) -> Push-Pull (PC9, PC8, PC6) */
  GPIO_InitStruct.Pin = TRIAC_3_Pin|TRIAC_2_Pin|TRIAC_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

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
void assert_failed(uint8_t *file, uint8_t *line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
