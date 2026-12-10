/**
 * @file board.cpp
 * @brief STM32G431 port of libecu::Board
 *
 * Everything in this firmware that knows about STM32G4 hardware lives here or
 * under libecu/hal/stm32g4: the peripheral handles, the clock tree, the
 * MX_*_Init() functions, the interrupt entry points and the console
 * transport. The ECU itself is libecu/src/main.cpp and never sees any of it.
 */

#include "../Inc/main.h"
#include "../../libecu/include/board.hpp"
#include "../../libecu/include/bldc_controller.hpp"
#include "../../libecu/include/critical_section.hpp"
#include "../../libecu/hal/stm32g4/stm32_pwm.hpp"
#include "../../libecu/hal/stm32g4/stm32_hall_sensor.hpp"
#include "../../libecu/hal/stm32g4/stm32_adc.hpp"
#include "uart_at_bridge.hpp"
#include "ecu_config.hpp"

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

/* ---- Board hardware description ----------------------------------------- */

constexpr uint32_t PERIODIC_TIMER_FREQ = libecu::ActiveTiming::SPEED_HZ;
constexpr uint32_t PWM_TIMER_FREQ = libecu::ActiveTiming::CURRENT_HZ;
/* Nominal DC link voltage. Used only to tune the current-loop PI gains; the
 * loops themselves run off the measured bus voltage. */
#define BLDC_NOMINAL_VBUS 31.3f
#define BLDC_CURRENT_FEEDBACK_FILTER_HZ 0.0f // First-order Id/Iq LPF for this analog front end; 0 = off.
/* Dead time, nanoseconds. MEASURED optimum - see docs/FOC_HANDOFF.md section 15.
 *
 * This board ran 235 ns for a long time (a units bug: a requested "200" became
 * 235), and 235 ns was too short - the two switches in a leg still overlapped
 * on every transition. Sweeping DC input power against dead time put the
 * optimum at 350 ns, which at 4.95 RPS took FOC from 0.66 A to 0.55 A and
 * six-step from 0.57 A to 0.54 A. That is ~1 W per *modulating* half-bridge -
 * three legs under FOC, one under six-step - and it is what the whole
 * "FOC looks less efficient" puzzle turned out to be.
 *
 * The loss curve is steep below the knee (cross-conduction) and shallow above
 * it (body-diode conduction plus the dV = Vbus*t_dead*f_sw distortion, 0.22 V
 * here). Re-sweep if the FETs, gate driver or PWM frequency change; the boot
 * line prints what the hardware actually received, which is not the request.
 */
#define BLDC_DEAD_TIME_NS 350

/* ---- Peripheral handles -------------------------------------------------- */

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;  /* For TIM4 Hall Sensor Interface IRQ handler */

UART_HandleTypeDef huart2;

DMA_HandleTypeDef hdma_usart2_rx;
uint8_t dma_rx_buffer[256];
volatile uint16_t dma_rx_index = 0;

/* ---- Drivers and ISR targets --------------------------------------------- */

static libecu::Stm32Pwm pwm_driver(&htim1);
static libecu::HallGpioConfig hall_config{A__GPIO_Port, A__Pin, B__Pin, Z__Pin};
static libecu::Stm32TimHallSensor hall_sensor(hall_config);
static libecu::Stm32Adc adc_driver;
static libecu::BldcController* motor_controller = nullptr;
static libecu::CommandProcessor* command_processor = nullptr;
static volatile bool control_tick = false;
static volatile bool control_enabled = false;
static volatile bool adc_running = false;

#ifdef BENCH_PROFILING
#include "numeric_bench.hpp"
// Arm a bounded capture through SWD by clearing the counters, then writing
// remaining last. It freezes at zero so all fields can be read consistently
// without halting a running motor. The measured body includes OSC capture.
extern "C" {
struct PwmBenchProfile {
    uint32_t remaining;
    uint32_t samples;
    uint32_t total_cycles;
    uint32_t max_cycles;
    uint32_t overruns;
};
volatile PwmBenchProfile pwm_bench_profile = {};
volatile PwmBenchProfile pwm_irq_bench_profile = {};
static uint32_t pwm_irq_previous_samples = 0;

uint32_t bench_pwm_irq_begin(void) {
    pwm_irq_previous_samples = pwm_bench_profile.samples;
    // Capture even before arming: an SWD write can arm the callback midway
    // through this IRQ, and its first sample must have a matching IRQ sample.
    return DWT->CYCCNT;
}

void bench_pwm_irq_end(uint32_t started) {
    // The opposite half of a centre-aligned PWM period also raises TIM1's IRQ,
    // but does not call the controller. Count only the full control samples.
    const uint32_t samples = pwm_bench_profile.samples;
    if (!samples || samples == pwm_irq_previous_samples) return;
    const uint32_t cycles = DWT->CYCCNT - started;
    if (samples == 1) {
        pwm_irq_bench_profile.samples = 0;
        pwm_irq_bench_profile.total_cycles = 0;
        pwm_irq_bench_profile.max_cycles = 0;
        pwm_irq_bench_profile.overruns = 0;
    }
    pwm_irq_bench_profile.remaining = pwm_bench_profile.remaining;
    ++pwm_irq_bench_profile.samples;
    pwm_irq_bench_profile.total_cycles += cycles;
    if (cycles > pwm_irq_bench_profile.max_cycles) pwm_irq_bench_profile.max_cycles = cycles;
    if (cycles >= SystemCoreClock / PWM_TIMER_FREQ) ++pwm_irq_bench_profile.overruns;
}
}
#endif

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_DMA_USART2_Init(void);

extern "C" {
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)&ch, 1, 180);
    return (int)ch;
}

int __io_getchar(void)
{
    int ch = EOF;
    libecu::CriticalSection lock;

    /* Read DMA write position from CNDTR (bytes remaining) */
    uint16_t cndtr = hdma_usart2_rx.Instance->CNDTR;
    uint16_t write_pos = (256 - cndtr) % 256;

    /* Clear overrun error flag to prevent RX stall at high baud rates */
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_ORE);

    /* Check if new data is available */
    if (dma_rx_index != write_pos) {
        ch = (int)dma_rx_buffer[dma_rx_index];
        dma_rx_index = (dma_rx_index + 1) % 256;
    }

    return ch;
}
}

uint32_t time_us()
{
    return htim2.Instance->CNT;
}

// Each libecu reader restores the mask it entered with, including under a
// board-owned outer lock. The normal path needs no shared nesting counter.
extern "C" uint32_t save_interrupt_state() {
    const uint32_t prior = __get_PRIMASK();
    __disable_irq();
    return prior;
}
extern "C" void restore_interrupt_state(uint32_t prior) {
    __set_PRIMASK(prior);
}

// Paired legacy callers have no place to keep a token of their own.
static unsigned interrupt_depth;
static uint32_t outer_primask;
extern "C" void disable_interrupts() {
    const uint32_t prior = save_interrupt_state();
    if (interrupt_depth++ == 0) outer_primask = prior;
}
extern "C" void enable_interrupts() {
    if (interrupt_depth && --interrupt_depth == 0) restore_interrupt_state(outer_primask);
}

/**
 * @brief Read brake button state
 * @return true if button is pressed (active LOW)
 */
static bool readBrakeButton(void)
{
    return HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_RESET;
}

/**
 * @brief C-linkage wrapper for Hall sensor interrupt handler
 * This function is called from C code (stm32g4xx_it.c) and delegates to the C++ motor controller
 */
extern "C" void motor_controller_hall_interrupt_handler(void)
{
    if (motor_controller != nullptr) {
        motor_controller->hallEdgeInterruptHandler();
    }
}

/**
 * @brief C-linkage wrapper for PWM interrupt handler (current control loop)
 * This function is called from C code (stm32g4xx_it.c) at PWM_TIMER_FREQ for current control
 */
extern "C" void motor_controller_pwm_interrupt_handler(void)
{
#ifdef BENCH_PROFILING
    const uint32_t started = DWT->CYCCNT;
#endif
    if (motor_controller != nullptr) {
        // Check independently of SysTick so its loss cannot leave the bridge
        // running on stale Vbus. DMA publication carries its launch timestamp.
        if (!adc_driver.regularFresh(time_us())) pwm_driver.trip();
        if (pwm_driver.faulted() && motor_controller->getDriveMode() != libecu::DriveMode::NEUTRAL)
            motor_controller->setDriveMode(libecu::DriveMode::NEUTRAL);
        if (motor_controller->pwmInterruptHandler() && command_processor->wantsCurrentSample()) {
            command_processor->captureCurrentSample(motor_controller->io());
        }
        if (pwm_driver.phase_capture.pending())
            adc_driver.capturePhaseGains(pwm_driver.phase_capture, pwm_driver.outputsEnabled());
    }
#ifdef BENCH_PROFILING
    if (pwm_bench_profile.remaining != 0) {
        const uint32_t cycles = DWT->CYCCNT - started;
        pwm_bench_profile.total_cycles += cycles;
        if (cycles > pwm_bench_profile.max_cycles) pwm_bench_profile.max_cycles = cycles;
        if (cycles >= SystemCoreClock / PWM_TIMER_FREQ) ++pwm_bench_profile.overruns;
        ++pwm_bench_profile.samples;
        --pwm_bench_profile.remaining;
    }
#endif
}

/**
 * @brief 1 kHz auxiliary DMA service and speed PI, with slow control on its divider
 */
void HAL_SYSTICK_Callback(void) {
    static uint32_t divider = 0;
    if (adc_running && !adc_driver.serviceRegular(time_us())) pwm_driver.trip();
    if (!control_enabled) return;
    const auto tick = libecu::ActiveTiming::nextSysTick(divider);
    if (tick != libecu::ControlTick::Service) {
        if (tick == libecu::ControlTick::SpeedPiOnly && motor_controller && !pwm_driver.faulted())
            motor_controller->updateSpeedPi();
        return;
    }
    control_tick = true;
    if (motor_controller) {
        if (pwm_driver.faulted() && motor_controller->getDriveMode() != libecu::DriveMode::NEUTRAL)
            motor_controller->setDriveMode(libecu::DriveMode::NEUTRAL);
        motor_controller->update();
    }
}

namespace libecu {
namespace {

/**
 * @brief The b-g431b-esc1 style three-shunt inverter board
 */
class Stm32Board final : public Board {
public:
    bool initialize() noexcept override
    {
        /* MCU Configuration--------------------------------------------------*/

        /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
        HAL_Init();

        /* Configure the system clock */
        SystemClock_Config();

#ifdef BENCH_PROFILING
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        disable_interrupts();
        benchmarkNumericCores();
        enable_interrupts();
#endif

        /* Initialize all configured peripherals */
        MX_GPIO_Init();
        /* TIM1 is used as PWM timer in pwm_driver */
        MX_TIM2_Init();
        MX_USART2_UART_Init();

        // Initialize motor control components
        if (!pwm_driver.initialize(PWM_TIMER_FREQ, BLDC_DEAD_TIME_NS)) {
            return false;
        }
        info_.pwm_frequency_hz       = PWM_TIMER_FREQ;
        info_.control_frequency_hz   = PERIODIC_TIMER_FREQ;
        info_.nominal_bus_voltage    = BLDC_NOMINAL_VBUS;
        info_.requested_dead_time_ns = BLDC_DEAD_TIME_NS;
        info_.actual_dead_time_ns    = pwm_driver.getActualDeadTimeNs();
        info_.max_duty_cycle         = g431::MAX_DUTY;
        info_.max_modulation         = g431::MAX_MODULATION;
        info_.max_bus_voltage        = g431::MAX_BUS_VOLTAGE;
        info_.max_drive_current_a    = g431::MAX_DRIVE_CURRENT_A;
        info_.current_feedback_filter_hz = BLDC_CURRENT_FEEDBACK_FILTER_HZ;

        // DTG is quantised, so print what the hardware really got rather than
        // what was asked for - the two disagreed by 18 % until the conversion
        // was fixed.
        printf("PWM: %u Hz, dead time requested %u ns, programmed %u ns\n",
               (unsigned)info_.pwm_frequency_hz,
               (unsigned)info_.requested_dead_time_ns,
               (unsigned)info_.actual_dead_time_ns);

        if (!hall_sensor.initialize()) {
            return false;
        }

        // Initialize ADC for current sensing
        CurrentSensorCalibration adc_calibration;
        adc_calibration.shunt_resistance_ohms = 0.003f;  // 3 milliohm shunts
        adc_calibration.opamp_gain = 16.0f;              // PGA gain
        adc_calibration.adc_reference_voltage = 3.3f;    // 3.3V ADC reference
        adc_calibration.adc_resolution_bits = 12;        // 12-bit ADC
        adc_calibration.injected_sample_sum = Stm32Adc::INJECTED_SAMPLE_SUM;
        // Configure voltage sensor (resistor divider for Vbus measurement)
        VoltageSensorParameters voltage_params;
        voltage_params.r_up = 169000.0f;   // 169kOhm upper resistor
        voltage_params.r_down = 18000.0f;  // 18kOhm lower resistor
        // NTC divider on PB14 (ADC1_IN5):
        //   +3.3V -- [10k NTC] -- PB14 -- [4.7k] -- GND
        // so the pin voltage rises with temperature.
        TemperatureSensorParameters temp_params;
        temp_params.r_pulldown_ohms = 4700.0f;
        temp_params.ntc_r25_ohms = 10000.0f;
        temp_params.ntc_beta_k = 3435.0f;   // B25/85 of the fitted thermistor

        if (!adc_driver.initialize(adc_calibration, voltage_params, temp_params)) {
            return false;
        }

        // Initialize ADC and OPAMP hardware (including calibration and starting conversions)
        if (!adc_driver.initializeHardware()) {
            return false;
        }

        // Start TIM1 to generate TRGO2 triggers for ADC (must be before ADC start)
        if (HAL_TIM_Base_Start(&htim1) != HAL_OK) {
            return false;
        }
        adc_running = true;

        // Wait for stable ADC readings
        HAL_Delay(100);
        if (!adc_driver.regularFresh(time_us())) {
            pwm_driver.trip();
            return false;
        }

        // Calibrate zero-current offset (motor must be stationary)
        // Must be AFTER ADC is started and TIM1 is generating triggers
        if (!adc_driver.calibrateZeroOffset()) {
            return false;
        }
        printf("zero offsets: %f %f %f\n", adc_driver.getCalibration().offset_voltage_u,
                                           adc_driver.getCalibration().offset_voltage_v,
                                           adc_driver.getCalibration().offset_voltage_w);

        return true;
    }

    const BoardInfo& info() const noexcept override { return info_; }

    PwmInterface&  pwm() noexcept override  { return pwm_driver; }
    HallInterface& hall() noexcept override { return hall_sensor; }
    AdcInterface*  adc() noexcept override  { return &adc_driver; }
    void samplePhaseGains(PhaseGainEstimator& gains) noexcept override {
        pwm_driver.phase_capture.service(gains, Stm32Adc::INJECTED_SAMPLE_SUM);
    }

    CommandProcessor& createConsole(BldcController& controller) noexcept override
    {
        static UartAtBridge at_processor(&controller);
        return at_processor;
    }

    bool startCurrentLoop(BldcController& controller,
                          CommandProcessor& console) noexcept override
    {
        motor_controller = &controller;
        command_processor = &console;

        /* Configure interrupt priorities for real-time control
         * Lower preempt priority number = higher priority (can preempt higher numbers)
         * Priority 0: TIM1 (PWM_TIMER_FREQ current loop) - highest priority, time-critical
         * Priority 1: Hall sensors (EXTI9_5) - medium priority, already configured in MX_GPIO_Init
         * Priority 2: SysTick (control loop) - lowest priority
         */
        HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 0, 0);
        HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);

        // Enable TIM1 update interrupt for PWM_TIMER_FREQ current control loop
        // (TIM1 base is already started earlier for ADC calibration)
        return HAL_TIM_Base_Start_IT(&htim1) == HAL_OK;
    }

    bool startControlLoop() noexcept override
    {
        // HAL timeouts and auxiliary DMA keep their 1 ms timebase.
        // SysTick priority must be lower than TIM1 (higher number = lower priority)
        HAL_NVIC_SetPriority(SysTick_IRQn, 2, 0);
        control_enabled = true;
        return true;
    }

    bool takeControlTick() noexcept override
    {
        if (!control_tick) {
            return false;
        }
        control_tick = false;
        return true;
    }

    [[noreturn]] void fail() noexcept override
    {
        Error_Handler();
        while (1) {
        }
    }

    float readThrottle(float max_value) noexcept override
    {
        return numberCast<float>(readNativeThrottle()) * max_value;
    }

    ActiveNumericProfile::Duty readNativeThrottle() noexcept override
    {
        if (pwm_driver.faulted() || !adc_driver.regularFresh(time_us())) return {};
        return adc_driver.convertNativeThrottle(adc_driver.readRawPotentiometer());
    }

    bool brakeEngaged() noexcept override { return readBrakeButton(); }

private:
    BoardInfo info_{};
};

} // namespace

Board& createBoard() noexcept
{
    static Stm32Board board;
    return board;
}

} // namespace libecu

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
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
    RCC_OscInitStruct.PLL.PLLN = 85;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = SystemCoreClock / 1000000U - 1U;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 4294967295;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_OC_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
    sConfigOC.OCMode = TIM_OCMODE_TIMING;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_OC_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    HAL_TIM_Base_Start(&htim2);
}

/**
  * @brief USART2 DMA Initialization Function
  * @param None
  * @retval None
  */
static void MX_DMA_USART2_Init(void)
{
    /* DMA controller clock enable */
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* DMAMUX1 clock enable - required for DMA request routing on STM32G4 */
    __HAL_RCC_DMAMUX1_CLK_ENABLE();

    /* USART2 DMA Init */
    /* USART2_RX Init */
    hdma_usart2_rx.Instance = DMA1_Channel6;
    hdma_usart2_rx.Init.Request = DMA_REQUEST_USART2_RX;
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {
        Error_Handler();
    }

    __HAL_LINKDMA(&huart2, hdmarx, hdma_usart2_rx);

    /* Start DMA reception */
    if (HAL_UART_Receive_DMA(&huart2, dma_rx_buffer, 256) != HAL_OK) {
        Error_Handler();
    }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 2000000;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK) {
        Error_Handler();
    }

    /* Initialize USART2 DMA for RX */
    MX_DMA_USART2_Init();
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /*Configure GPIO pins : BUTTON_Pin */
    GPIO_InitStruct.Pin = BUTTON_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1) {
    }
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* User can add his own implementation to report the file name and line number,
        ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
}
#endif /* USE_FULL_ASSERT */
