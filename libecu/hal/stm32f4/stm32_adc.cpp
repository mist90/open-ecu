/** @file stm32_adc.cpp
 * @brief Fixed IHM08M1 channels: PA0,PC1,PC0,PA1; PC2 NTC and PA4 pot
 */
#include "stm32_adc.hpp"
#include "../stm32_phase_capture.hpp"
#include "board_config.hpp"
#include "pwm_timing_bench.hpp"
#include "critical_section.hpp"
namespace libecu {
bool Stm32Adc::initializeHardware() noexcept {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    GPIO_InitTypeDef gpio{};
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
    HAL_GPIO_Init(GPIOC, &gpio);

    adc_.Instance = ADC1;
    adc_.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4; // 100 / 4 = 25 MHz (<36 MHz)
    adc_.Init.Resolution = ADC_RESOLUTION_12B;
    adc_.Init.ScanConvMode = ENABLE;
    adc_.Init.ContinuousConvMode = DISABLE;
    adc_.Init.DiscontinuousConvMode = DISABLE;
    adc_.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc_.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    adc_.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc_.Init.NbrOfConversion = 3;
    adc_.Init.DMAContinuousRequests = ENABLE;
    adc_.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&adc_) != HAL_OK) return false;

    ADC_InjectionConfTypeDef injected{};
    injected.InjectedNbrOfConversion = 3;
    injected.InjectedSamplingTime = ADC_SAMPLETIME_15CYCLES;
    injected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJECCONV_T1_TRGO;
    injected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONVEDGE_FALLING;
    const uint32_t channels[3] = {ADC_CHANNEL_0, ADC_CHANNEL_11, ADC_CHANNEL_10};
    for (unsigned rank = 0; rank < 3; ++rank) {
        injected.InjectedRank = rank + 1;
        injected.InjectedChannel = channels[rank];
        if (HAL_ADCEx_InjectedConfigChannel(&adc_, &injected) != HAL_OK) return false;
    }

    ADC_ChannelConfTypeDef regular{};
    regular.SamplingTime = ADC_SAMPLETIME_144CYCLES; // high-impedance dividers/pot
    regular.Rank = 1;
    regular.Channel = ADC_CHANNEL_1;
    if (HAL_ADC_ConfigChannel(&adc_, &regular) != HAL_OK) return false;
    regular.Rank = 2;
    regular.Channel = ADC_CHANNEL_12;
    if (HAL_ADC_ConfigChannel(&adc_, &regular) != HAL_OK) return false;
    regular.Rank = 3;
    regular.Channel = ADC_CHANNEL_4;
    if (HAL_ADC_ConfigChannel(&adc_, &regular) != HAL_OK) return false;

    dma_.Instance = DMA2_Stream0;
    dma_.Init.Channel = DMA_CHANNEL_0;
    dma_.Init.Direction = DMA_PERIPH_TO_MEMORY;
    dma_.Init.MemInc = DMA_MINC_ENABLE;
    dma_.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    dma_.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    dma_.Init.Mode = DMA_CIRCULAR;
    dma_.Init.Priority = DMA_PRIORITY_HIGH;
    dma_.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&dma_) != HAL_OK) return false;
    __HAL_LINKDMA(&adc_, DMA_Handle, dma_);
    // Arm DMA once. Only SysTick starts the software-triggered single scans;
    // circular DMA reloads its three slots but cannot initiate an ADC scan.
    if (HAL_DMA_Start(&dma_, uint32_t(uintptr_t(&ADC1->DR)),
                      uint32_t(uintptr_t(regular_dma_)), 3) != HAL_OK)
        return false;
    SET_BIT(ADC1->CR2, ADC_CR2_DMA);
    __HAL_ADC_ENABLE_IT(&adc_, ADC_IT_OVR);
    HAL_NVIC_SetPriority(ADC_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(ADC_IRQn);
    return HAL_ADCEx_InjectedStart_IT(&adc_) == HAL_OK;
}

void Stm32Adc::captureInjected() noexcept {
    injected_[0] = ADC1->JDR1;
    injected_[1] = ADC1->JDR2;
    injected_[2] = ADC1->JDR3;
    ++samples_;
}
void Stm32Adc::capturePhaseGains(Stm32PhaseCapture& capture) noexcept {
    // 1 us trigger lead + 1 us dead time + 2 us shunt settling; also covers rank W.
    constexpr unsigned half_window = ihm08::ADC_LEAD_TICKS +
        (ihm08::DEAD_TIME_NS + ihm08::CURRENT_SETTLING_NS) / (1000000000 / ihm08::TIMER_CLOCK_HZ);
    capture.carrier([] {
        return (TIM1->BDTR & TIM_BDTR_MOE) && Stm32PhaseCapture::wideWindow(*TIM1, half_window + 1);
    }, [&](uint16_t* raw) {
        if (!(TIM1->BDTR & TIM_BDTR_MOE)) return false;
        for (unsigned i = 0; i < 3; ++i) raw[i] = injected_[i];
        return true;
    });
}
bool Stm32Adc::serviceRegular(uint32_t now_us) noexcept {
    constexpr uint32_t dma_errors = DMA_LISR_TEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_FEIF0;
    const uint32_t dma_flags = DMA2->LISR;
    if ((dma_flags & dma_errors) || (ADC1->SR & ADC_SR_OVR) ||
        !(DMA2_Stream0->CR & DMA_SxCR_EN)) regular_failed_ = true;
    if (regular_failed_) return false;

    if (regular_pending_) {
        if (!(dma_flags & DMA_LISR_TCIF0)) {
            // This is the next scheduled SysTick, even if IRQ jitter makes its
            // timestamp delta slightly less than 1 ms. A scan normally takes
            // tens of microseconds; missing this cycle is a fault, not a wait.
            regular_failed_ = true;
            return false;
        }
        if (DMA2_Stream0->NDTR != 3 ||
            uint32_t(now_us - regular_started_us_) > REGULAR_MAX_AGE_US) {
            regular_failed_ = true;
            return false;
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t next = regular_index_ ^ 1U;
        regular_frames_[next] = {regular_dma_[0], regular_dma_[1], regular_dma_[2], regular_started_us_};
        __atomic_store_n(&regular_index_, next, __ATOMIC_RELEASE);
        regular_ready_ = true;
    }

    DMA2->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0;
    regular_started_us_ = now_us;
    regular_pending_ = true;
    // Serialize the software regular-scan start with interrupt-side ADC access.
    CriticalSection lock;
    SET_BIT(ADC1->CR2, ADC_CR2_SWSTART);
    return true;
}
uint32_t Stm32Adc::getRawAdcValue(PwmChannel phase) {
    const unsigned index = static_cast<unsigned>(phase);
#ifdef PWM_TIMING_BENCH
    return index < 3 ? f410_bench_inputs.phase_adc[index] : 0;
#else
    return index < 3 ? injected_[index] : 0;
#endif
}
uint32_t Stm32Adc::getRawAdcValue() {
#ifdef PWM_TIMING_BENCH
    return f410_bench_inputs.bus_adc;
#else
    return regularFrame().bus;
#endif
}
bool Stm32Adc::offsetsPlausible() const noexcept {
#ifdef PWM_TIMING_BENCH
    return samples_ != 0; // Only synthetic offsets are calibrated in this build.
#else
    // Expected ~1.71 V / 2122 counts. Reject an unpowered op-amp or missing FOC bias.
    for (unsigned i = 0; i < 3; ++i) {
        if (injected_[i] < 1600 || injected_[i] > 2600) return false;
    }
    return true;
#endif
}
} // namespace libecu
