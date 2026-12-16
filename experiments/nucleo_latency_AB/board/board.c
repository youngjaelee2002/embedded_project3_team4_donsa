#include "board.h"
#include "latency.h"
#ifdef DONSA_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#endif

/* ---------------------------------------------------------------- clock: HSI/2 x16 = 64 MHz */
static void clock_64mhz(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) for (;;) {}
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;          /* 32 MHz: USART2 */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;          /* 64 MHz: USART1, ADC */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) for (;;) {}
}

static void gpio(GPIO_TypeDef *port, unsigned pin, uint32_t mode, uint32_t pull)
{
    GPIO_InitTypeDef io = {.Pin = 1u << pin, .Mode = mode, .Pull = pull, .Speed = GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(port, &io);
}

static void us(uint32_t delay)
{
    const uint32_t start = DWT->CYCCNT, ticks = delay * (SystemCoreClock / 1000000u);
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {}
}

static void adc_init(void)
{
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;   /* 64/6 = 10.7 MHz */
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    gpio(GPIOA, 0, GPIO_MODE_ANALOG, GPIO_NOPULL);
    ADC1->CR1 = 0;
    ADC1->SMPR2 = 7u;                             /* ch0 longest sample time */
    ADC1->SQR1 = 0;
    ADC1->SQR3 = 0;
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_CR2_EXTSEL;          /* software start */
    HAL_Delay(2);
    ADC1->CR2 |= ADC_CR2_RSTCAL; while (ADC1->CR2 & ADC_CR2_RSTCAL) {}
    ADC1->CR2 |= ADC_CR2_CAL; while (ADC1->CR2 & ADC_CR2_CAL) {}
}

void board_init(void)
{
    HAL_Init();
    clock_64mhz();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();                /* PB4 as GPIO, SWD kept */
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE(); __HAL_RCC_USART2_CLK_ENABLE();
    board_relay(0);
    GPIOC->BRR = GPIO_PIN_1;
    gpio(GPIOA, 8, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);         /* relay */
    gpio(GPIOB, 5, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);         /* relay (second header) */
    gpio(GPIOA, 5, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);         /* LD2 */
    gpio(GPIOB, 4, GPIO_MODE_INPUT, GPIO_PULLUP);             /* button */
    gpio(GPIOC, 0, GPIO_MODE_IT_RISING_FALLING, GPIO_PULLUP); /* flame DO, EXTI0 */
    gpio(GPIOC, 1, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);         /* event line */
    GPIOB->BSRR = GPIO_PIN_6; GPIOA->BSRR = GPIO_PIN_1;
    gpio(GPIOB, 6, GPIO_MODE_OUTPUT_OD, GPIO_NOPULL);         /* DS18B20 */
    gpio(GPIOA, 1, GPIO_MODE_OUTPUT_OD, GPIO_NOPULL);         /* DHT11 */
    gpio(GPIOA, 9, GPIO_MODE_AF_PP, GPIO_NOPULL);             /* USART1 TX -> Zybo */
    gpio(GPIOA, 10, GPIO_MODE_INPUT, GPIO_PULLUP);            /* USART1 RX <- Zybo */
    gpio(GPIOA, 2, GPIO_MODE_AF_PP, GPIO_NOPULL);             /* USART2 TX (ST-Link) */
    gpio(GPIOA, 3, GPIO_MODE_INPUT, GPIO_PULLUP);             /* USART2 RX */
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + 57600u) / 115200u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    USART2->BRR = (HAL_RCC_GetPCLK1Freq() + 57600u) / 115200u;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    adc_init();
}

void board_start_irq(void)
{
    EXTI->PR = EXTI_PR_PR0;
    HAL_NVIC_SetPriority(EXTI0_IRQn, 6, 0); HAL_NVIC_EnableIRQ(EXTI0_IRQn);     /* >= 5: may use FromISR */
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0); HAL_NVIC_EnableIRQ(USART1_IRQn);
    USART1->CR1 |= USART_CR1_RXNEIE;
}

void EXTI0_IRQHandler(void)
{
    uint32_t entered = DWT->CYCCNT;
    EXTI->PR = EXTI_PR_PR0;
    latency_edge(entered, board_flame_do());
    app_flame_irq();
}

void USART1_IRQHandler(void)
{
    uint32_t flags = USART1->SR;
    if (flags & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        uint8_t data = (uint8_t)USART1->DR;
        if ((flags & (USART_SR_RXNE | USART_SR_FE | USART_SR_NE)) == USART_SR_RXNE) app_uart_irq(data);
    }
}

#ifdef DONSA_FREERTOS
/* HAL and FreeRTOS share SysTick (1 ms); the kernel part starts with the scheduler */
extern void xPortSysTickHandler(void);
static volatile int scheduler_tick;
void SysTick_Handler(void)
{
    HAL_IncTick();
    if (scheduler_tick) xPortSysTickHandler();
}
void vPortSetupTimerInterrupt(void)
{
    scheduler_tick = 1;
    SysTick->LOAD = SystemCoreClock / configTICK_RATE_HZ - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

#else
void SysTick_Handler(void) { HAL_IncTick(); }
#endif

void board_relay(int on)
{
    int level = RELAY_ACTIVE_HIGH ? on : !on;
    if (level) { GPIOA->BSRR = GPIO_PIN_8; GPIOB->BSRR = GPIO_PIN_5; }
    else { GPIOA->BRR = GPIO_PIN_8; GPIOB->BRR = GPIO_PIN_5; }
    latency_relay(on, DWT->CYCCNT);
    if (on) GPIOA->BSRR = GPIO_PIN_5; else GPIOA->BRR = GPIO_PIN_5;
}
int board_button(void) { return !(GPIOB->IDR & GPIO_PIN_4); }
int board_flame_do(void) { return !!(GPIOC->IDR & GPIO_PIN_0) == FLAME_ACTIVE; }
void board_event_line(int high)
{
    int rising = high && !(GPIOC->ODR & GPIO_PIN_1);
    if (high) GPIOC->BSRR = GPIO_PIN_1;
    else GPIOC->BRR = GPIO_PIN_1;
    if (rising) latency_event(DWT->CYCCNT);
}

int board_flame_adc(void)
{
    ADC1->CR2 |= ADC_CR2_SWSTART;
    const uint32_t start = DWT->CYCCNT, limit = SystemCoreClock / 1000u;
    while (!(ADC1->SR & ADC_SR_EOC)) if ((uint32_t)(DWT->CYCCNT - start) > limit) return -1;
    return (int)(ADC1->DR & 0xFFF);
}

void board_uart(unsigned port, const uint8_t *bytes, unsigned len)
{
    USART_TypeDef *u = port == 1 ? USART1 : USART2;
    while (len--) { while (!(u->SR & USART_SR_TXE)) {} u->DR = *bytes++; }
}
int board_debug_getc(void)
{
    if (USART2->SR & USART_SR_ORE) (void)USART2->DR;
    if (!(USART2->SR & USART_SR_RXNE)) return -1;
    return (int)(USART2->DR & 0xFF);
}

/* ---------------------------------------------------------------- DS18B20 on PB6
 * each time slot (<= 70 us) runs in a critical section: shorter than one UART byte (87 us) */
#define OW GPIO_PIN_6
static int ow_reset(void)
{
    GPIOB->BRR = OW; us(480);
    uint32_t savedMask = __get_PRIMASK();
    __disable_irq();
    GPIOB->BSRR = OW; us(70);
    int present = !(GPIOB->IDR & OW);
    __set_PRIMASK(savedMask);
    us(410);
    return present;
}
static void ow_write(uint8_t data)
{
    for (unsigned n = 0; n < 8; ++n, data >>= 1) {
        uint32_t savedMask = __get_PRIMASK();
        __disable_irq();
        GPIOB->BRR = OW; us((data & 1) ? 6 : 60);
        GPIOB->BSRR = OW;
        __set_PRIMASK(savedMask);
        us((data & 1) ? 64 : 10);
    }
}
static uint8_t ow_read(void)
{
    uint8_t byte = 0;
    for (unsigned n = 0; n < 8; ++n) {
        uint32_t savedMask = __get_PRIMASK();
        __disable_irq();
        GPIOB->BRR = OW; us(3); GPIOB->BSRR = OW; us(10);
        if (GPIOB->IDR & OW) byte |= (uint8_t)(1u << n);
        __set_PRIMASK(savedMask);
        us(53);
    }
    return byte;
}
int board_motor_begin(void)
{
    if (!ow_reset()) return 0;
    ow_write(0xcc); ow_write(0x44);
    return 1;
}
int board_motor_read(int16_t *deci)
{
    if (!ow_reset()) return 0;
    ow_write(0xcc); ow_write(0xbe);
    uint8_t d[9], crc = 0;
    for (unsigned i = 0; i < 9; ++i) d[i] = ow_read();
    for (unsigned i = 0; i < 8; ++i) {
        uint8_t x = d[i];
        for (unsigned k = 0; k < 8; ++k) { uint8_t mix = (crc ^ x) & 1; crc >>= 1; if (mix) crc ^= 0x8c; x >>= 1; }
    }
    if (crc != d[8]) return 0;
    int16_t raw = (int16_t)((d[1] << 8) | d[0]);
    if (raw == 0x0550) return 0;                      /* 85.0 C power-on value: no conversion */
    *deci = (int16_t)(raw * 10 / 16);
    return 1;
}

/* ---------------------------------------------------------------- DHT11 on PA1
 * Bits are timed with DWT. The scheduler is suspended (no task switch) but interrupts stay
 * on, so UART bytes are not lost; an ISR only stretches a pulse by a few us (0 = 26 us,
 * 1 = 70 us, threshold 48 us). */
static int dht_wait(int level, unsigned timeout_us)
{
    const uint32_t start = DWT->CYCCNT, cycles = SystemCoreClock / 1000000u;
    while (!!(GPIOA->IDR & GPIO_PIN_1) == level)
        if ((uint32_t)(DWT->CYCCNT - start) > cycles * timeout_us) return -1;
    return (int)((DWT->CYCCNT - start) / cycles);
}
int board_dht11(int16_t *temp_deci, int16_t *hum_deci)
{
    uint8_t d[5] = {0};
    if (!(GPIOA->IDR & GPIO_PIN_1)) return 0;         /* line held low: wiring */
    GPIOA->BRR = GPIO_PIN_1;
#ifdef DONSA_FREERTOS
    vTaskDelay(pdMS_TO_TICKS(20));                    /* start: >= 18 ms low */
    vTaskSuspendAll();
#else
    us(20000);
#endif
    GPIOA->BSRR = GPIO_PIN_1;
    us(5);
    int ok = dht_wait(1, 200) >= 0 && dht_wait(0, 200) >= 0 && dht_wait(1, 200) >= 0;
    for (unsigned i = 0; ok && i < 40; ++i) {
        int high;
        if (dht_wait(0, 200) < 0 || (high = dht_wait(1, 200)) < 0) { ok = 0; break; }
        d[i / 8] = (uint8_t)((d[i / 8] << 1) | (high > 48));
    }
#ifdef DONSA_FREERTOS
    (void)xTaskResumeAll();
#endif
    if (!ok) return 0;
    if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return -1;
    *hum_deci = (int16_t)(d[0] * 10 + (d[1] % 10));
    *temp_deci = (int16_t)(d[2] * 10 + (d[3] & 0x0F));
    if (d[3] & 0x80) *temp_deci = (int16_t)-*temp_deci;
    return 1;
}
