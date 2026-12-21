#include "PwrManager.h"
#include "Uart_Communicate.h"
#include "uart_driver.h"

extern UART_HandleTypeDef huart1;
extern UartPort_t uart1_port; // defined in Application/AppMain/AppMain.c

static volatile bool s_power_on = false;
static volatile uint32_t s_debounce_ms = 30;
static volatile uint32_t s_trigger_mode = GPIO_MODE_IT_FALLING;

typedef enum {
    BTN_IDLE = 0,
    BTN_DEBOUNCE_PRESS,
    BTN_PRESSED,
    BTN_DEBOUNCE_RELEASE,
} BtnState;

static volatile BtnState s_btn_state = BTN_IDLE;
static volatile uint32_t s_btn_tick = 0;

// 读取按键是否处于有效按下状态（低电平有效）
static inline bool is_button_active(void)
{
    return HAL_GPIO_ReadPin(PWR_SW_GPIO_Port, PWR_SW_Pin) == GPIO_PIN_RESET;
}

static void handle_valid_press(void);
static void reconfig_exti(uint32_t trigger_mode);
static void button_fsm_tick(uint32_t now);

void PwrManager_SetPower(bool on)
{
    // 统一设置电源输出与指示灯
    s_power_on = on;
    HAL_GPIO_WritePin(PWR1_GPIO_Port, PWR1_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PWR2_GPIO_Port, PWR2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PWR3_GPIO_Port, PWR3_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PWR_LED_GPIO_Port, PWR_LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool PwrManager_GetPower(void)
{
    // 获取当前电源状态
    return s_power_on;
}

void PwrManager_Init(uint32_t debounce_ms, uint32_t trigger_mode)
{
    // 初始化电源管理：消抖参数、触发模式与按键状态
    s_debounce_ms = debounce_ms;
    s_trigger_mode = trigger_mode;

    // Ensure UART port initialized once
    if (uart1_port.instance == NULL) {
        Uart_Init(&uart1_port, &huart1, 115200);
    }

    // Default OFF state
    PwrManager_SetPower(false);

    // Configure EXTI on PWR_SW
    reconfig_exti(s_trigger_mode);

    s_btn_state = is_button_active() ? BTN_PRESSED : BTN_IDLE;
    s_btn_tick = HAL_GetTick();
}

void PwrManager_SetDebounce(uint32_t debounce_ms)
{
    // 动态设置消抖时间
    s_debounce_ms = debounce_ms;
}

void PwrManager_SetTrigger(uint32_t trigger_mode)
{
    // 动态设置按键触发方式并重配 EXTI
    s_trigger_mode = trigger_mode;
    reconfig_exti(trigger_mode);
}

// HAL weak callback override: called by HAL_GPIO_EXTI_IRQHandler
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    // 外部中断回调：只负责启动按下消抖
    if (GPIO_Pin != PWR_SW_Pin)
        return;

    if (s_btn_state != BTN_IDLE) {
        return;
    }

    s_btn_state = BTN_DEBOUNCE_PRESS;
    s_btn_tick = HAL_GetTick();
}

void HAL_SYSTICK_Callback(void)
{
    // SysTick 回调：驱动按键消抖状态机
    button_fsm_tick(HAL_GetTick());
}

static void handle_valid_press(void)
{
    // 处理一次有效按下：切换电源并可上报
    bool new_state = !s_power_on;
    PwrManager_SetPower(new_state);

    if (!new_state) {
        const char *txt = "PWR_OFF";
        Uart_SendFrame(&uart1_port, DATA_TYPE_TEXT, FRAME_ID_TEXT, txt);
    }
}

static void reconfig_exti(uint32_t trigger_mode)
{
    // 重新配置按键 EXTI 触发与中断优先级
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    HAL_GPIO_DeInit(PWR_SW_GPIO_Port, PWR_SW_Pin);
    GPIO_InitStruct.Pin = PWR_SW_Pin;
    GPIO_InitStruct.Pull = GPIO_PULLUP;       // schematic uses pull-up
    GPIO_InitStruct.Mode = trigger_mode;      // edge selection
    HAL_GPIO_Init(PWR_SW_GPIO_Port, &GPIO_InitStruct);
    __HAL_GPIO_EXTI_CLEAR_IT(PWR_SW_Pin);

    // NVIC for EXTI lines 4..15 (PA9 is line 9)
    HAL_NVIC_SetPriority(EXTI4_15_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
}

static void button_fsm_tick(uint32_t now)
{
    switch (s_btn_state) {
    case BTN_DEBOUNCE_PRESS:
        // 按下消抖：等待稳定后确认有效按下
        if ((now - s_btn_tick) >= s_debounce_ms) {
            if (is_button_active()) {
                handle_valid_press();
                s_btn_state = BTN_PRESSED;
            } else {
                s_btn_state = BTN_IDLE;
            }
        }
        break;
    case BTN_PRESSED:
        // 已按下：检测是否进入释放消抖
        if (!is_button_active()) {
            s_btn_state = BTN_DEBOUNCE_RELEASE;
            s_btn_tick = now;
        }
        break;
    case BTN_DEBOUNCE_RELEASE:
        // 释放消抖：等待稳定后回到空闲
        if ((now - s_btn_tick) >= s_debounce_ms) {
            if (!is_button_active()) {
                s_btn_state = BTN_IDLE;
            } else {
                s_btn_state = BTN_PRESSED;
            }
        }
        break;
    case BTN_IDLE:
        // 空闲：等待 EXTI 启动按下消抖
    default:
        break;
    }
}
