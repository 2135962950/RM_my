#include "bsp_key.h"

KeyState g_keyState = KEY_STATE_IDLE;

static uint32_t s_tickStart = 0;   // 记录当前状态进入时的基准 tick

/* 获取系统 tick (ms) */
static uint32_t KEY_GetTick(void)
{
    return HAL_GetTick();
}

KeyEvent KEY_Scan(void)
{
    uint32_t now = KEY_GetTick();
    uint8_t isPressed = (HAL_GPIO_ReadPin(KEY_PORT, KEY_PIN) == KEY_PRESSED);

    switch (g_keyState)
    {
    case KEY_STATE_IDLE:
        if (isPressed)
        {
            g_keyState = KEY_STATE_DEBOUNCE;
            s_tickStart = now;
        }
        return KEY_NONE;

    case KEY_STATE_DEBOUNCE:
        if (!isPressed)
        {
            // 电平恢复, 判为抖动, 回到空闲
            g_keyState = KEY_STATE_IDLE;
        }
        else if ((now - s_tickStart) >= KEY_DEBOUNCE_MS)
        {
            // 消抖通过, 按键确认按下
            g_keyState = KEY_STATE_PRESSED;
            s_tickStart = now;
        }
        return KEY_NONE;

    case KEY_STATE_PRESSED:
        if (!isPressed)
        {
            // 松手 -> 短按
            g_keyState = KEY_STATE_IDLE;
            return KEY_SHORT_PRESS;
        }
        else if ((now - s_tickStart) >= KEY_LONG_PRESS_MS)
        {
            // 持续按住超过阈值 -> 长按
            g_keyState = KEY_STATE_LONG_PRESS;
            return KEY_LONG_PRESS;
        }
        return KEY_NONE;

    case KEY_STATE_LONG_PRESS:
        // 等待松手后才回到 IDLE, 避免长按期间反复触发事件
        if (!isPressed)
        {
            g_keyState = KEY_STATE_IDLE;
        }
        return KEY_NONE;

    default:
        g_keyState = KEY_STATE_IDLE;
        return KEY_NONE;
    }
}