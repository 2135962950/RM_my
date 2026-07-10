#ifndef __KEY_H__
#define __KEY_H__

#include "main.h"
#include "gpio.h"

#define KEY_PORT        GPIOA
#define KEY_PIN         GPIO_PIN_15

// 按键按下检测: 上拉输入, 按下接GND, 低电平有效
#define KEY_PRESSED     0

// 消抖时间 (ms)
#define KEY_DEBOUNCE_MS    20
// 长按时间 (ms)
#define KEY_LONG_PRESS_MS  1000

// 按键状态机
typedef enum {
    KEY_STATE_IDLE,
    KEY_STATE_DEBOUNCE,
    KEY_STATE_PRESSED,
    KEY_STATE_LONG_PRESS,
} KeyState;

// 按键事件
typedef enum {
    KEY_NONE = 0,
    KEY_SHORT_PRESS,
    KEY_LONG_PRESS,
} KeyEvent;

extern KeyState g_keyState;

KeyEvent KEY_Scan(void);

#endif // __KEY_H__