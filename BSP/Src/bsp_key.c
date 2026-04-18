#include "bsp_key.h"

uint8_t key_clicked;
uint8_t key_pressed;

uint8_t Key_Clicked(uint8_t key)
{
  uint8_t ret = 0;
  if(key_clicked & key) {
    ret = 1;
    key_clicked &= ~key;
  }
  return ret;
}

uint8_t Key_Pressed(uint8_t key)
{
  if(key_pressed & key) {
    return 1;
  }
  return 0;
}

void Key_Tick(void)
{
  static uint32_t counter = 0;

  if(++counter >= 20) {
    counter = 0;

    uint8_t pressed = 0;
    if(HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET) {
      pressed |= KEY_1;
    }
    if(HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET) {
      pressed |= KEY_2;
    }
    if(HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin) == GPIO_PIN_RESET) {
      pressed |= KEY_3;
    }
    if(HAL_GPIO_ReadPin(KEY4_GPIO_Port, KEY4_Pin) == GPIO_PIN_RESET) {
      pressed |= KEY_4;
    }

    if(key_pressed & KEY_1 && !(pressed & KEY_1)) {
      key_clicked |= KEY_1;
    }
    if(key_pressed & KEY_2 && !(pressed & KEY_2)) {
      key_clicked |= KEY_2;
    }
    if(key_pressed & KEY_3 && !(pressed & KEY_3)) {
      key_clicked |= KEY_3;
    }
    if(key_pressed & KEY_4 && !(pressed & KEY_4)) {
      key_clicked |= KEY_4;
    }

    key_pressed = pressed;
  }
}
