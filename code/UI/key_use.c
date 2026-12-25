/*
 * key_use.c
 *
 *  Created on: 2023年1月8日
 *      Author: Dell
 */
#include "zf_common_headfile.h"

char flag_start_enable = 0;
char long_click = 0;

void keys_init(void)
{
    gpio_init(Key_UP, GPI, 1, GPO_PUSH_PULL);
    gpio_init(Key_DOWN, GPI, 1, GPO_PUSH_PULL);
    gpio_init(Key_LEFT, GPI, 1, GPO_PUSH_PULL);
    gpio_init(Key_RIGHT, GPI, 1, GPO_PUSH_PULL);
    gpio_init(Key_PRESS, GPI, 1, GPO_PUSH_PULL);

    gpio_init(DIP_SWITCH_1, GPI, 1, GPO_PUSH_PULL);
    gpio_init(DIP_SWITCH_2, GPI, 1, GPO_PUSH_PULL);
}
void key_scan()
{
    //下键
    if(gpio_get_level(Key_DOWN) == 0)
    {
       system_delay_ms(80);
       if(gpio_get_level(Key_DOWN) == 0)
       {
          system_delay_ms(80);
          switch(flag_UI_state)
          {
              case 0: key_flag += 1;if(key_flag > MENU_Line_max) key_flag = 0;break;
              case 1:
                  key_flag += 1;if(key_flag > Line_max)      key_flag = 0;
                  break;
              case 2:
                  key_flag += 1;if(key_flag > Line_max)      key_flag = 0;
                  break;

              default: break;
          }
       }
    }
    //上键
    if(gpio_get_level(Key_UP) == 0)
    {
       system_delay_ms(80);
       if(gpio_get_level(Key_UP) == 0)
       {
          system_delay_ms(80);
          switch(flag_UI_state)
          {
              case 0: key_flag -= 1;if(key_flag < 0) key_flag = MENU_Line_max;break;
              case 1:
                  key_flag -= 1;if(key_flag < 0) key_flag = Line_max;
                  break;
              case 2:
                  key_flag -= 1;if(key_flag < 0) key_flag = Line_max;
                  break;

              default: break;
          }
       }
    }
    //左键
    if(gpio_get_level(Key_LEFT) == 0)
    {
       system_delay_ms(80);
       if(gpio_get_level(Key_LEFT) == 0)
       {
          system_delay_ms(50);
          switch(flag_UI_state)
          {
              case 0: break;
              case 1:
                  *PAUI[page_flag][key_flag-1].value -= PAUI[page_flag][key_flag-1].value_change_step;
                  break;
              case 2:
                  *PAUI[page_flag][key_flag-1].value -= PAUI[page_flag][key_flag-1].value_change_step;
                  break;

              default: break;
          }
       }
    }
    //右键
    if(gpio_get_level(Key_RIGHT) == 0)
    {
       system_delay_ms(80);
       if(gpio_get_level(Key_RIGHT) == 0)
       {
          system_delay_ms(50);
          switch(flag_UI_state)
          {
              case 0: break;
              case 1:
                  *PAUI[page_flag][key_flag-1].value += PAUI[page_flag][key_flag-1].value_change_step;
                  break;
              case 2:
                  *PAUI[page_flag][key_flag-1].value += PAUI[page_flag][key_flag-1].value_change_step;
                  break;

              default: break;
          }
       }
    }
    //中键
    if(gpio_get_level(Key_PRESS) == 0)
    {
        system_delay_ms(100);
        if(gpio_get_level(Key_PRESS) == 0)
        {
           system_delay_ms(200);
           if(gpio_get_level(Key_PRESS) == 0)
           {
               long_click = 1;
           }
        }

       if(long_click == 1)  {
           flag_UI_state = 0;
           key_flag = 0;
           integral_clear();
       }else{
           integral_clear();
           switch(flag_UI_state)
            {
                case 0:
                    flag_UI_state = key_flag;
                    ips200_clear();
                    break;
                case 1:
                    if(key_flag == 0)   {page_flag += 1; ips200_clear();}
                    if(page_flag >= Page_max)   page_flag = 0;
                    break;
                case 2:
                    if(key_flag == 0)   {page_flag += 1; ips200_clear();}
                    if(page_flag >= Page_max)   page_flag = 0;
                    break;

                default:break;
            }
           long_click = 0;
          }
       long_click = 0;
     }
}
