#ifndef _UI_H_
#define _UI_H_


#include "zf_common_headfile.h"

#define MENU_Line_max 8
#define Line_max 8
#define Line_max1 16
#define Page_max 2
#define first_line 8

extern int flag_UI_state;



struct Parameter_Adjust{
        char valueName[15];//参数名称
        float *value;//对应的变量
        float value_change_step;//步进值
};

extern struct Parameter_Adjust PAUI[Page_max][Line_max];

void UI_PARA(void);
void information_show(void);
void UI(void);
void UI_Turn(void);
void UI_MENU(void);
void my_ui_init(void);

extern uint16 page_id[2];

extern uint16 label_id[Line_max1];
#endif
