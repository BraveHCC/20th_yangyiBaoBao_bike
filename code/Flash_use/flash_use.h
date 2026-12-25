#ifndef _FLASH_USE_H
#define _FLASH_USE_H

#define FLASH_SECTION_INDEX       (0)                                 // 存储数据用的扇区
#define FLASH_PAGE_INDEX          (8)                                // 存储数据用的页码 倒数第一个页码
#define Parameter_Count           (4)

extern float flash_writeflag;
extern float flash_readflag;

extern void Flash_Start(void);

extern void Flash_WriteData(void);

extern void Flash_ReadData(void);

extern void Flash_GetParameter(void);

#endif
