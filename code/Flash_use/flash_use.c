#include "zf_common_headfile.h"

float flash_writeflag = 0;
float flash_readflag = 0;

void Flash_Start(void)
{
    if(flash_check(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX))                      // 判断是否有数据
        flash_erase_page(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);                // 擦除这一页
}

void Flash_WriteData(void)
{
    Flash_Start();
    flash_buffer_clear();
    //------------------------------转向PID--------------------//


    flash_write_page_from_buffer(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);        // 向指定 Flash 扇区的页码写入缓冲区数据
    flash_writeflag = 1;
}

void Flash_ReadData(void)
{
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);           // 将数据从 flash 读取到缓冲区
    for(int i=0;i<4;i++)
        printf("\r\n float_type : %f", flash_union_buffer[i].float_type);

}

void Flash_GetParameter(void)
{
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, FLASH_PAGE_INDEX);           // 将数据从 flash 读取到缓冲区

    flash_readflag = 1;
}
