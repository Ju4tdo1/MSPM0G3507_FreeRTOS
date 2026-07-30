#ifndef __EMM_V5_H
#define __EMM_V5_H

#include "uart_motor.h"
#include "stdio.h"
#include "../../../ti_msp_dl_config.h"
/**********************************************************
***	Emm_V5.0²½½ø±Õ»·¿ØÖÆÀı³Ì
***	±àĞ´×÷Õß£ºZHANGDATOU
***	¼¼ÊõÖ§³Ö£ºÕÅ´óÍ·±Õ»·ËÅ·ş
***	ÌÔ±¦µêÆÌ£ºhttps://zhangdatou.taobao.com
***	CSDN²©¿Í£ºhttp s://blog.csdn.net/zhangdatou666
***	qq½»Á÷Èº£º262438510
**********************************************************/

#define		ABS(x)		((x) > 0 ? (x) : -(x)) 

typedef enum {
	S_VER   = 0,			/* ¶ÁÈ¡¹Ì¼ş°æ±¾ºÍ¶ÔÓ¦µÄÓ²¼ş°æ±¾ */
	S_RL    = 1,			/* ¶ÁÈ¡¶ÁÈ¡Ïàµç×èºÍÏàµç¸Ğ */
	S_PID   = 2,			/* ¶ÁÈ¡PID²ÎÊı */
	S_VBUS  = 3,			/* ¶ÁÈ¡×ÜÏßµçÑ¹ */
	S_CPHA  = 5,			/* ¶ÁÈ¡ÏàµçÁ÷ */
	S_ENCL  = 7,			/* ¶ÁÈ¡¾­¹ıÏßĞÔ»¯Ğ£×¼ºóµÄ±àÂëÆ÷Öµ */
	S_TPOS  = 8,			/* ¶ÁÈ¡µç»úÄ¿±êÎ»ÖÃ½Ç¶È */
	S_VEL   = 9,			/* ¶ÁÈ¡µç»úÊµÊ±×ªËÙ */
	S_CPOS  = 10,			/* ¶ÁÈ¡µç»úÊµÊ±Î»ÖÃ½Ç¶È */
	S_PERR  = 11,			/* ¶ÁÈ¡µç»úÎ»ÖÃÎó²î½Ç¶È */
	S_FLAG  = 13,			/* ¶ÁÈ¡Ê¹ÄÜ/µ½Î»/¶Â×ª×´Ì¬±êÖ¾Î» */
	S_Conf  = 14,			/* ¶ÁÈ¡Çı¶¯²ÎÊı */
	S_State = 15,			/* ¶ÁÈ¡ÏµÍ³×´Ì¬²ÎÊı */
	S_ORG   = 16,     /* ¶ÁÈ¡ÕıÔÚ»ØÁã/»ØÁãÊ§°Ü×´Ì¬±êÖ¾Î» */
}SysParams_t;

typedef struct
{
    int32_t position_raw;
    float position_deg;
    bool valid;
} EmmPosition_t;

extern EmmPosition_t motor_pos;
bool Emm_V5_Parse_Current_Position(const uint8_t *data,
                                   uint16_t length,
                                   uint8_t expected_addr,
                                   EmmPosition_t *result);
/**********************************************************
*** ×¢Òâ£ºÃ¿¸öº¯ÊıµÄ²ÎÊıµÄ¾ßÌåËµÃ÷£¬Çë²éÔÄ¶ÔÓ¦º¯ÊıµÄ×¢ÊÍËµÃ÷
**********************************************************/
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr); // ½«µ±Ç°Î»ÖÃÇåÁã
void Emm_V5_Reset_Clog_Pro(uint8_t addr); // ½â³ı¶Â×ª±£»¤
//è¯»å–å®æ—¶è½¬é€Ÿ
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s); // ¶ÁÈ¡²ÎÊı
//å‘é€è¯»å–è„‰å†²æ•°æŒ‡ä»¤
void Emm_V5_Read_Step_Cmd(uint8_t addr);
//å°†å½“å‰çš„ä½ç½®è§’åº¦æ¸…é›¶
void Emm_V5_Clear_Step(uint8_t addr);
//¶ÁÈ¡ËÙ¶È
void Emm_V5_Read_V_Cmd(uint8_t addr);

void Emm_V5_Modify_Ctrl_Mode(uint8_t addr, bool svF, uint8_t ctrl_mode); // ·¢ËÍÃüÁîĞŞ¸Ä¿ª»·/±Õ»·¿ØÖÆÄ£Ê½
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF); // µç»úÊ¹ÄÜ¿ØÖÆ
//é€Ÿåº¦æ¨¡å¼æ§åˆ¶
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF); // ËÙ¶ÈÄ£Ê½¿ØÖÆ
//ä½ç½®æ¨¡å¼æ§åˆ¶
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool raF, bool snF); // Î»ÖÃÄ£Ê½¿ØÖÆ
//è®©ç”µæœºç«‹åˆ»åœä¸‹
void Emm_V5_Stop_Now(uint8_t addr, bool snF); // ÈÃµç»úÁ¢¼´Í£Ö¹ÔË¶¯

void Emm_V5_Synchronous_motion(uint8_t addr); // ´¥·¢¶à»úÍ¬²½¿ªÊ¼ÔË¶¯
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF); // ÉèÖÃµ²È¦»ØÁãµÄÁãµãÎ»ÖÃ
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode, uint8_t o_dir, uint16_t o_vel, uint32_t o_tm, uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF); // ĞŞ¸Ä»ØÁã²ÎÊı
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF); // ·¢ËÍÃüÁî´¥·¢»ØÁã
void Emm_V5_Origin_Interrupt(uint8_t addr); // Ç¿ÖÆÖĞ¶Ï²¢ÍË³ö»ØÁã

#endif
