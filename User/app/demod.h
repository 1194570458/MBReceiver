#ifndef __DEMOD_H
#define __DEMOD_H

//解调方式和带宽

#include "gd32f10x.h"
#include "stdbool.h"
#include "tef668x.h"

/*
	每个波段分别记住解调方式。顺序与EEPROM中的一致，不要改动：
		0 LW, 1 MW, 2 SW, 3 航空波段, 4 保留
	FM波段不使用
*/
TEF_Demod Demod_Of(uint8_t band);	//该波段使用的解调方式
TEF_Demod Demod_Current(void);
bool Demod_Supported(void);			//芯片是否支持AM以外的解调方式和附加的带宽
bool Demod_Allowed(TEF_Demod mode);		//当前波段是否可以使用
const char *Demod_Name(TEF_Demod mode);
void Demod_Select(int8_t dir);			//下一个或上一个可用的解调方式，只改变设置

static inline bool Demod_IsSSB(TEF_Demod mode)	//USB、LSB和CW，可以按10Hz调谐
{
	return mode == TEF_DEMOD_USB || mode == TEF_DEMOD_LSB || mode == TEF_DEMOD_CW;
}

//当前波段和解调方式可选的带宽，从窄到宽。FM单位kHz，0为自动；其余单位100Hz
typedef struct
{
	const uint16_t *width;
	uint8_t num;
	uint8_t sel;
} FilterList;
FilterList Demod_Filters(void);
bool Demod_SelectFilter(int8_t dir);	//只改变设置，没有变化时返回false

//SSB的增益控制需要知道噪声的大小，避免把噪声放大
void Demod_Reset(bool restarted);	//换台后重新测量。restarted表示解调方式也变了
void Demod_Background(void);	//在Radio_Background()中调用
void Demod_Tick100ms(void);	//在中断里调用

#endif
