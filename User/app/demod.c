/*
	SSB噪声电平的算法来自 TEF6686_ESP32 的 TEF6686::updateLevel()，
	https://github.com/PE5PVB/TEF6686_ESP32 ，版本 c732048，Copyright (C) PE5PVB 及其贡献者，
	按 GNU General Public License 第3版或更新版本授权，全文见 LICENSES/GPL-3.0.txt。
*/
#include "demod.h"
#include "radio.h"
#include "settings.h"
#include "air.h"
#include "math.h"

#define COUNT(table)	(sizeof(table)/sizeof(table[0]))

/****************************解调方式****************************/

bool Demod_Supported(void)
{
	return TEF_ExtSupported(gSettings.tunerHw, gSettings.tunerSw);
}

bool Demod_Allowed(TEF_Demod mode)
{
	if(mode == TEF_DEMOD_AM)
		return true;
	if(gRadio.band == BAND_FM || !Demod_Supported())
		return false;
	return gRadio.band == BAND_SW || gRadio.band == BAND_AIR || mode == TEF_DEMOD_SAM;	//LW和MW只有AM和SAM
}

#define SLOT(band)	((band) == BAND_AIR ? 3 : (band))

TEF_Demod Demod_Of(uint8_t band)
{
	if(band == BAND_FM || !Demod_Supported())
		return TEF_DEMOD_AM;
	uint8_t mode = gSettings.demod[SLOT(band)];
	return (mode < TEF_DEMOD_NUM) ? (TEF_Demod)mode : TEF_DEMOD_AM;
}

TEF_Demod Demod_Current(void)
{
	return Demod_Of(gRadio.band);
}

const char *Demod_Name(TEF_Demod mode)
{
	static const char *const name[TEF_DEMOD_NUM] = { "AM", "SAM", "USB", "LSB", "CW", "NFM" };
	return name[mode];
}

void Demod_Select(int8_t dir)
{
	int8_t mode = Demod_Current() + dir;
	if(mode < 0 || mode >= TEF_DEMOD_NUM || !Demod_Allowed((TEF_Demod)mode))
		return;
	gSettings.demod[SLOT(gRadio.band)] = mode;
}

/****************************带宽****************************/

static const uint16_t WidthFM[] =
{ 0,56,64,72,84,97,114,133,151,168,184,200,217,236,254,287,311 };
static const uint16_t WidthAM[] = { 30,40,60,80 };
static const uint16_t WidthSSB[] = { 15,21,27,40 };
static const uint16_t WidthCW[] = { 2,15,21,27 };

#define LIST(table)	(FilterList){ table, COUNT(table), 0 }

static uint8_t *FilterValue(void)
{
	switch(Demod_Current())
	{
		case TEF_DEMOD_SAM:	return &gSettings.samFilter;
		case TEF_DEMOD_USB:
		case TEF_DEMOD_LSB:	return &gSettings.ssbFilter;
		case TEF_DEMOD_CW:	return &gSettings.cwFilter;
		case TEF_DEMOD_NFM:	return &gSettings.nfmFilter;
		default:		return (gRadio.band == BAND_AIR) ? &gRadio.airFilter : &gRadio.amFilter;
	}
}

FilterList Demod_Filters(void)
{
	FilterList list;
	uint16_t value;
	if(gRadio.band == BAND_FM)
	{
		list = LIST(WidthFM);
		value = gRadio.fmFilter;
	}
	else
	{
		TEF_Demod mode = Demod_Current();
		value = *FilterValue();
		if(mode == TEF_DEMOD_CW)
			list = LIST(WidthCW);
		else if(Demod_IsSSB(mode))
			list = LIST(WidthSSB);
		else
			list = LIST(WidthAM);
	}
	while(list.sel < list.num - 1 && list.width[list.sel] < value)
		list.sel++;
	return list;
}

bool Demod_SelectFilter(int8_t dir)
{
	FilterList list = Demod_Filters();
	if((dir < 0 && list.sel == 0) || (dir > 0 && list.sel >= list.num - 1))
		return false;
	if(gRadio.band == BAND_FM)
		gRadio.fmFilter = list.width[list.sel + dir];
	else
		*FilterValue() = list.width[list.sel + dir];
	return true;
}

/****************************噪声电平****************************/

#define PHASE_READS	8	//每次读几个相位
#define PHASE_UNIT	(3.14159265f / 32768)

static volatile bool flagTick = false;

//以下在换台后重新开始
static float real, imaginary;	//相位变化的平均方向，长度表示有没有载波
static float average;		//SSB的平均电平
static float lowest, lowestBefore;	//最近两段时间的最低电平，当作噪声
static float floorSet;		//写入芯片的最低电平，换台时保留
static uint8_t count;

void Demod_Reset(bool restarted)
{
	real = imaginary = average = 0;
	lowest = lowestBefore = 0;
	count = 0;
	if(restarted)
		floorSet = 0;
}

//有载波时，相隔时间相同的两次读数之间相位的变化也相同；只有噪声时是随机的。
//返回0到1，噪声为0到0.3，有台为0.6到1
static float MeasureCarrier(void)
{
	float c = 0, s = 0;
	uint16_t last = TEF_ReadPhase();
	for(uint8_t i = 1; i < PHASE_READS; i++)
	{
		uint16_t phase = TEF_ReadPhase();
		float turn = (int16_t)(phase - last) * PHASE_UNIT;
		c += cosf(turn);
		s += sinf(turn);
		last = phase;
	}
	real += (c / (PHASE_READS - 1) - real) * 0.3f;
	imaginary += (s / (PHASE_READS - 1) - imaginary) * 0.3f;
	return sqrtf(real*real + imaginary*imaginary);
}

static void UpdateSSB(float carrier)
{
	float now = TEF_ReadAudioLevel();
	if(now < 0)
		return;
	average += (now - average) * (average == 0 ? 1 : 0.3f);
	if(count < 5)	//换台后等待稳定
	{
		count++;
		return;
	}
	if(carrier > 0.5f)
		return;
	if(lowest == 0 || average < lowest)
		lowest = average;
	if(++count >= 35)	//每3s一段
	{
		count = 5;
		lowestBefore = lowest;
		lowest = average;
	}
	float noise = (lowestBefore == 0 || lowest < lowestBefore) ? lowest : lowestBefore;
	float level = noise * 5;
	if(lowestBefore == 0 && level >= floorSet)	//时间太短，还不能确定是噪声还是信号
		return;
	if(floorSet == 0 || level > floorSet * 1.12f || level < floorSet * 0.89f)
	{
		TEF_SetNoiseFloor(level);
		floorSet = level;
	}
}

void Demod_Background(void)
{
	static uint8_t toneTimer = 0;
	if(!flagTick)
		return;
	flagTick = false;
	
	TEF_Demod mode = Demod_Current();
	if(gRadio.band == BAND_FM || mode == TEF_DEMOD_AM || mode == TEF_DEMOD_NFM || gRadio.muted)	//搜台和扫描期间也是静音
		return;
	
	float carrier = MeasureCarrier();
	if(mode == TEF_DEMOD_SAM)
		TEF_FollowCarrier();
	UpdateSSB(carrier);
	if(mode == TEF_DEMOD_CW && gSettings.cwFilter == WidthCW[0] && ++toneTimer >= 3)
	{
		toneTimer = 0;
		TEF_UpdateTone();
	}
}

void Demod_Tick100ms(void)
{
	flagTick = true;
}
