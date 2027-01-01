/*
 * 用合成的信号检查 CW、RTTY 和 PSK31 的解码正确率。
 *
 * 信号、白噪声和频偏在 10 kHz 的复数基带上合成，经过与芯片补丁相同的单音滤波（时间常数 1.6 ms），
 * 再按固件的方式采样：每 1 或 2 ms 一次，实部和虚部相隔 0.29 ms，时间有抖动，每 100 ms 丢一次。
 * 信噪比按业余电台的习惯，以 2.5 kHz 带宽内的噪声计算。没有模拟芯片的增益控制和短波的衰落。
 */
#include <complex.h>
#include <math.h>
#include <stdlib.h>
#include "gd32f10x.h"
#include "decoder.h"
#include "test.h"

#define FS 10000
#define PI 3.14159265358979

typedef struct {
	DecoderKind kind;
	int rtty;
	double speed;  /* CW：每分钟单词数 */
	double snr;    /* dB，2.5 kHz */
	double offset; /* Hz */
	bool reverse, mirrored;
	double fade;   /* 强度变化的深度 0-1，周期 3 s */
	int period;    /* us */
	double swing;  /* CW 点划长短的随机变化 */
	unsigned seed;
} signal_t;

static double gauss(void)
{
	double a = (rand() + 1.0) / (RAND_MAX + 2.0), b = rand() / (double)RAND_MAX;
	return sqrt(-2 * log(a)) * cos(2 * PI * b);
}

/* ---- 发送 ---- */

static double complex *wave;
static int wave_n, wave_max;
static double phase;

static void emit(double amp, double hz, double ms)
{
	static double rest;
	double n = ms * FS / 1000 + rest;
	int k = (int)n;
	rest = n - k;
	for (int i = 0; i < k; i++) {
		if (wave_n == wave_max)
			wave = realloc(wave, sizeof *wave * (size_t)(wave_max = wave_max * 2 + 100000));
		phase += 2 * PI * hz / FS;
		wave[wave_n++] = amp * cexp(I * phase);
	}
}

static const char *const morse[128] = {
	['A'] = ".-", ['B'] = "-...", ['C'] = "-.-.", ['D'] = "-..", ['E'] = ".", ['F'] = "..-.", ['G'] = "--.", ['H'] = "....",
	['I'] = "..", ['J'] = ".---", ['K'] = "-.-", ['L'] = ".-..", ['M'] = "--", ['N'] = "-.", ['O'] = "---", ['P'] = ".--.",
	['Q'] = "--.-", ['R'] = ".-.", ['S'] = "...", ['T'] = "-", ['U'] = "..-", ['V'] = "...-", ['W'] = ".--", ['X'] = "-..-",
	['Y'] = "-.--", ['Z'] = "--..", ['0'] = "-----", ['1'] = ".----", ['2'] = "..---", ['3'] = "...--", ['4'] = "....-",
	['5'] = ".....", ['6'] = "-....", ['7'] = "--...", ['8'] = "---..", ['9'] = "----.", ['/'] = "-..-.", ['='] = "-...-", ['+'] = ".-.-.",
};

static void send_cw(const signal_t *s, const char *text)
{
	double dot = 1200 / s->speed;
	for (; *text; text++) {
		if (*text == ' ') {
			emit(0, s->offset, 4 * dot);
			continue;
		}
		for (const char *m = morse[(int)*text]; *m; m++) {
			double w = 1 + s->swing * (2.0 * rand() / RAND_MAX - 1);
			emit(1, s->offset, (*m == '-' ? 3 : 1) * dot * w);
			emit(0, s->offset, dot * (2 - w));
		}
		emit(0, s->offset, 2 * dot);
	}
}

static void rtty_code(const signal_t *s, int code)
{
	const RttyMode *m = &RttyModes[s->rtty];
	double half = m->shift / 2.0, bit = m->bitTime / 1000.0;
	double mark = s->offset + (s->reverse ? -half : half), space = s->offset - (s->reverse ? -half : half);
	emit(1, space, bit);
	for (int i = 0; i < 5; i++)
		emit(1, code >> i & 1 ? mark : space, bit);
	emit(1, mark, 1.5 * bit);
}

static void send_rtty(const signal_t *s, const char *text)
{
	static const char let[] = "\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\0MXV\0", fig[] = "\0003\n- '87\r\0" "4\0,!:(5+)2#6019?&\0./=\0";
	bool figs = false;
	double half = RttyModes[s->rtty].shift / 2.0;
	emit(1, s->offset + (s->reverse ? -half : half), 300);
	rtty_code(s, 31);
	for (; *text; text++) {
		const char *l = memchr(let, *text, 32), *f = memchr(fig, *text, 32);
		if (*text == ' ') {
			rtty_code(s, 4);
			figs = false;
		} else if (l) {
			if (figs)
				rtty_code(s, 31);
			figs = false;
			rtty_code(s, (int)(l - let));
		} else if (f) {
			if (!figs)
				rtty_code(s, 27);
			figs = true;
			rtty_code(s, (int)(f - fig));
		}
	}
}

/* 与 decoder.c 中的表分开列出，取自 PSK31 的公开规格 */
static const char *const vari[95] = {
	"1", "111111111", "101011111", "111110101", "111011011", "1011010101", "1010111011", "101111111", "11111011", "11110111",
	"101101111", "111011111", "1110101", "110101", "1010111", "110101111", "10110111", "10111101", "11101101", "11111111",
	"101110111", "101011011", "101101011", "110101101", "110101011", "110110111", "11110101", "110111101", "111101101", "1010101",
	"111010111", "1010101111", "1010111101", "1111101", "11101011", "10101101", "10110101", "1110111", "11011011", "11111101",
	"101010101", "1111111", "111111101", "101111101", "11010111", "10111011", "11011101", "10101011", "11010101", "111011101",
	"10101111", "1101111", "1101101", "101010111", "110110101", "101011101", "101110101", "101111011", "1010101101", "111110111",
	"111101111", "111111011", "1010111111", "101101101", "1011011111", "1011", "1011111", "101111", "101101", "11", "111101",
	"1011011", "101011", "1101", "111101011", "10111111", "11011", "111011", "1111", "111", "111111", "110111111", "10101", "10111",
	"101", "110111", "1111011", "1101011", "11011111", "1011101", "111010101", "1010110111", "110111011", "1010110101", "1011010111",
};

static void psk_bits(const signal_t *s, const char *bits)
{
	static double sign = 1;
	int n = 32 * FS / 1000;
	for (; *bits; bits++) {
		double next = *bits == '1' ? sign : -sign;
		/* 每个符号从上一个相位平滑过渡到下一个：翻转时为半个余弦 */
		int from = wave_n;
		emit(1, s->offset, 32);
		for (int i = 0; i < n && from + i < wave_n; i++)
			wave[from + i] *= (sign + next) / 2 + (sign - next) / 2 * cos(PI * i / n);
		sign = next;
	}
}

static void send_psk(const signal_t *s, const char *text)
{
	for (int i = 0; i < 40; i++)
		psk_bits(s, "0");
	for (; *text; text++) {
		psk_bits(s, vari[*text - ' ']);
		psk_bits(s, "00");
	}
	for (int i = 0; i < 10; i++)
		psk_bits(s, "0");
}

/* ---- 接收 ---- */

static char got[20000];
static DecoderStatus mid;  /* 信号快结束时的状态 */

static void receive(const signal_t *s)
{
	double noise = pow(10, -s->snr / 20) * sqrt(FS / 2500.0) / sqrt(2), a = 1 - exp(-1.0 / (FS * 0.0016)), scale = 8000;
	double complex y = 0, mem[16] = { 0 };
	int next = 0, n = 0, count = 0;
	uint32_t base = 4294000000u; /* 一开始就经过回绕 */
	int period = s->period ? s->period : s->kind == DECODER_RTTY && s->rtty ? 1000 : 2000;
	DecoderConfig config = { s->kind, (uint8_t)s->rtty, s->reverse, s->mirrored };
	int16_t re = 0;
	uint32_t t_re = 0;
	bool half = false;
	Decoder_Start(&config);
	for (int k = 0; k < wave_n; k++) {
		double fade = 1 - s->fade * (0.5 + 0.5 * sin(2 * PI * k / (3.0 * FS)));
		double complex x = wave[k] * fade + noise * (gauss() + I * gauss());
		if (s->mirrored)
			x = conj(x);
		y += (x - y) * a;
		mem[k % 16] = y;
		long us = k * (1000000L / FS);
		if (half && us >= (long)t_re + 290) {
			double im = scale * cimag(y);
			im = im > 32767 ? 32767 : im < -32768 ? -32768 : im;
			char c = Decoder_Feed(base + t_re, re, (int16_t)im);
			if (c && n < (int)sizeof got - 1)
				got[n++] = c;
			half = false;
		}
		if (!half && us >= next) {
			double r = scale * creal(y);
			next += period;
			if (++count % (100000 / period) == 0)
				continue; /* 丢一次 */
			if (rand() % 8 == 0 && us < next - 700) { /* 被主循环的命令推迟 */
				static int late;
				late = !late;
				if (late) {
					next -= period - 400;
					continue;
				}
			}
			re = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
			t_re = (uint32_t)us;
			half = true;
		}
		if (k == wave_n - FS * 3)
			mid = Decoder_Status();
	}
	got[n] = 0;
}

/* 最少要改几个字，除以原文的长度 */
static double errors(const char *want, const char *have)
{
	size_t n = strlen(want), m = strlen(have);
	int *row = calloc(m + 1, sizeof *row);
	for (size_t j = 0; j <= m; j++)
		row[j] = 0; /* 原文之前多出的不算，另外检查 */
	for (size_t i = 1; i <= n; i++) {
		int diag = row[0];
		row[0] = (int)i;
		for (size_t j = 1; j <= m; j++) {
			int best = diag + (want[i - 1] != have[j - 1]);
			diag = row[j];
			if (row[j] + 1 < best) best = row[j] + 1;
			if (row[j - 1] + 1 < best) best = row[j - 1] + 1;
			row[j] = best;
		}
	}
	int best = row[m];
	for (size_t j = 0; j <= m; j++)
		if (row[j] < best) best = row[j];
	free(row);
	return (double)best / n;
}

static const char text_cw[] = "VVV VVV CQ CQ CQ DE BY1AA BY1AA PSE K = QRL DE JA1XYZ UR RST 599 599 NAME HIRO QTH TOKYO = TNX FER QSO 73 73 SK";
static const char text_rtty[] = "RYRYRYRY CQ CQ CQ DE BY1AA BY1AA PSE K THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 1234567890 UR RST 599 599 BK";
static const char text_psk[] = "CQ CQ CQ de BY1AA BY1AA pse k. The quick brown fox jumps over the lazy dog, 0123456789 (test) ur RST 599 OK? 73!";

static double try(const signal_t *s)
{
	const char *text = s->kind == DECODER_CW ? text_cw : s->kind == DECODER_RTTY ? text_rtty : text_psk;
	srand(s->seed + 1);
	wave_n = 0;
	emit(0, 0, 1500);
	if (s->kind == DECODER_CW) send_cw(s, text);
	else if (s->kind == DECODER_RTTY) send_rtty(s, text);
	else send_psk(s, text);
	emit(0, 0, 3000);
	receive(s);
	return errors(text, got);
}

static double average(signal_t s, int runs)
{
	double sum = 0;
	for (int i = 0; i < runs; i++) {
		s.seed = (unsigned)i * 7919;
		sum += try(&s);
	}
	return sum / runs;
}

TEST(decoder_report)
{
	if (!getenv("REPORT"))
		return;
	static const double db[] = { 30, 15, 10, 6, 3, 0, -3, -6, -9 };
	static const struct { const char *name; signal_t s; } row[] = {
		{ "CW 12", { .kind = DECODER_CW, .speed = 12 } },
		{ "CW 20", { .kind = DECODER_CW, .speed = 20 } },
		{ "CW 20 swing", { .kind = DECODER_CW, .speed = 20, .swing = 0.25 } },
		{ "CW 20 +50Hz", { .kind = DECODER_CW, .speed = 20, .offset = 50 } },
		{ "CW 30", { .kind = DECODER_CW, .speed = 30 } },
		{ "CW 40", { .kind = DECODER_CW, .speed = 40 } },
		{ "CW 20 fade", { .kind = DECODER_CW, .speed = 20, .fade = 0.7 } },
		{ "RTTY 45", { .kind = DECODER_RTTY, .rtty = 0 } },
		{ "RTTY 45 +20", { .kind = DECODER_RTTY, .rtty = 0, .offset = 20 } },
		{ "RTTY 45 -40", { .kind = DECODER_RTTY, .rtty = 0, .offset = -40 } },
		{ "RTTY 50/450", { .kind = DECODER_RTTY, .rtty = 1 } },
		{ "RTTY 75", { .kind = DECODER_RTTY, .rtty = 2 } },
		{ "PSK31", { .kind = DECODER_PSK } },
		{ "PSK31 +15", { .kind = DECODER_PSK, .offset = 15 } },
		{ "PSK31 -40", { .kind = DECODER_PSK, .offset = -40 } },
	};
	printf("%-12s", "error %");
	for (unsigned j = 0; j < sizeof db / sizeof db[0]; j++) printf("%7.0fdB", db[j]);
	printf("\n");
	for (unsigned i = 0; i < sizeof row / sizeof row[0]; i++) {
		if (getenv("ROW") && !strstr(row[i].name, getenv("ROW")))
			continue;
		printf("%-12s", row[i].name);
		for (unsigned j = 0; j < sizeof db / sizeof db[0]; j++) {
			signal_t s = row[i].s;
			s.snr = db[j];
			printf("%9.1f", 100 * average(s, 4));
		}
		printf("   snr %d off %d wpm %d lock %d\n", mid.snr, mid.offset, mid.speed, mid.locked);
		fflush(stdout);
	}
}

/* 只有噪声时不应输出多少文字，也不应显示锁定 */
static int noise_only(DecoderKind kind, int rtty, int seconds, int *locked)
{
	signal_t s = { .kind = kind, .rtty = rtty, .snr = 0, .seed = 5 };
	srand(77);
	wave_n = 0;
	emit(0, 0, seconds * 1000.0);
	*locked = 0;
	receive(&s);
	*locked = mid.locked;
	return (int)strlen(got);
}

TEST(decoder_noise_report)
{
	if (!getenv("REPORT"))
		return;
	for (int k = 0; k < 5; k++) {
		int locked, n = noise_only(k < 3 ? DECODER_RTTY : k == 3 ? DECODER_CW : DECODER_PSK, k < 3 ? k : 0, 60, &locked);
		printf("kind %d: %d chars in 60 s, lock %d  [%.60s]\n", k, n, locked, got);
	}
}

/* ---- 每次都运行的检查 ---- */

static void expect(const char *name, signal_t s, double max)
{
	double e = average(s, 2);
	printf("    %-28s %5.0f dB  %.1f%% errors\n", name, s.snr, 100 * e);
	CHECK(e <= max);
}

TEST(decoder_cw)
{
	static const int wpm[] = { 8, 12, 20, 30, 40 };
	for (int i = 0; i < 5; i++) {
		char name[32];
		snprintf(name, sizeof name, "CW %d WPM", wpm[i]);
		expect(name, (signal_t){ .kind = DECODER_CW, .speed = wpm[i], .snr = 20 }, 0.03);
		CHECK(mid.locked);
		CHECK(abs(mid.speed - wpm[i]) <= 1 + wpm[i] / 10);
		expect(name, (signal_t){ .kind = DECODER_CW, .speed = wpm[i], .snr = 0 }, 0.1);
	}
}

TEST(decoder_cw_hand_sent)
{
	expect("CW 20 WPM, uneven", (signal_t){ .kind = DECODER_CW, .speed = 20, .snr = 6, .swing = 0.25 }, 0.05);
	expect("CW 20 WPM, fading", (signal_t){ .kind = DECODER_CW, .speed = 20, .snr = 15, .fade = 0.7 }, 0.05);
}

TEST(decoder_cw_offset)
{
	expect("CW 20 WPM, 50 Hz high", (signal_t){ .kind = DECODER_CW, .speed = 20, .snr = 6, .offset = 50 }, 0.05);
	CHECK(mid.offsetValid && abs(mid.offset - 50) <= 10);
	expect("CW 20 WPM, 50 Hz high, mirror", (signal_t){ .kind = DECODER_CW, .speed = 20, .snr = 6, .offset = 50, .mirrored = true }, 0.05);
	CHECK(mid.offsetValid && abs(mid.offset - 50) <= 10);
}

TEST(decoder_rtty)
{
	for (int m = 0; m < RTTY_MODE_NUM; m++) {
		expect(RttyModes[m].name, (signal_t){ .kind = DECODER_RTTY, .rtty = m, .snr = 20 }, 0.005);
		CHECK(mid.locked);
		expect(RttyModes[m].name, (signal_t){ .kind = DECODER_RTTY, .rtty = m, .snr = 3 }, 0.02);
	}
	expect("45/170, 40 Hz low", (signal_t){ .kind = DECODER_RTTY, .snr = 6, .offset = -40 }, 0.02);
	CHECK(abs(mid.offset + 40) <= 12);
}

TEST(decoder_rtty_reverse)
{
	expect("45/170 reversed", (signal_t){ .kind = DECODER_RTTY, .snr = 10, .reverse = true }, 0.01);
	expect("45/170 mirrored", (signal_t){ .kind = DECODER_RTTY, .snr = 10, .mirrored = true }, 0.01);
	expect("50/450 both", (signal_t){ .kind = DECODER_RTTY, .rtty = 1, .snr = 10, .mirrored = true, .reverse = true }, 0.01);
}

TEST(decoder_psk31)
{
	expect("PSK31", (signal_t){ .kind = DECODER_PSK, .snr = 20 }, 0.005);
	CHECK(mid.locked);
	expect("PSK31", (signal_t){ .kind = DECODER_PSK, .snr = 0 }, 0.03);
	expect("PSK31, 15 Hz high", (signal_t){ .kind = DECODER_PSK, .snr = 3, .offset = 15 }, 0.02);
	CHECK(abs(mid.offset - 15) <= 4);
	expect("PSK31, 40 Hz low, mirrored", (signal_t){ .kind = DECODER_PSK, .snr = 10, .offset = -40, .mirrored = true }, 0.02);
	CHECK(abs(mid.offset + 40) <= 4);
}

TEST(decoder_stays_quiet_on_noise)
{
	static const struct { DecoderKind kind; int rtty; const char *name; } k[] = {
		{ DECODER_CW, 0, "CW" }, { DECODER_RTTY, 0, "RTTY 45/170" }, { DECODER_RTTY, 1, "RTTY 50/450" },
		{ DECODER_RTTY, 2, "RTTY 75/170" }, { DECODER_PSK, 0, "PSK31" },
	};
	for (int i = 0; i < 5; i++) {
		int locked, n = noise_only(k[i].kind, k[i].rtty, 60, &locked);
		printf("    %-12s %d characters in 60 s of noise\n", k[i].name, n);
		CHECK(n <= 10);
		CHECK(!locked);
	}
}

TEST(decoder_angle_and_sine)
{
	for (int a = 0; a < 65536; a += 37) {
		double r = a * 2 * PI / 65536;
		int d = (int16_t)(Decoder_Angle((int16_t)lround(20000 * cos(r)), (int16_t)lround(20000 * sin(r))) - a);
		CHECK(abs(d) <= 50); /* 0.27 度 */
	}
	CHECK_EQ(Decoder_Angle(0, 0), 0);
	CHECK_EQ(Decoder_Angle(-32768, 0), 32768);
	CHECK(fabs(Decoder_Magnitude(-32768, -32768) - 46341) < 1);
}

/* ---- 整机：从芯片内存到屏幕 ---- */

static double complex from_wave(double t)
{
	int k = (int)((t - 1) * FS); /* 开机后 1 秒开始发送，之后循环 */
	return k < 0 || !wave_n ? 0 : wave[k % wave_n];
}

enum { M_CW = 4, M_RTTY = 6, M_PSK = 7 };

static void boot_sw(int khz, int mode, int flags, double carrier, const signal_t *s, const char *text)
{
	uint8_t *d = &sim_eeprom[0][0x28], sum = 0;
	static const uint8_t data[17] = { 0xD1, 0, 0, 0, 0, 5, 40, 27, 15, 80, 4, 70, 1 };
	sim_eeprom_defaults();
	memcpy(d, data, sizeof data);
	d[3] = (uint8_t)mode;
	d[10] |= (uint8_t)flags;
	for (int i = 0; i < 17; i++)
		sum += d[i];
	d[17] = sum;
	if (sim_chip_v205) {
		sim_eeprom[0][35] = 2;
		sim_eeprom[0][36] = 5;
	}
	sim_eeprom[0][0x40] = 2;
	sim_eeprom[0][0x45] = (uint8_t)(khz >> 8);
	sim_eeprom[0][0x46] = (uint8_t)khz;
	srand(3);
	wave_n = 0;
	if (text) {
		if (s->kind == DECODER_CW) send_cw(s, text);
		else if (s->kind == DECODER_RTTY) send_rtty(s, text);
		else send_psk(s, text);
		emit(0, 0, 1000);
	}
	sim_set_signal(carrier, from_wave, 0.15);
	sim_boot();
}

static int shift_reg(void) { return sim_tuner_memory(sim_chip_v205 ? 0x17B9 : 0x07F9); }

static void knobs(int down, int turn)
{
	sim_press(KEY_OK);
	while (down-- > 0)
		sim_press(KEY_DOWN);
	sim_turn_left_knob(turn);
}

TEST(text_cw_on_screen)
{
	signal_t s = { .kind = DECODER_CW, .speed = 20 };
	boot_sw(7020, M_CW, 0, 7020000, &s, text_cw);
	CHECK(sim_screen_has("find signal"));
	sim_screen_save("text_cw_empty");
	sim_run(20000);
	CHECK(sim_screen_has("CQ CQ CQ DE BY1AA BY1AA"));
	sim_run(30000);
	sim_screen_save("text_cw");
	CHECK(sim_screen_has("599 NAME HIRO"));
	sim_press(KEY_OK);
	sim_screen_save("panel_text_cw");
	CHECK(sim_screen_has("OK:EXIT"));
	sim_press(KEY_OK);
	CHECK(sim_screen_has("NAME HIRO")); /* 返回后文字还在 */
	sim_long_press(KEY_UP);
	CHECK(!sim_screen_has("NAME HIRO"));
	CHECK_EQ(sim_bus_collisions(), 0);
	CHECK_EQ(sim_stuck_irqs(), 0);
}

TEST(text_cw_can_be_switched_off)
{
	signal_t s = { .kind = DECODER_CW, .speed = 20 };
	boot_sw(7020, M_CW, 0, 7020000, &s, text_cw);
	sim_press(KEY_OK);
	sim_press(KEY_UP); /* 最后一项 */
	sim_turn_left_knob(-1);
	sim_press(KEY_OK);
	CHECK(!sim_screen_has("WPM"));
	CHECK(!sim_screen_has("find signal"));
	sim_run(300);
	CHECK_EQ(sim_eeprom[0][0x28 + 10] & 0x08, 0x08);
	sim_press(KEY_OK);
	sim_press(KEY_OK);
	sim_turn_left_knob(-1); /* LSB */
	sim_press(KEY_OK);
	CHECK(sim_screen_has("LSB"));
}

TEST(text_rtty_modes_and_reverse)
{
	signal_t s = { .kind = DECODER_RTTY, .rtty = 1, .reverse = true };
	sim_chip_v205 = true;
	boot_sw(10100, M_RTTY, 0, 10100000 - 225, &s, text_rtty); /* 显示的是较高的音 */
	sim_screen_save("text_rtty_empty");
	CHECK(sim_screen_has("find signal"));
	sim_run(3000);
	CHECK(!sim_screen_has("BY1AA"));
	knobs(1, 1); /* 50/450 */
	sim_press(KEY_DOWN);
	sim_turn_left_knob(1); /* REV */
	sim_screen_save("panel_text_rtty");
	sim_press(KEY_OK);
	sim_run(22000);
	CHECK(sim_screen_has("QUICK BROWN FOX"));
	CHECK(sim_screen_has("1234567890"));
	sim_screen_save("text_rtty");
	sim_rtc_alarm();
	sim_run(50);
	CHECK_EQ(sim_eeprom[0][0x28 + 10], 4 | 1 << 4 | 1 << 6);
	CHECK_EQ(sim_eeprom[0][0x28 + 3], M_RTTY);
}

TEST(text_psk_on_screen)
{
	signal_t s = { .kind = DECODER_PSK };
	boot_sw(14070, M_PSK, 0, 14070000, &s, text_psk);
	sim_run(38000);
	CHECK(sim_screen_has("quick brown fox jumps"));
	sim_screen_save("text_psk");
	sim_press(KEY_OK);
	sim_screen_save("panel_text_psk");
}

/* 长按下键，把偏离几百 Hz 的信号调准 */
static void check_find(int mode, signal_t s, const char *text, double off, double center)
{
	boot_sw(7030, mode, 0, 7030000 + off - center, &s, text);
	sim_run(300);
	int before = shift_reg(), tune = sim_tuned_freq();
	sim_long_press(KEY_DOWN);
	sim_run(3500);
	double moved = (sim_tuned_freq() - tune) * 1000 + (int16_t)(shift_reg() - before) * 40612.0 / 65536;
	printf("    wanted %+.0f Hz, moved %+.0f Hz\n", off, moved);
	CHECK(fabs(moved - off) <= 15);
}

TEST(text_find_cw) { check_find(M_CW, (signal_t){ .kind = DECODER_CW, .speed = 20 }, text_cw, 430, 0); }
TEST(text_find_cw_low) { check_find(M_CW, (signal_t){ .kind = DECODER_CW, .speed = 12 }, text_cw, -370, 0); }
TEST(text_find_psk) { check_find(M_PSK, (signal_t){ .kind = DECODER_PSK }, text_psk, -260, 0); }
TEST(text_find_rtty) { check_find(M_RTTY, (signal_t){ .kind = DECODER_RTTY }, text_rtty, 310, 85); }
TEST(text_find_rtty_low) { check_find(M_RTTY, (signal_t){ .kind = DECODER_RTTY }, text_rtty, -230, 85); }
TEST(text_find_nothing)
{
	boot_sw(7030, M_CW, 0, 7030000, NULL, NULL);
	sim_run(300);
	int before = shift_reg();
	sim_long_press(KEY_DOWN);
	sim_run(300); /* 找的过程在按住时已经完成 */
	CHECK(sim_screen_has("NO SIGNAL"));
	sim_screen_save("text_no_signal");
	CHECK_EQ(shift_reg(), before);
	sim_run(2500);
	CHECK(!sim_screen_has("NO SIGNAL"));
}

/* 换到别的台另起一行，切换波段后停止采样，传输出错时不受影响 */
TEST(text_survives_errors_and_band_change)
{
	signal_t s = { .kind = DECODER_CW, .speed = 20 };
	boot_sw(7020, M_CW, 0, 7020000, &s, text_cw);
	sim_run(5000);
	sim_bus_fail = 50;
	sim_run(15000);
	CHECK(sim_screen_has("BY1AA"));
	sim_press(KEY_MENU); /* 菜单打开时继续解码 */
	sim_run(8000);
	sim_press(KEY_MENU);
	CHECK(sim_screen_has("QRL DE"));
	sim_long_press(KEY_STEP); /* FM */
	sim_run(1500);
	CHECK(!sim_screen_has("WPM"));
	CHECK_EQ(sim_bus_collisions(), 0);
}
