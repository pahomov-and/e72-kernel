// SPDX-License-Identifier: GPL-2.0
/*
 * Nokia E6 battery, from the gazoo pmic adc (rapuyama_wdt.c owns the cbus).
 *
 * Symbian does all of this in ISASW's energy management (em_hal_*.c), which
 * doesn't run under Linux. Channels and scaling come from it: the hw channel
 * per measurement (em_hal_gazoo FUN_c62271be + the hw_ad table at
 * 0xc65d5d88) and the result of its own scaler (em_hal_adc_cal FUN_c622420c)
 * run on this phone's calibration (guest ram 0xc68127a4):
 *
 *   hw 8  battery voltage  mV = 2.0637 * raw + 2727 (within 6 mV of isasw)
 *   hw 2  battery ntc      kelvin, table below (raw / 16)
 *   hw 9  charger voltage  0 without a charger, ~248 on usb
 *
 * the optional charger phandle supplies charging status
 *
 * E5-00 ("nokia,rapuyama-e5-battery"): same isasw em stack, same hw_ad
 * channel table (0xc66775d8) and measurement switch (0xc6333424); its
 * scaler 0xc6334294 run on the E5's own calibration (data 0xc682ac5c, xor
 * 0xaa backup at 0xc682ae9c matches) gives
 *
 *   hw 8  battery voltage  mV = 2.04825 * raw + 2674.4 (within 2 mV)
 *   hw 2  battery ntc      kelvin, e5_btemp_k below
 *
 * and its battery monitor (em_batmon5.c) gives the E5 capacity curve and
 * the low battery poweroff, see e5_ocv and e5_cal.off_mv
 *
 * E5 battery current (em_hal_me_ibat.c, em_hal_gazoo 0xc63335a2): the gazoo
 * averages it in hardware. dev 2 reg 0x0c bits 7:0 = window in 250 ms units
 * (symbian: 20 = 5 s), dev 2 reg 0x0d = signed sum over the window, 0x7fff /
 * -0x8000 = no result. isasw: mA = -(sum / units) * 0.8030941611842105, i.e.
 * positive = drawn from the battery; here negative = discharging.
 * reg 0x0c bit 8 enables it (isasw 0xc63301c4 sets it after the window);
 * on the E5 it then runs continuously and 0x0d holds the last finished
 * window. symbian leaves it on or off and at 1 or 20 units, so linux sets
 * the 5 s window and enables it at probe.
 *
 * the capacity then uses the voltage without the load sag, v + |i| * r,
 * r = ibat_mohm measured on the phone (screen off idle 82 mA vs screen at
 * 255 + busy cpu 229 mA, 3 cycles: 20.6 mV / 147 mA = 140 mOhm). the low
 * battery poweroff keeps the real voltage
 */
#include <linux/devm-helpers.h>
#include <linux/ktime.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/soc/rapuyama-pmic.h>
#include <linux/soc/rapuyama-usb.h>
#include <linux/workqueue.h>

#define ADC_VBAT	8
#define ADC_BTEMP	2
#define ADC_VCHAR	9
#define VCHAR_MIN	50	/* raw, a charger is in */
#define RY_USB_DEFAULT_MA 500	/* charger in, no USB budget (wall charger, USB off since boot) */
#define VBAT_SAMPLES	4

#define IBAT_DEV	2
#define IBAT_WINDOW	0x0c	/* bits 7:0, 250 ms units */
#define IBAT_ON		BIT(8)
#define IBAT_UNITS	20	/* symbian's normal 5 s */
#define IBAT_SUM	0x0d
#define IBAT_NA_PER_LSB	803094	/* 0.8030941611842105 mA */

/* isasw's scaler at raw 0, 16, 32 ... 1008 and 1023, kelvin */
static const u16 btemp_k[] = {
	0, 405, 375, 359, 350, 342, 336, 331, 327, 323, 320, 317, 315, 312,
	310, 308, 306, 304, 302, 300, 298, 297, 295, 294, 292, 291, 290, 288,
	287, 285, 284, 283, 282, 280, 279, 278, 277, 276, 274, 273, 272, 271,
	269, 268, 267, 265, 264, 263, 261, 260, 258, 257, 255, 254, 252, 250,
	248, 245, 243, 240, 236, 232, 226, 217, 173,
};

static const u16 e5_btemp_k[] = {
	0, 383, 365, 353, 345, 338, 333, 329, 325, 322, 319, 316, 313, 311,
	309, 307, 305, 303, 301, 299, 298, 296, 295, 293, 292, 290, 289, 288,
	286, 285, 284, 283, 281, 280, 279, 278, 276, 275, 274, 273, 272, 270,
	269, 268, 267, 265, 264, 263, 261, 260, 258, 257, 255, 253, 251, 250,
	247, 245, 243, 240, 236, 232, 226, 217, 181,
};

/*
 * vbat mV = (raw * mul + add) / 10000, ntc kelvin per raw / 16.
 * no_charging: linux never charges this battery (E5: the bq2415x is not
 * programmed, charging stays in symbian), so a plugged cable is not a
 * reason to let the percentage rise: it only follows the voltage down, and
 * catches up in bigger steps when it is more than 5 % off (start value read right
 * after symbian charged, voltage still raised)
 */
struct ry_ocv {
	u16 mv;
	u8 pct;
};

/* rough open circuit voltage curve of a li-ion cell, mV -> % */
static const struct ry_ocv ocv[] = {
	{ 3300, 0 }, { 3500, 5 }, { 3600, 10 }, { 3700, 30 }, { 3750, 45 },
	{ 3800, 55 }, { 3850, 65 }, { 3900, 72 }, { 4000, 85 }, { 4100, 95 },
	{ 4200, 100 },
};

/*
 * E5 isasw em_batmon5.c: the battery table at 0xc6666770 (copied into the
 * live monitor state at 0xc682b328, same values there), 19 x {used mAh, mV}
 * from 0 mAh at 4179 mV to 1052 mAh at 3100 mV (BL-4D, 1200 mAh nominal,
 * 0xc66667c0). % = 100 * (1052 - used) / 1052, rounded
 */
static const struct ry_ocv e5_ocv[] = {
	{ 3240, 0 }, { 3319, 1 }, { 3395, 1 }, { 3479, 2 }, { 3566, 3 },
	{ 3636, 5 }, { 3662, 6 }, { 3681, 13 }, { 3716, 17 }, { 3750, 24 },
	{ 3776, 38 }, { 3816, 53 }, { 3853, 58 }, { 3948, 74 }, { 4052, 88 },
	{ 4158, 99 }, { 4179, 100 },
};

/*
 * off_mv: power off once the averaged voltage stays below it for OFF_POLLS
 * polls (0 = never). E5: 3300 mV = em_batmon5's low limit (default
 * 0xce4 at 0xc6335888, live 0xc682b1ae = 3300, setter 0xc6335f98 refuses
 * anything lower); it also wants 3400 mV at boot (0xc6335a0e)
 */
struct ry_bat_cal {
	u32 vbat_mul, vbat_add;
	bool no_charging;
	const u16 *btemp_k;
	unsigned int btemp_n;
	const struct ry_ocv *ocv;
	unsigned int ocv_n;
	u16 off_mv;
	bool ibat;	/* gazoo current meter, E5 only so far */
	u16 ibat_mohm;	/* battery + path resistance for the load sag */
	u32 full_uah;	/* the gauge: the charge of 100 % on the ocv curve's scale (charge_full until set) */
	u32 design_uah;	/* the battery's rated capacity (charge_full_design) */
};

static const struct ry_bat_cal e6_cal = {
	.vbat_mul = 20637, .vbat_add = 27272000,
	.btemp_k = btemp_k, .btemp_n = ARRAY_SIZE(btemp_k),
	.ocv = ocv, .ocv_n = ARRAY_SIZE(ocv),
};

static const struct ry_bat_cal e5_cal = {
	.vbat_mul = 20483, .vbat_add = 26744277,
	.no_charging = true,
	.btemp_k = e5_btemp_k, .btemp_n = ARRAY_SIZE(e5_btemp_k),
	.ocv = e5_ocv, .ocv_n = ARRAY_SIZE(e5_ocv),
	.off_mv = 3300,
	.ibat = true,
	.ibat_mohm = 140,
};

/*
 * Nokia E72 (fw 091.004), all from its isasw read on a ram dump:
 * - voltage: the scaler 0xc6336848 (measurement 1) run for raw 0..1023 fits
 *   mV = 2.06353 * raw + 2731.84 within 1.2 mV (the E5 line reads 68 mV low)
 * - ntc: the same scaler, measurement 5, at raw 0, 16 ... 1008, 1023
 * - em_batmon5 table 0xc6672c38 (live copy 0xc682b408), 18 x {used mAh, mV}
 *   from 0 mAh at 4174 mV to 1060 mAh at 3100 mV (BP-4L, 1500 mAh nominal),
 *   low limit 3300 mV (0xc6337e3c, live 0xc682b28a)
 * - charging: bq24151 at 0x6b on hs i2c port 3, see e72.dts
 * ibat_mohm is still the E5's value, not measured on an E72
 */
static const u16 e72_btemp_k[] = {
	0, 399, 372, 358, 348, 341, 335, 331, 327, 323, 320, 317, 314, 312,
	310, 307, 305, 303, 302, 300, 298, 297, 295, 294, 292, 291, 289, 288,
	287, 285, 284, 283, 282, 280, 279, 278, 277, 275, 274, 273, 272, 271,
	269, 268, 267, 265, 264, 263, 261, 260, 258, 257, 255, 253, 252, 250,
	247, 245, 243, 240, 236, 232, 226, 217, 173,
};

static const struct ry_ocv e72_ocv[] = {
	{ 3184, 0 }, { 3259, 1 }, { 3345, 1 }, { 3438, 2 }, { 3533, 3 },
	{ 3621, 5 }, { 3661, 6 }, { 3681, 10 }, { 3703, 15 }, { 3759, 28 },
	{ 3777, 35 }, { 3815, 52 }, { 3856, 59 }, { 3973, 79 }, { 4087, 94 },
	{ 4150, 99 }, { 4174, 100 },
};

static const struct ry_bat_cal e72_cal = {
	.vbat_mul = 20635, .vbat_add = 27318370,
	.btemp_k = e72_btemp_k, .btemp_n = ARRAY_SIZE(e72_btemp_k),
	.ocv = e72_ocv, .ocv_n = ARRAY_SIZE(e72_ocv),
	.off_mv = 3300,
	.ibat = true,
	.ibat_mohm = 140,
	.full_uah = 1060000,	/* the em_batmon5 table: 0 -> 1060 mAh over its curve */
	.design_uah = 1500000,	/* BP-4L */
};

static const struct ry_bat_cal *cal = &e6_cal;

/*
 * The gauge (gauge=1, where there is a current meter and Linux charges: E72). The % from the voltage alone
 * jumps and wanders: it may move at most 1 % a minute, catches up after a charge (46 -> 31 % in 20 min at
 * 3.80 V, seen), and in the flat middle of the curve (2 mV per %) any load error shows. Here the charge is
 * counted from the meter (q, on the ocv curve's scale: 0 = its 0 %, full_uah = its 100 %), and the voltage
 * only pulls it back slowly, where it means something: on a light load (under 250 mA), 20 min after any
 * charging (the voltage is raised), the faster the steeper the curve is there (~30 min at 10 mV per % and
 * steeper, ~2.5 h in the flat middle). The low battery power off stays on the voltage. charge_full can be
 * written: userspace (e72-linux e72-battery) puts there what it measured on this battery.
 */
static bool gauge = true;
module_param(gauge, bool, 0644);
MODULE_PARM_DESC(gauge, "count the charge from the current meter (0: the % from the voltage alone)");

#define GAUGE_LIGHT_UA		250000
#define GAUGE_RELAX_MS		(1200 * 1000)
#define GAUGE_TAU_S		1800
#define GAUGE_IN_UA		20000	/* more than this into the battery: it is charging */

static int ry_bat_vbat_mv(int *mv)
{
	u32 sum = 0;
	u16 raw;
	int i, ret;

	for (i = 0; i < VBAT_SAMPLES; i++) {
		ret = rapuyama_pmic_adc(ADC_VBAT, &raw);
		if (ret)
			return ret;
		sum += raw;
	}
	*mv = (sum * cal->vbat_mul / VBAT_SAMPLES + cal->vbat_add) / 10000;
	return 0;
}

/* tenths of a degree */
static int ry_bat_temp(int *dc)
{
	unsigned int i, f;
	u16 raw;
	int k10, ret;

	ret = rapuyama_pmic_adc(ADC_BTEMP, &raw);
	if (ret)
		return ret;
	/* 0 = no ntc, isasw says 0 K there */
	if (raw < 16)
		return -ENODATA;
	i = raw / 16;
	f = raw % 16;
	if (i + 1 >= cal->btemp_n) {
		k10 = cal->btemp_k[cal->btemp_n - 1] * 10;
	} else {
		k10 = cal->btemp_k[i] * 10 -
		      ((int)cal->btemp_k[i] - cal->btemp_k[i + 1]) * 10 * (int)f / 16;
	}
	*dc = k10 - 2732;
	return 0;
}

/* average over the meter's window, uA, negative = discharging */
static int ry_bat_current(int *ua)
{
	u16 win, raw;
	unsigned int units;
	s16 sum;
	int ret;

	ret = rapuyama_pmic_update(IBAT_DEV, IBAT_WINDOW, 0, 0, &win);
	if (!ret)
		ret = rapuyama_pmic_update(IBAT_DEV, IBAT_SUM, 0, 0, &raw);
	if (ret)
		return ret;
	units = win & 0xff;
	sum = raw;
	if (sum == 0x7fff || sum == -0x8000)
		return -ENODATA;
	/* isasw counts a window of 0 as 1 */
	*ua = div_s64((s64)sum * IBAT_NA_PER_LSB, (units ?: 1) * 1000);
	return 0;
}

static int ry_bat_charger(void)
{
	u16 raw;

	if (rapuyama_pmic_adc(ADC_VCHAR, &raw))
		return 0;
	return raw >= VCHAR_MIN;
}

static int ry_bat_capacity(int mv)
{
	const struct ry_ocv *ocv = cal->ocv;
	unsigned int i;

	if (mv <= ocv[0].mv)
		return 0;
	for (i = 1; i < cal->ocv_n; i++)
		if (mv < ocv[i].mv)
			return ocv[i - 1].pct + (ocv[i].pct - ocv[i - 1].pct) *
			       (mv - ocv[i - 1].mv) / (ocv[i].mv - ocv[i - 1].mv);
	return 100;
}

/* the same in 0.1 %, and the curve's slope there in mV per % (a flat step counts as steep: 100) */
static int ry_bat_capacity10(int mv, int *slope)
{
	const struct ry_ocv *ocv = cal->ocv;
	unsigned int i;

	*slope = 100;
	if (mv <= ocv[0].mv)
		return 0;
	for (i = 1; i < cal->ocv_n; i++)
		if (mv < ocv[i].mv) {
			int dp = ocv[i].pct - ocv[i - 1].pct, dv = ocv[i].mv - ocv[i - 1].mv;

			if (dp > 0)
				*slope = dv / dp;
			return ocv[i - 1].pct * 10 + dp * 10 * (mv - ocv[i - 1].mv) / dv;
		}
	return 1000;
}

#define PCT_HOLD	60
#define PCT_SETTLE	20	/* first ~20 s: % may still go up (meter warming up) */
#define OFF_POLLS	30	/* ~30 s below off_mv */

struct ry_bat {
	struct power_supply *bat, *usb;
	struct delayed_work poll;
	int charger;
	int mv16;	/* vbat averaged over ~16 s, mV * 16 */
	int ocv16;	/* same without the load sag (= mv16 without a meter) */
	int settle;	/* polls left in which % follows both ways */
	int pct, hold;
	int low;	/* polls in a row below cal->off_mv */
	int end_pct, start_pct;	/* charge limit (bq2415x stops at end, starts again at or below start) */
	/* the gauge */
	bool gauge_ready;	/* q set from the voltage */
	s64 q_uas;		/* the charge, uA s */
	u32 full_uah;
	ktime_t q_t;
	u32 relax_ms;		/* since charge last went in */
	int dips;		/* samples in a row left out of ocv16 (transmit bursts) */
};


/* mV without the load sag; ua < 0 = discharging, so this adds |i| * r */
static int ry_bat_ocv(int mv)
{
	int ua;

	if (!cal->ibat_mohm || ry_bat_current(&ua))
		return mv;
	return mv - ua / 1000 * cal->ibat_mohm / 1000;
}

/*
 * the battery takes charge: a charger in and the meter not showing a discharge. With the charge limit reached
 * (or the bq2415x off) the charger stays in but the phone runs from the battery: then the % has to follow the
 * voltage down, else it sticks at the limit while the battery drains, and charging, which starts again at the
 * start threshold, never does (seen on an E72: 85 % for 6 h on USB at -78 mA, 4044 -> 3740 mV)
 */
#define IBAT_DISCHARGE_UA	(-20000)

static bool ry_bat_taking_charge(struct ry_bat *rb)
{
	int ua;

	if (!rb->charger)
		return false;
	return !cal->ibat || ry_bat_current(&ua) || ua > IBAT_DISCHARGE_UA;
}

static bool ry_bat_gauge_on(void)
{
	return gauge && cal->ibat && !cal->no_charging && cal->full_uah;
}

/* the voltage says pct10 (0.1 %): the charge from it */
static void ry_bat_gauge_set(struct ry_bat *rb, int ocv)
{
	int slope;

	rb->q_uas = div_s64((s64)rb->full_uah * 3600 * ry_bat_capacity10(ocv, &slope), 1000);
	rb->q_t = ktime_get();
	rb->gauge_ready = true;
}

/* one poll of the gauge: count the meter's current, let the voltage (ocv, averaged) pull, report the % */
static void ry_bat_gauge(struct ry_bat *rb, int ocv, int ua)
{
	s64 full = (s64)rb->full_uah * 3600, dt_ms;
	ktime_t now = ktime_get();
	int slope, p10, want;
	bool in = ua > GAUGE_IN_UA;

	dt_ms = ktime_ms_delta(now, rb->q_t);
	rb->q_t = now;
	if (dt_ms <= 0 || dt_ms > 10000)
		dt_ms = 1000;	/* a stall: count one poll */
	rb->q_uas += div_s64((s64)ua * dt_ms, 1000);
	if (in)
		rb->relax_ms = 0;
	else if (rb->relax_ms < GAUGE_RELAX_MS)
		rb->relax_ms += dt_ms;
	if (rb->relax_ms >= GAUGE_RELAX_MS && abs(ua) < GAUGE_LIGHT_UA) {
		p10 = ry_bat_capacity10(ocv, &slope);
		rb->q_uas += div_s64((div_s64(full * p10, 1000) - rb->q_uas) * clamp(slope, 1, 10) * dt_ms,
				     10LL * GAUGE_TAU_S * 1000);
	}
	rb->q_uas = clamp_t(s64, rb->q_uas, 0, full);
	want = div64_s64(rb->q_uas * 100 + full / 2, full);	/* full (uA s) is past 32 bits */
	/* with the current only, or 3 % against it (the voltage pulled): no flicker */
	if (want != rb->pct && ((in && want > rb->pct) || (!in && want < rb->pct) || abs(want - rb->pct) >= 3)) {
		rb->pct = want;
		power_supply_changed(rb->bat);
	}
}

static void ry_bat_track(struct ry_bat *rb)
{
	bool up;
	int ua;
	int mv, ocv, want;

	if (ry_bat_vbat_mv(&mv))
		return;
	rb->mv16 += mv - rb->mv16 / 16;
	if (cal->off_mv && rb->mv16 / 16 < cal->off_mv) {
		if (++rb->low == OFF_POLLS) {
			dev_crit(&rb->bat->dev, "battery empty (%d mV < %u mV), powering off\n",
				 rb->mv16 / 16, cal->off_mv);
			orderly_poweroff(true);
		}
	} else {
		rb->low = 0;
	}
	ocv = ry_bat_ocv(mv);
	if (rb->settle) {
		/* faster average while the meter's first window comes in */
		rb->ocv16 += (ocv * 16 - rb->ocv16) / 4;
		want = ry_bat_capacity(rb->ocv16 / 16);
		rb->settle--;
		if (want != rb->pct) {
			rb->pct = want;
			power_supply_changed(rb->bat);
		}
		return;
	}
	/*
	 * a sample in a GSM transmit burst reads 40-50 mV low with nothing of it in the meter's 5 s current: leave
	 * it out of the average (seen in the e72-battery history, one minute in five); a real drop is taken after
	 * 10 such samples in a row
	 */
	if (ocv * 16 < rb->ocv16 - 25 * 16 && rb->dips < 10) {
		rb->dips++;
	} else {
		rb->dips = 0;
		rb->ocv16 += ocv - rb->ocv16 / 16;
	}
	if (ry_bat_gauge_on() && !ry_bat_current(&ua)) {
		if (!rb->gauge_ready) {
			ry_bat_gauge_set(rb, rb->ocv16 / 16);
			rb->relax_ms = rb->charger ? 0 : GAUGE_RELAX_MS;
		}
		ry_bat_gauge(rb, rb->ocv16 / 16, ua);
		return;
	}
	rb->gauge_ready = false;
	if (rb->pct < 0 || rb->pct > 100) {	/* never shown: take the voltage's at once */
		rb->pct = ry_bat_capacity(rb->ocv16 / 16);
		power_supply_changed(rb->bat);
		return;
	}
	want = ry_bat_capacity(rb->ocv16 / 16);
	if (cal->no_charging) {
		/* more than 5 % off: close half the gap now, no hold */
		if (rb->pct - want > 5) {
			rb->pct -= (rb->pct - want) / 2;
			rb->hold = PCT_HOLD;
			power_supply_changed(rb->bat);
			return;
		}
		if (rb->hold > 0) {
			rb->hold--;
			return;
		}
		if (want < rb->pct) {
			rb->pct--;
			rb->hold = PCT_HOLD;
			power_supply_changed(rb->bat);
		}
		return;
	}
	if (rb->hold > 0) {
		rb->hold--;
		return;
	}
	up = ry_bat_taking_charge(rb);
	if ((up && want > rb->pct) || (!up && want < rb->pct)) {
		rb->pct += want > rb->pct ? 1 : -1;
		rb->hold = PCT_HOLD;
		power_supply_changed(rb->bat);
	}
}

/* the charger has no irq: watch vchar so a plug reaches userspace within a second */
static void ry_bat_poll(struct work_struct *work)
{
	struct ry_bat *rb = container_of(to_delayed_work(work), struct ry_bat, poll);
	int in = ry_bat_charger();

	ry_bat_track(rb);
	if (in != rb->charger) {
		rb->charger = in;
		power_supply_changed(rb->usb);
		power_supply_changed(rb->bat);
	}
	schedule_delayed_work(&rb->poll, HZ);
}

static int ry_bat_get(struct power_supply *psy, enum power_supply_property psp,
		      union power_supply_propval *val)
{
	int ret = 0, mv = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_STATUS: {
		struct power_supply *charger;

		val->intval = ry_bat_charger() ? POWER_SUPPLY_STATUS_NOT_CHARGING :
						 POWER_SUPPLY_STATUS_DISCHARGING;
		charger = power_supply_get_by_phandle(psy->of_node, "nokia,charger");
		if (!IS_ERR_OR_NULL(charger)) {
			union power_supply_propval status;

			if (ry_bat_charger() && !power_supply_get_property(charger,
						POWER_SUPPLY_PROP_STATUS, &status))
				*val = status;
			power_supply_put(charger);
		}
		break;
	}
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = ry_bat_vbat_mv(&mv);
		val->intval = mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = ((struct ry_bat *)power_supply_get_drvdata(psy))->pct;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = ry_bat_temp(&val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = ((struct ry_bat *)power_supply_get_drvdata(psy))->end_pct;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = ((struct ry_bat *)power_supply_get_drvdata(psy))->start_pct;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!cal->ibat)
			return -EINVAL;
		ret = ry_bat_current(&val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW: {
		struct ry_bat *rb = power_supply_get_drvdata(psy);

		if (!rb->gauge_ready || !ry_bat_gauge_on())
			return -ENODATA;
		val->intval = div_s64(rb->q_uas, 3600);
		break;
	}
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (!cal->full_uah)
			return -ENODATA;
		val->intval = ((struct ry_bat *)power_supply_get_drvdata(psy))->full_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!cal->design_uah)
			return -ENODATA;
		val->intval = cal->design_uah;
		break;
	default:
		return -EINVAL;
	}
	return ret;
}

static const enum power_supply_property ry_bat_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CURRENT_NOW,	/* the last 4: left out without cal->ibat */
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
};

/*
 * Charge limit, to age the Li-ion cell less: charge only up to end_pct (100 = no limit), start again
 * at or below start_pct. The charger (bq2415x_battery_allows_charge) reads both from here.
 */
static int ry_bat_set(struct power_supply *psy, enum power_supply_property psp,
		      const union power_supply_propval *val)
{
	struct ry_bat *rb = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 50 || val->intval > 100)
			return -EINVAL;
		rb->end_pct = val->intval;
		if (rb->start_pct >= rb->end_pct)
			rb->start_pct = rb->end_pct - 5;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval >= rb->end_pct)
			return -EINVAL;
		rb->start_pct = val->intval;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		/* what userspace measured on this battery; the % stays where it was */
		if (!cal->full_uah || val->intval < 100000 || val->intval > 5000000)
			return -EINVAL;
		if (rb->gauge_ready)
			rb->q_uas = div_s64(rb->q_uas * val->intval, rb->full_uah);
		rb->full_uah = val->intval;
		break;
	default:
		return -EINVAL;
	}
	power_supply_changed(psy);
	return 0;
}

static int ry_bat_writeable(struct power_supply *psy, enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_FULL;
}

static struct power_supply_desc ry_bat_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = ry_bat_props,
	.num_properties = ARRAY_SIZE(ry_bat_props),
	.get_property = ry_bat_get,
	.set_property = ry_bat_set,
	.property_is_writeable = ry_bat_writeable,
};

static int ry_usb_get(struct power_supply *psy, enum power_supply_property psp,
		      union power_supply_propval *val)
{
	if (psp == POWER_SUPPLY_PROP_CURRENT_MAX) {
		unsigned int ma = rapuyama_usb_current_ma();

		/*
		 * The gadget's budget is only known after a host enumerated us. A wall charger never
		 * does, and without a cable at boot the USB block stays off (no gadget at all): 0 mA
		 * made bq2415x switch charging off (E72, 2026-12-06: no charging on a wall charger,
		 * Symbian charges). Without a budget, allow the plain USB port limit.
		 */
		if (ry_bat_charger() && !ma)
			ma = RY_USB_DEFAULT_MA;
		val->intval = ry_bat_charger() ? ma * 1000 : 0;
		return 0;
	}
	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	val->intval = ry_bat_charger();
	return 0;
}

static const enum power_supply_property ry_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc ry_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = ry_usb_props,
	.num_properties = ARRAY_SIZE(ry_usb_props),
	.get_property = ry_usb_get,
};

static void ry_bat_put_node(void *node)
{
	of_node_put(node);
}

static int ry_bat_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = { .of_node = pdev->dev.of_node };
	struct power_supply_config usb_cfg = { };
	struct ry_bat *rb;
	int mv, dc, ret;

	rb = devm_kzalloc(&pdev->dev, sizeof(*rb), GFP_KERNEL);
	if (!rb)
		return -ENOMEM;
	cal = of_device_get_match_data(&pdev->dev);
	ret = ry_bat_vbat_mv(&mv);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "no pmic adc\n");
	rb->charger = ry_bat_charger();
	rb->end_pct = 100;
	rb->start_pct = 95;
	rb->mv16 = mv * 16;
	rb->ocv16 = mv * 16;
	rb->pct = ry_bat_capacity(mv);
	if (cal->ibat_mohm)
		rb->settle = PCT_SETTLE;
	rb->full_uah = cal->full_uah;
	if (!cal->ibat)
		ry_bat_desc.num_properties = ARRAY_SIZE(ry_bat_props) - 4;
	cfg.drv_data = rb;
	rb->bat = devm_power_supply_register(&pdev->dev, &ry_bat_desc, &cfg);
	if (IS_ERR(rb->bat))
		return PTR_ERR(rb->bat);
	usb_cfg.of_node = of_get_child_by_name(pdev->dev.of_node, "usb");
	ret = devm_add_action_or_reset(&pdev->dev, ry_bat_put_node, usb_cfg.of_node);
	if (ret)
		return ret;
	rb->usb = devm_power_supply_register(&pdev->dev, &ry_usb_desc, &usb_cfg);
	if (IS_ERR(rb->usb))
		return PTR_ERR(rb->usb);
	ret = devm_delayed_work_autocancel(&pdev->dev, &rb->poll, ry_bat_poll);
	if (ret)
		return ret;
	schedule_delayed_work(&rb->poll, HZ);
	if (ry_bat_temp(&dc))
		dev_info(&pdev->dev, "%d mV, no temperature, charger %s\n", mv,
			 ry_bat_charger() ? "in" : "out");
	else
		dev_info(&pdev->dev, "%d mV, %d.%d C, charger %s\n", mv,
			 dc / 10, abs(dc % 10), ry_bat_charger() ? "in" : "out");
	if (cal->ibat) {
		u16 old = 0;

		ret = rapuyama_pmic_update(IBAT_DEV, IBAT_WINDOW, IBAT_ON | 0xff,
					   IBAT_ON | IBAT_UNITS, &old);
		dev_info(&pdev->dev, "current meter: was 0x%04x, now %u x 250 ms, on (%d)\n",
			 old, IBAT_UNITS, ret);
	}
	return 0;
}

static const struct of_device_id ry_bat_of_match[] = {
	{ .compatible = "nokia,rapuyama-battery", .data = &e6_cal },
	{ .compatible = "nokia,rapuyama-e5-battery", .data = &e5_cal },
	{ .compatible = "nokia,rapuyama-e72-battery", .data = &e72_cal },
	{ }
};
MODULE_DEVICE_TABLE(of, ry_bat_of_match);

static struct platform_driver ry_bat_driver = {
	.probe = ry_bat_probe,
	.driver = {
		.name = "rapuyama-battery",
		.of_match_table = ry_bat_of_match,
	},
};
module_platform_driver(ry_bat_driver);

MODULE_DESCRIPTION("Nokia E6 (RapuYama) battery, gazoo adc");
MODULE_LICENSE("GPL");