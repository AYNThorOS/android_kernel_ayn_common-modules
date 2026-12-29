// SPDX-License-Identifier: GPL-2.0-only
/*
 * AYN Thor gamepad: GD32E230 MCU on a UART, running the ThorOS firmware
 * (github.com/AYNThorOS/thor-gamepad-mcu). The driver and the firmware are a
 * matched pair: at every power-on the driver checks the running image
 * against the bundled one and reflashes it through the stock bootloader if
 * they differ (stock firmware, another build, or the bootloader itself).
 *
 * Protocol: docs/PROTOCOL.md of that repository (TGP v1).
 * The MCU does acquisition, calibration, filtering and report scheduling;
 * this driver forwards reports to the input core, keeps the configuration
 * (pushed at every power-on), maps MCU timestamps to host time, and owns
 * power, recovery and updates.
 */

#include <linux/completion.h>
#include <linux/crc-ccitt.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/soc/qcom/panel_event_notifier.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <asm/unaligned.h>
#include <drm/drm_panel.h>

#define TG_FW_NAME		"thor-gamepad-mcu.bin"

/* ---- TGP v1 wire format (docs/PROTOCOL.md) ------------------------------ */

#define TGP_PROTO_MAJOR		1
#define TGP_SYNC0		0xC5
#define TGP_SYNC1		0x3A
#define TGP_HDR_LEN		5
#define TGP_OVERHEAD		7
#define TGP_MAX_PAYLOAD		128
#define TGP_MAX_FRAME		(TGP_OVERHEAD + TGP_MAX_PAYLOAD)
#define TGP_RESPONSE		0x80

#define TGP_CMD_HELLO		0x01
#define TGP_CMD_SET_PARAM	0x03
#define TGP_CMD_GET_RAW		0x04
#define TGP_CMD_SET_BAUD	0x06
#define TGP_CMD_PING		0x07
#define TGP_EVT_INPUT		0xC0
#define TGP_EVT_HEALTH		0xC1

#define TGP_OK			0
#define TGP_ERR_UNKNOWN_PARAM	3
#define TGP_ERR_RANGE		4
#define TGP_ERR_INCONSISTENT	5
#define TGP_ERR_BUSY		6

#define TGP_HELLO_SAFE_MODE	BIT(0)
#define TGP_HELLO_IMAGE_CRC_OK	BIT(1)

#define TGP_MAX_PARAMS_PER_FRAME 24
#define TGP_BAUD_DEFAULT	115200
#define TGP_RAW_RESET_RANGE	BIT(0)
#define TGP_I2C_MAX_LEN		16

#define TGP_P_STREAM_ENABLE	0x01
#define TGP_P_HEALTH_INTERVAL_MS 0x04
#define TGP_P_INPUT_MASK	0x05
#define TGP_P_STICK_BASE	0x40
#define TGP_P_TRIGGER_BASE	0x50
#define TGP_SP_DEADZONE		6
#define TGP_SP_COUNT		7
#define TGP_TP_REST		0
#define TGP_TP_PRESSED		1
#define TGP_TP_PRESS_TH		2
#define TGP_TP_RELEASE_TH	3

/* Input bits (TGP_IN_*). */
enum {
	TG_IN_UP, TG_IN_DOWN, TG_IN_LEFT, TG_IN_RIGHT,
	TG_IN_X, TG_IN_Y, TG_IN_A, TG_IN_B,
	TG_IN_L1, TG_IN_R1, TG_IN_SELECT, TG_IN_START,
	TG_IN_L3, TG_IN_R3, TG_IN_HOME, TG_IN_BACK,
	TG_IN_L2, TG_IN_R2, TG_IN_LSTICK, TG_IN_RSTICK,
};

#define TGP_INPUT_MASK_ALL	0xFFFFF

#define TGP_INF_LEFT_FAULT	BIT(0)
#define TGP_INF_RIGHT_FAULT	BIT(1)

struct tgp_hello_rsp {
	u8 status;
	u8 proto_major;
	u8 proto_minor;
	u8 fw_major;
	u8 fw_minor;
	u8 fw_patch;
	u8 bl_major;
	u8 flags;
	__le32 caps;
	__le32 image_crc;
	__le32 image_crc_calc;
	__le16 flash_kb;
	__le16 sram_kb;
	u8 uid[12];
	u8 reset_cause;
	u8 boot_failures;
	u8 sensor_init[2];
	__le32 fault_pc;
	__le32 fault_lr;
	__le16 max_payload;
	__le16 boot_count;
} __packed;

struct tgp_input {
	__le32 timestamp_us;
	__le32 buttons;
	__le16 lx, ly, rx, ry;
	__le16 lt, rt;
	u8 flags;
} __packed;

struct tgp_raw_sensor {
	u8 result;
	u8 status;
	__le16 t, a, m, z;
} __packed;

struct tgp_raw_rsp {
	u8 status;
	__le32 timestamp_us;
	struct tgp_raw_sensor sensor[2];
	__le16 stick[4];
	__le16 trigger[2];
	__le16 buttons;
	__le16 stick_min[4];
	__le16 stick_max[4];
	__le16 trigger_min[2];
	__le16 trigger_max[2];
} __packed;

struct tgp_health {
	__le32 uptime_ms;
	__le32 tx_frames;
	__le32 rx_frames;
	__le16 rx_crc_errors;
	__le16 rx_line_errors;
	__le16 rx_dropped;
	__le16 tx_dropped;
	__le16 i2c_errors[2];
	__le16 sensor_reinits[2];
	u8 sensor_state[2];
	__le16 stick_rate;
	__le16 report_rate;
	__le16 adc_rate;
	__le16 stack_free;
	u8 flags;
} __packed;

#define TGP_DESC_OFFSET		0xD0
#define TGP_DESC_MAGIC		0x57464754
#define TGP_DESC_VERSION_LEN	40

struct tgp_desc {
	__le32 magic;
	__le16 desc_version;
	u8 proto_major;
	u8 proto_minor;
	__le32 image_size;
	u8 fw_major;
	u8 fw_minor;
	u8 fw_patch;
	u8 reserved;
	char version[TGP_DESC_VERSION_LEN];
} __packed;

/* Stock framing, used only for the bootloader update path. */
#define LEG_MAGIC0		0xA5
#define LEG_HDR_LEN		8
#define LEG_MAX_DATA		300
#define LEG_TYPE_CMD		1
#define LEG_TYPE_DATA		3
#define LEG_NOP			0x01
#define LEG_GET_VERSION		0x02
#define LEG_UPGRADE_START	0xE9
#define LEG_UPGRADE_READY	0xEA
#define LEG_UPGRADE_PARAM	0xEB
#define LEG_UPGRADE_ACK		0xEC
#define LEG_UPGRADE_LAST	0xED
#define LEG_UPGRADE_DONE	0xEE
#define LEG_CHUNK		256
#define TG_APP_MAX_SIZE		(22 * 1024)
#define TG_APP_BASE		0x08002800u
#define TG_SRAM_BASE		0x20000000u
#define TG_SRAM_SIZE		0x1000u

static const u8 leg_magic[4] = { 0xA5, 0xD3, 0x5A, 0x3D };

/* ---- driver state -------------------------------------------------------- */

#define TG_RX_BUF		1024
#define TG_MAX_FLASHES		2	/* per driver lifetime */
#define TG_LIVENESS_MS		3000
#define TG_HEALTH_MS		1000
#define TG_RETRY_MS		5000
#define TG_TS_MAX_LAG_NS	(5 * NSEC_PER_MSEC)
#define TG_MAX_RETRIES		5

static unsigned int baud = 1000000;
module_param(baud, uint, 0444);
MODULE_PARM_DESC(baud, "Link rate after the handshake (115200 disables the switch)");

static unsigned int rumble = 100;
module_param(rumble, uint, 0644);
MODULE_PARM_DESC(rumble, "Rumble strength, percent of the LRA's full amplitude (0 turns rumble off)");

static void tg_rumble_refresh(void);

enum tg_state {
	TG_OFF,
	TG_STARTING,
	TG_FLASHING,
	TG_RUNNING,
	TG_FAILED,
};

static const char * const tg_state_names[] = {
	[TG_OFF] = "off",
	[TG_STARTING] = "starting",
	[TG_FLASHING] = "flashing",
	[TG_RUNNING] = "running",
	[TG_FAILED] = "failed",
};

enum tg_trigger_mode {
	TG_TRIGGER_ANALOG,
	TG_TRIGGER_DIGITAL,
	TG_TRIGGER_BOTH,
};

/* Tunables exposed one file each under config/. */
struct tg_param {
	u8 id;
	const char *name;
	s32 min, max, def;
};

static const struct tg_param tg_tunables[] = {
	{ 0x02, "report_mode",		0, 1, 0 },
	{ 0x03, "report_interval_us",	250, 1000000, 2000 },
	{ 0x10, "stick_interval_us",	500, 100000, 2000 },
	{ 0x11, "i2c_khz",		100, 250, 200 },
	{ 0x12, "tilt_gain_q8",		64, 8192, 1536 },
	{ 0x13, "stick_filter_shift",	0, 6, 0 },
	{ 0x14, "stick_hysteresis",	0, 4096, 48 },
	{ 0x15, "key_debounce_us",	0, 50000, 5000 },
	{ 0x16, "adc_oversample_log2",	4, 8, 8 },
	{ 0x17, "adc_sample_time",	0, 7, 3 },
	{ 0x18, "trigger_filter_shift",	0, 6, 1 },
	{ 0x19, "trigger_hysteresis",	0, 4096, 48 },
};

#define TG_NUM_TUNABLES ARRAY_SIZE(tg_tunables)

/* Calibration: per stick cx cy min_x max_x min_y max_y deadzone, then per
 * trigger rest pressed.
 */
#define TG_CAL_STICK		7
#define TG_CAL_VALUES		(2 * TG_CAL_STICK + 2 * 2)

/* Same limits as the firmware's cross-checks (src/config.c). */
#define TG_STICK_MIN_HALF	1024
#define TG_STICK_MAX_DZ		16384
#define TG_TRIGGER_MIN_SPAN	256

/*
 * What the gamepad says it is and which codes its face buttons send. "xbox"
 * sends them by position (the bottom button is A) and "nintendo" by the
 * printed letters, both as an Xbox 360 pad. "switch" is by position too, as
 * Android has every controller, but says it is a Switch controller, so that
 * games which know those show and use the printed letters.
 */
enum tg_layout {
	TG_LAYOUT_XBOX,
	TG_LAYOUT_NINTENDO,
	TG_LAYOUT_SWITCH,
};

static const char * const tg_layout_names[] = {
	[TG_LAYOUT_XBOX] = "xbox",
	[TG_LAYOUT_NINTENDO] = "nintendo",
	[TG_LAYOUT_SWITCH] = "switch",
};

struct tg_stats {
	u64 rx_bytes;
	u32 rx_frames;
	u32 rx_crc_errors;
	u32 rx_junk;
	u32 evt_seq_gaps;
	u32 input_frames;
	u32 health_frames;
	u32 cmd_timeouts;
	u32 recoveries;
	u32 flashes;
};

struct tg {
	struct serdev_device *serdev;
	struct device *dev;
	struct device *cdev;		/* class device carrying the sysfs ABI */
	/*
	 * The gamepad. Replaced under pad_lock when the layout changes what it
	 * is, and NULL meanwhile; the pointer itself is under rx_lock.
	 */
	struct input_dev *input;
	struct mutex pad_lock;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *boot_gpio;
	struct regulator *vdd;
	struct regulator *levelshifter;

	struct workqueue_struct *wq;
	struct work_struct power_work;
	struct delayed_work live_work;

	/* Serialises power, bring-up, flashing and every MCU command. */
	struct mutex lock;
	enum tg_state state;
	bool powered;
	bool port_open;
	u8 seq;
	u8 leg_seq;
	unsigned int retries;
	unsigned int flash_count;
	u32 link_baud;
	bool baud_failed;	/* the fast rate failed once: stay at the default */
	struct tgp_hello_rsp hello;
	bool hello_valid;
	bool fw_matched;

	/*
	 * Bundled image, requested once at probe. fw_wait is set until the
	 * request completes (fw_done); fw_recheck asks power_work to check a
	 * running MCU against an image that arrived after it was started.
	 */
	const struct firmware *fw;
	struct completion fw_done;
	bool fw_wait;
	bool fw_recheck;
	u32 fw_crc;
	u8 fw_ver[3];
	char fw_version[TGP_DESC_VERSION_LEN + 1];

	/* Desired configuration, pushed at every power-on (under lock). */
	s32 tunables[TG_NUM_TUNABLES];
	s32 cal[TG_CAL_VALUES];
	u16 press_th, release_th;
	u32 disable_mask;

	/* Read in the receive path. */
	enum tg_layout layout;		/* changed under rx_lock */
	enum tg_trigger_mode trigger_mode;

	/* Touch mapper input device (see tg_input_init); never NULL after probe. */
	struct input_dev *mapper;

	/* Power policy. */
	spinlock_t power_lock;
	bool stopping;
	bool suspended;
	bool has_panels;
	struct drm_panel *panel[2];
	bool panel_on[2];
	void *panel_cookie[2];

	/* Receive path; rx_lock protects everything below. */
	spinlock_t rx_lock;
	u8 rx_buf[TG_RX_BUF];
	size_t rx_len;
	unsigned long last_rx;
	u8 evt_seq;
	bool evt_seq_valid;
	struct tgp_health health;
	bool health_valid;
	struct tg_stats stats;
	/*
	 * Inputs hidden from the gamepad and mirrored on the mapper device
	 * (TG_IN_* bits), and the last input report, which is sent again
	 * when the mask changes.
	 */
	u32 map_mask;
	struct tgp_input last_in;
	/* The newest report timestamp; later reports are not stamped before it. */
	ktime_t last_ts;
	/*
	 * Stick offsets added to the gamepad's ABS_X, ABS_Y, ABS_RX and ABS_RY,
	 * written through /dev/thor-gamepad-offset (gyro aiming). Only taken
	 * while the MCU runs (offset_live); zero otherwise.
	 */
	s16 offset[4];
	bool offset_live;

	struct {
		bool active;
		u8 seq;
		u8 type;
		u8 buf[TGP_MAX_PAYLOAD];
		size_t len;
		struct completion done;
	} pend;

	struct {
		bool active;
		u8 n_want;
		u8 want[2];
		u8 buf[64];
		size_t len;
		struct completion done;
	} lpend;

	/* MCU microsecond clock to host time. */
	bool ts_valid;
	u32 ts_last;
	s64 ts_acc_us;
	s64 ts_offset;
	s64 ts_offset_upd;

};

static struct class *tg_class;

static int tg_pad_replace(struct tg *tg, enum tg_layout layout);

/* ---- framing -------------------------------------------------------------- */

static size_t tgp_encode(u8 *out, u8 seq, u8 type, const void *payload,
			 size_t len)
{
	u16 crc;

	out[0] = TGP_SYNC0;
	out[1] = TGP_SYNC1;
	out[2] = len;
	out[3] = seq;
	out[4] = type;
	if (len)
		memcpy(&out[TGP_HDR_LEN], payload, len);
	crc = crc_ccitt(0xffff, &out[2], 3 + len);
	put_unaligned_le16(crc, &out[TGP_HDR_LEN + len]);
	return TGP_OVERHEAD + len;
}

static size_t leg_encode(u8 *out, u8 seq, u8 type, const void *data, size_t len)
{
	u8 x = 0;
	size_t i;

	memcpy(out, leg_magic, 4);
	out[4] = seq;
	out[5] = type;
	put_unaligned_le16(len, &out[6]);
	memcpy(&out[LEG_HDR_LEN], data, len);
	for (i = 4; i < LEG_HDR_LEN + len; i++)
		x ^= out[i];
	out[LEG_HDR_LEN + len] = x;
	return LEG_HDR_LEN + len + 1;
}

/* ---- receive path (no sleeping) ------------------------------------------- */

static ktime_t tg_map_time(struct tg *tg, u32 ts_us, ktime_t rx)
{
	s64 now = ktime_to_ns(rx);
	s64 mcu_ns, off, t;

	if (!tg->ts_valid) {
		tg->ts_valid = true;
		tg->ts_last = ts_us;
		tg->ts_acc_us = 0;
		tg->ts_offset = now;
		tg->ts_offset_upd = now;
	}
	tg->ts_acc_us += (s32)(ts_us - tg->ts_last);
	tg->ts_last = ts_us;
	mcu_ns = tg->ts_acc_us * NSEC_PER_USEC;

	/*
	 * The smallest host-minus-MCU offset seen is the one with the least
	 * transport delay. Let the estimate rise by ~244 ppm of elapsed time
	 * so that it follows clock drift and an outlier ages out.
	 */
	if (now > tg->ts_offset_upd) {
		tg->ts_offset += (now - tg->ts_offset_upd) >> 12;
		tg->ts_offset_upd = now;
	}
	off = now - mcu_ns;
	/*
	 * A lag beyond any transport delay means the MCU clock runs slower
	 * than the drift allowance (IRC8M fallback): resync. A single late
	 * frame only pulls the estimate up until the next on-time one.
	 */
	if (off < tg->ts_offset || off - tg->ts_offset > TG_TS_MAX_LAG_NS)
		tg->ts_offset = off;
	t = mcu_ns + tg->ts_offset;
	return ns_to_ktime(min(t, now));
}

/* A stick axis plus an offset, clamped to the axis range. */
static int tg_axis(__le16 value, s16 offset)
{
	return clamp((int)(s16)le16_to_cpu(value) + offset, -32767, 32767);
}

/*
 * Reports one input state to the device. The inputs in hide (TG_IN_* bits)
 * read released, centred or 0. The mapper device uses the xbox layout whatever
 * the gamepad's, so that its reader can tell the buttons apart without it. The
 * stick offsets apply to the gamepad only, and not to a hidden stick.
 */
static void tg_emit(struct tg *tg, struct input_dev *input,
		    const struct tgp_input *in, u32 hide,
		    enum tg_layout layout, ktime_t ts)
{
	static const s16 no_offset[4];
	u32 b = le32_to_cpu(in->buttons) & ~hide;
	/* A Switch Pro Controller's triggers are buttons in every mode. */
	enum tg_trigger_mode mode = layout == TG_LAYOUT_SWITCH ?
		TG_TRIGGER_DIGITAL : READ_ONCE(tg->trigger_mode);
	int lt = le16_to_cpu(in->lt), rt = le16_to_cpu(in->rt);
	bool lstick = !(hide & BIT(TG_IN_LSTICK));
	bool rstick = !(hide & BIT(TG_IN_RSTICK));
	const s16 *off = input == tg->input ? tg->offset : no_offset;
	bool letters = layout == TG_LAYOUT_NINTENDO;
	/*
	 * hid-nintendo sends the X on top as BTN_NORTH and the Y on the left as
	 * BTN_WEST, and Android's key layout for the Pro Controller expects that.
	 */
	bool north = layout != TG_LAYOUT_XBOX;

	/* The gamepad is being replaced (tg_pad_replace). */
	if (!input)
		return;

#define BTN_ON(bit) (!!(b & BIT(bit)))
	input_set_timestamp(input, ts);

	input_report_abs(input, ABS_HAT0X, BTN_ON(TG_IN_RIGHT) - BTN_ON(TG_IN_LEFT));
	input_report_abs(input, ABS_HAT0Y, BTN_ON(TG_IN_DOWN) - BTN_ON(TG_IN_UP));
	input_report_key(input, north ? BTN_NORTH : BTN_WEST, BTN_ON(TG_IN_X));
	input_report_key(input, north ? BTN_WEST : BTN_NORTH, BTN_ON(TG_IN_Y));
	input_report_key(input, letters ? BTN_SOUTH : BTN_EAST, BTN_ON(TG_IN_A));
	input_report_key(input, letters ? BTN_EAST : BTN_SOUTH, BTN_ON(TG_IN_B));
	input_report_key(input, BTN_TL, BTN_ON(TG_IN_L1));
	input_report_key(input, BTN_TR, BTN_ON(TG_IN_R1));
	input_report_key(input, BTN_SELECT, BTN_ON(TG_IN_SELECT));
	input_report_key(input, BTN_START, BTN_ON(TG_IN_START));
	input_report_key(input, BTN_THUMBL, BTN_ON(TG_IN_L3));
	input_report_key(input, BTN_THUMBR, BTN_ON(TG_IN_R3));
	input_report_key(input, KEY_HOME, BTN_ON(TG_IN_HOME));
	input_report_key(input, KEY_BACK, BTN_ON(TG_IN_BACK));

	if (hide & BIT(TG_IN_L2))
		lt = 0;
	if (hide & BIT(TG_IN_R2))
		rt = 0;
	switch (mode) {
	case TG_TRIGGER_ANALOG:
		input_report_key(input, BTN_TL2, 0);
		input_report_key(input, BTN_TR2, 0);
		break;
	case TG_TRIGGER_DIGITAL:
		lt = BTN_ON(TG_IN_L2) ? 32767 : 0;
		rt = BTN_ON(TG_IN_R2) ? 32767 : 0;
		fallthrough;
	case TG_TRIGGER_BOTH:
		input_report_key(input, BTN_TL2, BTN_ON(TG_IN_L2));
		input_report_key(input, BTN_TR2, BTN_ON(TG_IN_R2));
		break;
	}
	input_report_abs(input, ABS_Z, lt);
	input_report_abs(input, ABS_RZ, rt);

	input_report_abs(input, ABS_X, lstick ? tg_axis(in->lx, off[0]) : 0);
	input_report_abs(input, ABS_Y, lstick ? tg_axis(in->ly, off[1]) : 0);
	input_report_abs(input, ABS_RX, rstick ? tg_axis(in->rx, off[2]) : 0);
	input_report_abs(input, ABS_RY, rstick ? tg_axis(in->ry, off[3]) : 0);
	input_sync(input);
#undef BTN_ON
}

/* Under rx_lock. */
static void tg_report_input(struct tg *tg, const struct tgp_input *in,
			    ktime_t rx)
{
	ktime_t ts = tg_map_time(tg, le32_to_cpu(in->timestamp_us), rx);

	/* A resend (tg_resend_locked) may have used a later time. */
	if (ktime_before(ts, tg->last_ts))
		ts = tg->last_ts;
	tg->last_ts = ts;
	memcpy(&tg->last_in, in, sizeof(tg->last_in));
	tg_emit(tg, tg->input, in, tg->map_mask, tg->layout, ts);
	if (tg->map_mask)
		tg_emit(tg, tg->mapper, in, 0, TG_LAYOUT_XBOX, ts);
}

/* Everything released / centred, e.g. when the MCU goes away. */
static void tg_release_all(struct tg *tg)
{
	struct tgp_input zero = { 0 };
	unsigned long flags;

	spin_lock_irqsave(&tg->rx_lock, flags);
	tg->ts_valid = false;
	tg_report_input(tg, &zero, ktime_get());
	tg->ts_valid = false;
	spin_unlock_irqrestore(&tg->rx_lock, flags);
}

/* Under rx_lock: the last report again, now, e.g. with new stick offsets. */
static void tg_resend_locked(struct tg *tg)
{
	ktime_t now = ktime_get();

	if (ktime_before(now, tg->last_ts))
		now = tg->last_ts;
	tg->last_ts = now;
	tg_emit(tg, tg->input, &tg->last_in, tg->map_mask, tg->layout, now);
}

static void tg_handle_frame(struct tg *tg, u8 seq, u8 type, const u8 *p,
			    size_t len, ktime_t rx)
{
	tg->stats.rx_frames++;

	if (type >= TGP_RESPONSE && type < TGP_EVT_INPUT) {
		if (tg->pend.active && seq == tg->pend.seq &&
		    type == (tg->pend.type | TGP_RESPONSE)) {
			memcpy(tg->pend.buf, p, len);
			tg->pend.len = len;
			tg->pend.active = false;
			complete(&tg->pend.done);
		}
		return;
	}

	if (type != TGP_EVT_INPUT && type != TGP_EVT_HEALTH)
		return;
	if (tg->evt_seq_valid && seq != (u8)(tg->evt_seq + 1))
		tg->stats.evt_seq_gaps++;
	tg->evt_seq = seq;
	tg->evt_seq_valid = true;

	if (type == TGP_EVT_INPUT && len >= sizeof(struct tgp_input)) {
		tg->stats.input_frames++;
		tg_report_input(tg, (const struct tgp_input *)p, rx);
	} else if (type == TGP_EVT_HEALTH && len >= sizeof(struct tgp_health)) {
		tg->stats.health_frames++;
		memcpy(&tg->health, p, sizeof(tg->health));
		tg->health_valid = true;
	}
}

static void tg_handle_legacy(struct tg *tg, u8 type, const u8 *d, size_t len)
{
	tg->stats.rx_frames++;
	if (type != LEG_TYPE_CMD || !len || !tg->lpend.active)
		return;
	if (d[0] != tg->lpend.want[0] &&
	    (tg->lpend.n_want < 2 || d[0] != tg->lpend.want[1]))
		return;
	len = min(len, sizeof(tg->lpend.buf));
	memcpy(tg->lpend.buf, d, len);
	tg->lpend.len = len;
	tg->lpend.active = false;
	complete(&tg->lpend.done);
}

/* Returns bytes consumed at the start of buf, 0 if more are needed. */
static size_t tg_parse_one(struct tg *tg, const u8 *b, size_t avail, ktime_t rx)
{
	size_t plen, flen, i;
	u8 x;

	if (b[0] == TGP_SYNC0) {
		if (avail < 3)
			return avail >= 2 && b[1] != TGP_SYNC1 ? 1 : 0;
		if (b[1] != TGP_SYNC1 || b[2] > TGP_MAX_PAYLOAD)
			return 1;
		plen = b[2];
		flen = TGP_OVERHEAD + plen;
		if (avail < flen)
			return 0;
		if (crc_ccitt(0xffff, &b[2], 3 + plen) !=
		    get_unaligned_le16(&b[TGP_HDR_LEN + plen])) {
			tg->stats.rx_crc_errors++;
			return 1;
		}
		tg_handle_frame(tg, b[3], b[4], &b[TGP_HDR_LEN], plen, rx);
		return flen;
	}

	if (b[0] == LEG_MAGIC0) {
		for (i = 1; i < 4; i++) {
			if (i >= avail)
				return 0;
			if (b[i] != leg_magic[i])
				return 1;
		}
		if (avail < LEG_HDR_LEN)
			return 0;
		plen = get_unaligned_le16(&b[6]);
		if (plen > LEG_MAX_DATA)
			return 1;
		flen = LEG_HDR_LEN + plen + 1;
		if (avail < flen)
			return 0;
		for (x = 0, i = 4; i < flen - 1; i++)
			x ^= b[i];
		if (x != b[flen - 1]) {
			tg->stats.rx_crc_errors++;
			return 1;
		}
		tg_handle_legacy(tg, b[5], &b[LEG_HDR_LEN], plen);
		return flen;
	}

	tg->stats.rx_junk++;
	return 1;
}

static int tg_receive_buf(struct serdev_device *serdev, const unsigned char *data,
			  size_t count)
{
	struct tg *tg = serdev_device_get_drvdata(serdev);
	ktime_t rx = ktime_get();
	size_t total = count, n, pos, used;
	unsigned long flags;

	spin_lock_irqsave(&tg->rx_lock, flags);
	tg->last_rx = jiffies;
	tg->stats.rx_bytes += count;
	while (count) {
		n = min(count, sizeof(tg->rx_buf) - tg->rx_len);
		memcpy(&tg->rx_buf[tg->rx_len], data, n);
		tg->rx_len += n;
		data += n;
		count -= n;

		for (pos = 0; pos < tg->rx_len; pos += used) {
			used = tg_parse_one(tg, &tg->rx_buf[pos],
					    tg->rx_len - pos, rx);
			if (!used)
				break;
		}
		tg->rx_len -= pos;
		memmove(tg->rx_buf, &tg->rx_buf[pos], tg->rx_len);
		/* A full buffer that does not parse is noise: start over. */
		if (tg->rx_len == sizeof(tg->rx_buf)) {
			tg->stats.rx_junk += tg->rx_len;
			tg->rx_len = 0;
		}
	}
	spin_unlock_irqrestore(&tg->rx_lock, flags);

	return total;
}

static const struct serdev_device_ops tg_serdev_ops = {
	.receive_buf = tg_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

/* ---- commands (tg->lock held, sleeping) ------------------------------------ */

static int tg_write(struct tg *tg, const u8 *buf, size_t len)
{
	int ret;

	if (!tg->port_open)
		return -ENODEV;
	ret = serdev_device_write(tg->serdev, buf, len, msecs_to_jiffies(200));
	if (ret < 0)
		return ret;
	return ret == len ? 0 : -EIO;
}

static int tg_status_err(struct tg *tg, u8 type, const u8 *rsp, size_t len)
{
	u8 st = rsp[0];

	if (st == TGP_OK)
		return 0;
	dev_dbg(tg->dev, "command 0x%02x: status %u (id 0x%02x)\n", type, st,
		len > 1 ? rsp[1] : 0);
	switch (st) {
	case TGP_ERR_UNKNOWN_PARAM:
	case TGP_ERR_RANGE:
	case TGP_ERR_INCONSISTENT:
		return -EINVAL;
	case TGP_ERR_BUSY:
		return -EBUSY;
	default:
		return -EIO;
	}
}

/*
 * Sends a request and waits for its response. On success returns the
 * response length (status byte included) and copies it to rsp.
 */
static int tg_cmd_tries(struct tg *tg, u8 type, const void *req, size_t req_len,
			void *rsp, size_t rsp_max, unsigned int timeout_ms,
			unsigned int tries)
{
	u8 frame[TGP_MAX_FRAME];
	unsigned long flags;
	size_t n, len;
	int ret = -ETIMEDOUT;
	u8 seq;

	lockdep_assert_held(&tg->lock);
	if (WARN_ON(req_len > TGP_MAX_PAYLOAD))
		return -EINVAL;

	while (tries--) {
		spin_lock_irqsave(&tg->rx_lock, flags);
		seq = ++tg->seq;
		tg->pend.seq = seq;
		tg->pend.type = type;
		tg->pend.len = 0;
		tg->pend.active = true;
		reinit_completion(&tg->pend.done);
		spin_unlock_irqrestore(&tg->rx_lock, flags);

		n = tgp_encode(frame, seq, type, req, req_len);
		ret = tg_write(tg, frame, n);
		if (!ret &&
		    !wait_for_completion_timeout(&tg->pend.done,
						 msecs_to_jiffies(timeout_ms)))
			ret = -ETIMEDOUT;

		spin_lock_irqsave(&tg->rx_lock, flags);
		if (tg->pend.active) {
			tg->pend.active = false;
			/*
			 * Only a running MCU should answer every command:
			 * while it starts, detection polls it with short
			 * HELLOs that the booting MCU is expected to miss.
			 */
			if (ret == -ETIMEDOUT && tg->state == TG_RUNNING)
				tg->stats.cmd_timeouts++;
		} else if (ret == -ETIMEDOUT) {
			/* Answered between the timeout and taking the lock. */
			ret = 0;
		}
		len = tg->pend.len;
		spin_unlock_irqrestore(&tg->rx_lock, flags);

		if (ret == -ETIMEDOUT)
			continue;
		if (ret)
			return ret;
		if (!len)
			return -EPROTO;
		ret = tg_status_err(tg, type, tg->pend.buf, len);
		if (ret)
			return ret;
		len = min(len, rsp_max);
		if (rsp)
			memcpy(rsp, tg->pend.buf, len);
		return len;
	}
	return ret;
}

static int tg_cmd(struct tg *tg, u8 type, const void *req, size_t req_len,
		  void *rsp, size_t rsp_max)
{
	return tg_cmd_tries(tg, type, req, req_len, rsp, rsp_max, 100, 3);
}

/* Sets up to TGP_MAX_PARAMS_PER_FRAME parameters atomically. */
static int tg_set_params(struct tg *tg, const u8 *ids, const s32 *vals,
			 unsigned int n)
{
	u8 req[1 + TGP_MAX_PARAMS_PER_FRAME * 5];
	unsigned int i;

	if (WARN_ON(n > TGP_MAX_PARAMS_PER_FRAME))
		return -EINVAL;
	req[0] = n;
	for (i = 0; i < n; i++) {
		req[1 + 5 * i] = ids[i];
		put_unaligned_le32(vals[i], &req[2 + 5 * i]);
	}
	return min(tg_cmd(tg, TGP_CMD_SET_PARAM, req, 1 + 5 * n, NULL, 0), 0);
}

/*
 * Legacy request; waits for a reply whose first byte is one of the
 * @n_want codes in want0, want1 (n_want 0: no reply expected).
 */
static int tg_legacy(struct tg *tg, u8 type, const void *data, size_t len,
		     unsigned int n_want, u8 want0, u8 want1, u8 *rsp,
		     size_t *rsp_len, unsigned int timeout_ms)
{
	u8 frame[LEG_HDR_LEN + LEG_CHUNK + 1];
	unsigned long flags;
	size_t n;
	int ret;

	lockdep_assert_held(&tg->lock);
	spin_lock_irqsave(&tg->rx_lock, flags);
	tg->lpend.n_want = n_want;
	tg->lpend.want[0] = want0;
	tg->lpend.want[1] = want1;
	tg->lpend.len = 0;
	tg->lpend.active = n_want;
	reinit_completion(&tg->lpend.done);
	spin_unlock_irqrestore(&tg->rx_lock, flags);

	n = leg_encode(frame, ++tg->leg_seq, type, data, len);
	ret = tg_write(tg, frame, n);
	if (!ret && n_want &&
	    !wait_for_completion_timeout(&tg->lpend.done,
					 msecs_to_jiffies(timeout_ms)))
		ret = -ETIMEDOUT;

	spin_lock_irqsave(&tg->rx_lock, flags);
	tg->lpend.active = false;
	if (!ret && rsp) {
		n = min(tg->lpend.len, *rsp_len);
		memcpy(rsp, tg->lpend.buf, n);
		*rsp_len = n;
	}
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	return ret;
}

/* Single-byte legacy command; waits for a reply starting with @want. */
static int tg_legacy_cmd(struct tg *tg, u8 cmd, u8 want, unsigned int timeout_ms)
{
	return tg_legacy(tg, LEG_TYPE_CMD, &cmd, 1, timeout_ms ? 1 : 0, want, 0,
			 NULL, NULL, timeout_ms);
}

/* ---- power ----------------------------------------------------------------- */

static bool tg_power_wanted(struct tg *tg)
{
	unsigned long flags;
	bool wanted;

	spin_lock_irqsave(&tg->power_lock, flags);
	wanted = !tg->stopping && !tg->suspended &&
		 (!tg->has_panels || tg->panel_on[0] || tg->panel_on[1]);
	spin_unlock_irqrestore(&tg->power_lock, flags);
	return wanted;
}

static void tg_reset_pulse(struct tg *tg)
{
	gpiod_set_value_cansleep(tg->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(tg->reset_gpio, 0);
}

static void tg_set_state(struct tg *tg, enum tg_state st)
{
	tg->state = st;
	sysfs_notify(&tg->cdev->kobj, NULL, "state");
}

static void tg_power_off_locked(struct tg *tg)
{
	unsigned long flags;

	cancel_delayed_work(&tg->live_work);
	if (!tg->powered)
		return;
	if (tg->port_open) {
		serdev_device_close(tg->serdev);
		tg->port_open = false;
	}
	gpiod_set_value_cansleep(tg->reset_gpio, 1);
	if (tg->boot_gpio)
		gpiod_set_value_cansleep(tg->boot_gpio, 0);
	regulator_disable(tg->levelshifter);
	regulator_disable(tg->vdd);
	tg->powered = false;
	tg->hello_valid = false;
	tg->fw_matched = false;

	spin_lock_irqsave(&tg->rx_lock, flags);
	tg->rx_len = 0;
	tg->evt_seq_valid = false;
	tg->health_valid = false;
	tg->offset_live = false;
	memset(tg->offset, 0, sizeof(tg->offset));
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	tg_release_all(tg);
	tg_set_state(tg, TG_OFF);
}

static int tg_power_on_locked(struct tg *tg)
{
	int ret;

	if (tg->powered)
		return 0;
	/* Held in reset with BOOT0 low while the rails come up. */
	gpiod_set_value_cansleep(tg->reset_gpio, 1);
	if (tg->boot_gpio)
		gpiod_set_value_cansleep(tg->boot_gpio, 0);
	ret = regulator_enable(tg->vdd);
	if (ret)
		return ret;
	ret = regulator_enable(tg->levelshifter);
	if (ret)
		goto err_vdd;
	ret = serdev_device_open(tg->serdev);
	if (ret)
		goto err_ls;
	tg->port_open = true;
	serdev_device_set_flow_control(tg->serdev, false);
	serdev_device_set_baudrate(tg->serdev, TGP_BAUD_DEFAULT);
	tg->link_baud = TGP_BAUD_DEFAULT;
	tg->powered = true;
	msleep(20);
	gpiod_set_value_cansleep(tg->reset_gpio, 0);
	return 0;

err_ls:
	regulator_disable(tg->levelshifter);
err_vdd:
	regulator_disable(tg->vdd);
	return ret;
}

/* ---- image and update -------------------------------------------------------- */

static int tg_check_image(struct tg *tg, const struct firmware *fw)
{
	const struct tgp_desc *d;
	size_t size = fw->size;
	u32 crc, sp, pc;

	if (size < TGP_DESC_OFFSET + sizeof(*d) + 4 || size % 4 ||
	    size > TG_APP_MAX_SIZE)
		return -EINVAL;
	/*
	 * The bootloader starts whatever it stored, so an image that passes
	 * the CRC but would fault before its link is up cannot be replaced
	 * over the UART: check the initial stack pointer and reset vector.
	 */
	sp = get_unaligned_le32(&fw->data[0]);
	pc = get_unaligned_le32(&fw->data[4]);
	if (sp <= TG_SRAM_BASE || sp > TG_SRAM_BASE + TG_SRAM_SIZE || sp % 8 ||
	    !(pc & 1) || (pc & ~1) < TG_APP_BASE + TGP_DESC_OFFSET ||
	    (pc & ~1) >= TG_APP_BASE + size)
		return -EINVAL;
	d = (const struct tgp_desc *)&fw->data[TGP_DESC_OFFSET];
	if (le32_to_cpu(d->magic) != TGP_DESC_MAGIC ||
	    le32_to_cpu(d->image_size) != size - 4 ||
	    d->proto_major != TGP_PROTO_MAJOR ||
	    !memchr(d->version, 0, sizeof(d->version)))
		return -EINVAL;
	crc = ~crc32_le(~0, fw->data, size - 4);
	if (crc != get_unaligned_le32(&fw->data[size - 4]))
		return -EINVAL;

	tg->fw_crc = crc;
	tg->fw_ver[0] = d->fw_major;
	tg->fw_ver[1] = d->fw_minor;
	tg->fw_ver[2] = d->fw_patch;
	strscpy(tg->fw_version, d->version, sizeof(tg->fw_version));
	tg->fw = fw;
	return 0;
}

/* Whether the cached HELLO reports exactly the bundled image. */
static bool tg_hello_matches(const struct tg *tg)
{
	const struct tgp_hello_rsp *h = &tg->hello;

	return tg->fw && tg->hello_valid &&
	       le32_to_cpu(h->image_crc) == tg->fw_crc &&
	       le32_to_cpu(h->image_crc_calc) == tg->fw_crc &&
	       h->fw_major == tg->fw_ver[0] && h->fw_minor == tg->fw_ver[1] &&
	       h->fw_patch == tg->fw_ver[2];
}

/*
 * The image is requested at probe without blocking it: the module loads
 * from vendor_boot before /vendor is mounted, so the image usually comes
 * from ueventd's firmware loader a few seconds later. A start that ran
 * before it arrived is checked again here.
 */
static void tg_fw_loaded(const struct firmware *fw, void *context)
{
	struct tg *tg = context;

	mutex_lock(&tg->lock);
	if (!fw) {
		dev_err(tg->dev, "%s not found: cannot verify or update the MCU\n",
			TG_FW_NAME);
	} else if (tg_check_image(tg, fw)) {
		dev_err(tg->dev, "%s is not a valid image\n", TG_FW_NAME);
		release_firmware(fw);
	} else if (tg->state == TG_RUNNING && !tg->fw_matched) {
		/*
		 * The MCU was started before the image arrived. When the
		 * HELLO it answered already names this image there is
		 * nothing to update; otherwise power_work restarts it.
		 */
		if (tg_hello_matches(tg))
			tg->fw_matched = true;
		else
			tg->fw_recheck = true;
	}
	tg->fw_wait = false;
	mutex_unlock(&tg->lock);

	queue_work(tg->wq, &tg->power_work);
	complete(&tg->fw_done);
}

/*
 * Stock bootloader protocol: 0xE9 (the application erases its valid flag
 * and resets; the bootloader then announces itself with 0xEA), 0xEB with
 * the size, the image in 256-byte data frames each acknowledged, 0xED, and
 * 0xEE when the bootloader has marked the image valid.
 */
static int tg_flash_locked(struct tg *tg)
{
	const struct firmware *fw = tg->fw;
	u8 param[9] = { LEG_UPGRADE_PARAM };
	size_t sent = 0, n;
	int ret;

	tg_set_state(tg, TG_FLASHING);
	tg->stats.flashes++;
	dev_info(tg->dev, "updating the MCU to %s\n", tg->fw_version);

	/* Once, as the stock driver does: a repeat would reach the bootloader. */
	ret = tg_legacy_cmd(tg, LEG_UPGRADE_START, LEG_UPGRADE_READY, 3000);
	if (ret)
		goto fail;
	if (!tg_power_wanted(tg)) {
		ret = -ECANCELED;
		goto fail;
	}

	put_unaligned_be32(fw->size, &param[1]);
	put_unaligned_be32(0, &param[5]);	/* the bootloader ignores it */
	ret = tg_legacy(tg, LEG_TYPE_CMD, param, sizeof(param), 2,
			LEG_UPGRADE_PARAM, LEG_UPGRADE_ACK, NULL, NULL, 2000);
	if (ret)
		goto fail;

	while (sent < fw->size) {
		if (!tg_power_wanted(tg)) {
			/* Safe to stop: the bootloader stays resident. */
			ret = -ECANCELED;
			goto fail;
		}
		n = min_t(size_t, fw->size - sent, LEG_CHUNK);
		ret = tg_legacy(tg, LEG_TYPE_DATA, &fw->data[sent], n, 2,
				LEG_UPGRADE_ACK, LEG_UPGRADE_PARAM, NULL, NULL,
				2000);
		if (ret)
			goto fail;
		sent += n;
	}

	ret = tg_legacy_cmd(tg, LEG_UPGRADE_LAST, LEG_UPGRADE_DONE, 3000);
	if (ret)
		goto fail;
	/* The stock flow answers 0xEE with a NOP; harmless if unanswered. */
	tg_legacy_cmd(tg, LEG_NOP, LEG_NOP, 1000);
	tg_reset_pulse(tg);
	dev_info(tg->dev, "MCU updated (%zu bytes)\n", sent);
	return 0;

fail:
	if (ret == -ECANCELED)
		dev_info(tg->dev, "MCU update stopped at %zu/%zu bytes, resumes at the next power on\n",
			 sent, fw->size);
	else
		dev_err(tg->dev, "MCU update failed at %zu/%zu bytes: %d\n",
			sent, fw->size, ret);
	tg_reset_pulse(tg);
	return ret;
}

/* ---- bring-up ---------------------------------------------------------------- */

enum tg_detect {
	TG_DET_MATCH,		/* our firmware, the bundled image */
	TG_DET_OURS,		/* our protocol, another image */
	TG_DET_FOREIGN,		/* stock application or bootloader */
	TG_DET_SILENT,
};

/* Classifies a HELLO answer; -ETIMEDOUT (or another error) if none. */
static int tg_hello_locked(struct tg *tg, unsigned int timeout_ms,
			   unsigned int tries)
{
	struct tgp_hello_rsp *h = &tg->hello;
	u8 req[2] = { TGP_PROTO_MAJOR, 0 };
	int ret;

	memset(h, 0, sizeof(*h));
	ret = tg_cmd_tries(tg, TGP_CMD_HELLO, req, sizeof(req), h, sizeof(*h),
			   timeout_ms, tries);
	if (ret < 0)
		return ret;
	if (ret < (int)sizeof(*h))
		return -EPROTO;
	tg->hello_valid = true;
	if (h->proto_major != TGP_PROTO_MAJOR)
		return TG_DET_FOREIGN;
	if (tg_hello_matches(tg))
		return TG_DET_MATCH;
	return TG_DET_OURS;
}

/*
 * Polls with HELLO and the legacy GET_VERSION alternately. The stock
 * bootloader may answer GET_VERSION ("B...") for a while after reset even
 * when it then starts a valid application, so a bootloader answer only
 * counts if HELLO never succeeds within the window.
 */
static int tg_detect_locked(struct tg *tg)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);
	u8 cmd = LEG_GET_VERSION;
	bool bootloader = false;
	u8 ver[64];
	size_t vlen;
	int det, ret;

	tg->hello_valid = false;
	do {
		if (!tg_power_wanted(tg))
			return -ECANCELED;
		det = tg_hello_locked(tg, 50, 1);
		if (det >= 0)
			return det;

		vlen = sizeof(ver) - 1;
		ret = tg_legacy(tg, LEG_TYPE_CMD, &cmd, 1, 1, LEG_GET_VERSION, 0,
				ver, &vlen, 100);
		if (!ret && vlen > 1) {
			ver[vlen] = 0;
			if (ver[1] != 'B') {
				/*
				 * Our firmware answers GET_VERSION too, from
				 * the moment its link is up, which can be
				 * just after a HELLO was missed: ask again.
				 */
				det = tg_hello_locked(tg, 100, 3);
				if (det >= 0)
					return det;
				dev_info(tg->dev, "MCU runs \"%s\"\n", &ver[1]);
				return TG_DET_FOREIGN;
			}
			if (!bootloader)
				dev_dbg(tg->dev, "bootloader answers \"%s\"\n", &ver[1]);
			bootloader = true;
		}
	} while (time_before(jiffies, deadline));

	if (bootloader) {
		dev_info(tg->dev, "MCU stays in its bootloader\n");
		return TG_DET_FOREIGN;
	}
	return TG_DET_SILENT;
}

static int tg_switch_baud_locked(struct tg *tg)
{
	__le32 req = cpu_to_le32(baud);
	int ret;

	if (baud == TGP_BAUD_DEFAULT || tg->baud_failed)
		return 0;
	ret = tg_cmd(tg, TGP_CMD_SET_BAUD, &req, sizeof(req), NULL, 0);
	if (ret < 0) {
		dev_warn(tg->dev, "MCU refused %u baud: %d\n", baud, ret);
		return 0;
	}
	serdev_device_wait_until_sent(tg->serdev, msecs_to_jiffies(50));
	serdev_device_set_baudrate(tg->serdev, baud);
	usleep_range(1000, 2000);
	/* Any valid frame commits the new rate on the MCU. */
	ret = tg_cmd_tries(tg, TGP_CMD_PING, NULL, 0, NULL, 0, 40, 3);
	if (ret >= 0) {
		tg->link_baud = baud;
		return 0;
	}

	/* The MCU falls back to 115200 by itself after 200 ms. */
	dev_warn(tg->dev, "no answer at %u baud, staying at %u\n", baud,
		 TGP_BAUD_DEFAULT);
	tg->baud_failed = true;
	serdev_device_set_baudrate(tg->serdev, TGP_BAUD_DEFAULT);
	msleep(300);
	ret = tg_cmd(tg, TGP_CMD_PING, NULL, 0, NULL, 0);
	return ret < 0 ? ret : 0;
}

static void tg_set_cal_defaults(struct tg *tg)
{
	unsigned int s;

	for (s = 0; s < 2; s++) {
		s32 *c = &tg->cal[s * TG_CAL_STICK];

		c[0] = 0;
		c[1] = 0;
		c[2] = -30000;
		c[3] = 30000;
		c[4] = -30000;
		c[5] = 30000;
		c[TGP_SP_DEADZONE] = 1638;	/* 5 % */
	}
	for (s = 0; s < 2; s++) {
		tg->cal[2 * TG_CAL_STICK + 2 * s] = 1480 * 16;	/* rest, 12.4 */
		tg->cal[2 * TG_CAL_STICK + 2 * s + 1] = 0;	/* pressed */
	}
	tg->press_th = 16384;
	tg->release_th = 12288;
}

static int tg_push_calibration(struct tg *tg)
{
	u8 ids[TG_CAL_VALUES + 4];
	s32 vals[TG_CAL_VALUES + 4];
	unsigned int i, n = 0, s, t;

	for (s = 0; s < 2; s++)
		for (i = 0; i < TG_CAL_STICK; i++) {
			ids[n] = TGP_P_STICK_BASE + 8 * s + i;
			vals[n++] = tg->cal[s * TG_CAL_STICK + i];
		}
	for (t = 0; t < 2; t++) {
		u8 base = TGP_P_TRIGGER_BASE + 4 * t;
		const s32 *c = &tg->cal[2 * TG_CAL_STICK + 2 * t];

		ids[n] = base + TGP_TP_REST;
		vals[n++] = c[0];
		ids[n] = base + TGP_TP_PRESSED;
		vals[n++] = c[1];
		ids[n] = base + TGP_TP_PRESS_TH;
		vals[n++] = tg->press_th;
		ids[n] = base + TGP_TP_RELEASE_TH;
		vals[n++] = tg->release_th;
	}
	/* One frame: the groups are cross-checked as a whole. */
	return tg_set_params(tg, ids, vals, n);
}

static int tg_push_config_locked(struct tg *tg)
{
	u8 ids[TG_NUM_TUNABLES + 2];
	s32 vals[TG_NUM_TUNABLES + 2];
	unsigned int i;
	int ret;

	ret = tg_push_calibration(tg);
	if (ret == -EINVAL) {
		/* Run uncalibrated rather than not at all. */
		dev_err(tg->dev, "calibration rejected, using defaults\n");
		tg_set_cal_defaults(tg);
		ret = tg_push_calibration(tg);
	}
	if (ret)
		return ret;
	for (i = 0; i < TG_NUM_TUNABLES; i++) {
		ids[i] = tg_tunables[i].id;
		vals[i] = tg->tunables[i];
	}
	ids[i] = TGP_P_INPUT_MASK;
	vals[i++] = ~tg->disable_mask & TGP_INPUT_MASK_ALL;
	ids[i] = TGP_P_HEALTH_INTERVAL_MS;
	vals[i++] = TG_HEALTH_MS;
	return tg_set_params(tg, ids, vals, i);
}

static int tg_stream_locked(struct tg *tg, bool on)
{
	u8 id = TGP_P_STREAM_ENABLE;
	s32 v = on;

	return tg_set_params(tg, &id, &v, 1);
}

static int tg_start_locked(struct tg *tg)
{
	unsigned long flags;
	unsigned int cycles;
	int det, ret;

	tg_set_state(tg, TG_STARTING);
	for (cycles = 0; ; cycles++) {
		if (cycles >= 4)
			return -EIO;
		det = tg_detect_locked(tg);
		if (det < 0)
			return det;
		if (det == TG_DET_MATCH)
			break;
		if (det == TG_DET_SILENT) {
			/*
			 * Our firmware with a dead transmit path still hears
			 * this and hands over to the bootloader; nothing else
			 * listening is harmed by it.
			 */
			dev_warn(tg->dev, "MCU silent, power cycling\n");
			tg_legacy_cmd(tg, LEG_UPGRADE_START, 0, 0);
			msleep(20);
			tg_power_off_locked(tg);
			msleep(100);
			ret = tg_power_on_locked(tg);
			if (ret)
				return ret;
			tg_set_state(tg, TG_STARTING);
			continue;
		}
		if (!tg->fw || tg->flash_count >= TG_MAX_FLASHES) {
			if (det == TG_DET_OURS) {
				/* tg_fw_loaded() checks it again. */
				if (tg->fw_wait)
					break;
				dev_warn(tg->dev, "running an unverified MCU image\n");
				break;
			}
			if (tg->fw_wait) {
				dev_info(tg->dev, "MCU needs an update, waiting for %s\n",
					 TG_FW_NAME);
				return -EAGAIN;
			}
			dev_err(tg->dev, "MCU runs foreign firmware and cannot be updated\n");
			return -ENOEXEC;
		}
		ret = tg_flash_locked(tg);
		if (ret == -ECANCELED)
			return ret;
		tg->flash_count++;
		tg_set_state(tg, TG_STARTING);
		msleep(50);
	}
	tg->fw_matched = det == TG_DET_MATCH;
	if (tg->hello.flags & TGP_HELLO_SAFE_MODE)
		dev_warn(tg->dev, "MCU in safe mode after %u failed boots (fault pc 0x%08x)\n",
			 tg->hello.boot_failures, le32_to_cpu(tg->hello.fault_pc));

	ret = tg_switch_baud_locked(tg);
	if (ret)
		return ret;
	ret = tg_push_config_locked(tg);
	if (ret)
		return ret;
	ret = tg_stream_locked(tg, true);
	if (ret)
		return ret;

	tg->last_rx = jiffies;
	tg->retries = 0;
	spin_lock_irqsave(&tg->rx_lock, flags);
	tg->offset_live = true;
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	tg_set_state(tg, TG_RUNNING);
	queue_delayed_work(tg->wq, &tg->live_work, msecs_to_jiffies(TG_LIVENESS_MS));
	return 0;
}

static void tg_apply_power_locked(struct tg *tg)
{
	int ret;

	if (!tg_power_wanted(tg)) {
		tg_power_off_locked(tg);
		return;
	}
	if (tg->state == TG_RUNNING) {
		if (!tg->fw_recheck)
			return;
		tg_power_off_locked(tg);
	}
	tg->fw_recheck = false;

	ret = tg_power_on_locked(tg);
	if (!ret)
		ret = tg_start_locked(tg);
	if (!ret || ret == -ECANCELED || ret == -EAGAIN) {
		/* -EAGAIN: tg_fw_loaded() queues power_work again. */
		if (ret)
			tg_power_off_locked(tg);
		return;
	}

	dev_err(tg->dev, "MCU start failed: %d\n", ret);
	tg_power_off_locked(tg);
	tg_set_state(tg, TG_FAILED);
	if (++tg->retries <= TG_MAX_RETRIES)
		queue_delayed_work(tg->wq, &tg->live_work,
				   msecs_to_jiffies(TG_RETRY_MS));
}

static void tg_power_work(struct work_struct *work)
{
	struct tg *tg = container_of(work, struct tg, power_work);

	mutex_lock(&tg->lock);
	tg_apply_power_locked(tg);
	mutex_unlock(&tg->lock);
}

/* Liveness: the MCU sends at least a health frame every second. Also
 * retries a failed start.
 */
static void tg_live_work(struct work_struct *work)
{
	struct tg *tg = container_of(to_delayed_work(work), struct tg, live_work);
	unsigned long last;

	mutex_lock(&tg->lock);
	if (tg->state == TG_RUNNING) {
		last = READ_ONCE(tg->last_rx);
		if (time_before(jiffies, last + msecs_to_jiffies(TG_LIVENESS_MS))) {
			queue_delayed_work(tg->wq, &tg->live_work,
					   msecs_to_jiffies(TG_LIVENESS_MS / 2));
			goto out;
		}
		dev_warn(tg->dev, "MCU stopped responding, restarting it\n");
		tg->stats.recoveries++;
		tg_power_off_locked(tg);
		msleep(100);
	}
	if (tg->state != TG_RUNNING)
		tg_apply_power_locked(tg);
out:
	mutex_unlock(&tg->lock);
}

/* ---- panels and system PM --------------------------------------------------- */

static void tg_panel_cb(enum panel_event_notifier_tag tag,
			struct panel_event_notification *n, void *data)
{
	struct tg *tg = data;
	unsigned long flags;
	int idx;
	bool on;

	if (!n)
		return;
	if (tag == PANEL_EVENT_NOTIFICATION_PRIMARY)
		idx = 0;
	else if (tag == PANEL_EVENT_NOTIFICATION_SECONDARY)
		idx = 1;
	else
		return;

	switch (n->notif_type) {
	case DRM_PANEL_EVENT_BLANK:
	case DRM_PANEL_EVENT_BLANK_LP:
		if (!n->notif_data.early_trigger)
			return;
		on = false;
		break;
	case DRM_PANEL_EVENT_UNBLANK:
		if (n->notif_data.early_trigger)
			return;
		on = true;
		break;
	default:
		return;
	}

	spin_lock_irqsave(&tg->power_lock, flags);
	tg->panel_on[idx] = on;
	if (!tg->stopping && !tg->suspended)
		queue_work(tg->wq, &tg->power_work);
	spin_unlock_irqrestore(&tg->power_lock, flags);
}

/* Before any device is created: the panels usually defer the probe. */
static int tg_find_panels(struct tg *tg)
{
	static const char * const props[2] = { "panel", "secondary-panel" };
	struct device_node *np;
	struct drm_panel *panel;
	int i;

	for (i = 0; i < 2; i++) {
		np = of_parse_phandle(tg->dev->of_node, props[i], 0);
		if (!np)
			continue;
		panel = of_drm_find_panel(np);
		of_node_put(np);
		if (IS_ERR(panel))
			return dev_err_probe(tg->dev, PTR_ERR(panel),
					     "%s not found\n", props[i]);
		tg->panel[i] = panel;
	}
	return 0;
}

static int tg_register_panels(struct tg *tg)
{
	static const enum panel_event_notifier_tag tags[2] = {
		PANEL_EVENT_NOTIFICATION_PRIMARY,
		PANEL_EVENT_NOTIFICATION_SECONDARY,
	};
	static const enum panel_event_notifier_client clients[2] = {
		PANEL_EVENT_NOTIFIER_CLIENT_JOYSTICK,
		PANEL_EVENT_NOTIFIER_CLIENT_JOYSTICK_SEC,
	};
	void *cookie;
	int i;

	for (i = 0; i < 2; i++) {
		if (!tg->panel[i])
			continue;
		cookie = panel_event_notifier_register(tags[i], clients[i],
						       tg->panel[i], tg_panel_cb,
						       tg);
		if (IS_ERR(cookie))
			return dev_err_probe(tg->dev, PTR_ERR(cookie),
					     "panel %d notifier\n", i);
		tg->panel_cookie[i] = cookie;
		tg->panel_on[i] = true;	/* until told otherwise */
		tg->has_panels = true;
	}
	return 0;
}

static void tg_unregister_panels(struct tg *tg)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (tg->panel_cookie[i])
			panel_event_notifier_unregister(tg->panel_cookie[i]);
		tg->panel_cookie[i] = NULL;
	}
}

static int __maybe_unused tg_suspend(struct device *dev)
{
	struct tg *tg = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&tg->power_lock, flags);
	tg->suspended = true;
	spin_unlock_irqrestore(&tg->power_lock, flags);
	cancel_work_sync(&tg->power_work);
	cancel_delayed_work_sync(&tg->live_work);

	mutex_lock(&tg->lock);
	tg_power_off_locked(tg);
	mutex_unlock(&tg->lock);
	return 0;
}

static int __maybe_unused tg_resume(struct device *dev)
{
	struct tg *tg = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&tg->power_lock, flags);
	tg->suspended = false;
	spin_unlock_irqrestore(&tg->power_lock, flags);
	mutex_lock(&tg->lock);
	tg->retries = 0;
	mutex_unlock(&tg->lock);
	queue_work(tg->wq, &tg->power_work);
	return 0;
}

static SIMPLE_DEV_PM_OPS(tg_pm_ops, tg_suspend, tg_resume);

/* ---- sysfs ABI (/sys/class/thor-gamepad/gamepad/) ---------------------------- */

/* Takes the lock and, if the MCU runs, returns 1 (lock held). */
static int tg_lock_running(struct tg *tg)
{
	int ret = mutex_lock_interruptible(&tg->lock);

	if (ret)
		return ret;
	return tg->state == TG_RUNNING;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", tg_state_names[READ_ONCE(tg->state)]);
}
static DEVICE_ATTR_RO(state);

static ssize_t firmware_version_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&tg->lock);
	if (tg->hello_valid && tg->fw_matched)
		ret = sysfs_emit(buf, "%s\n", tg->fw_version);
	else if (tg->hello_valid)
		ret = sysfs_emit(buf, "%u.%03u.%02u unverified\n",
				 tg->hello.fw_major, tg->hello.fw_minor,
				 tg->hello.fw_patch);
	else
		ret = sysfs_emit(buf, "unknown\n");
	mutex_unlock(&tg->lock);
	return ret;
}
static DEVICE_ATTR_RO(firmware_version);

static ssize_t firmware_info_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	const struct tgp_hello_rsp *h = &tg->hello;
	ssize_t n = 0;

	mutex_lock(&tg->lock);
	n += sysfs_emit_at(buf, n, "state: %s\n", tg_state_names[tg->state]);
	n += sysfs_emit_at(buf, n, "bundled: %s crc32 %08x\n",
			   tg->fw ? tg->fw_version : "none", tg->fw_crc);
	n += sysfs_emit_at(buf, n, "flashes: %u\nbaud: %u\n", tg->flash_count,
			   tg->link_baud);
	if (tg->hello_valid) {
		n += sysfs_emit_at(buf, n, "protocol: %u.%u\nfirmware: %u.%u.%u\n",
				   h->proto_major, h->proto_minor, h->fw_major,
				   h->fw_minor, h->fw_patch);
		n += sysfs_emit_at(buf, n, "bootloader: %u\nflags: 0x%02x\n",
				   h->bl_major, h->flags);
		n += sysfs_emit_at(buf, n, "image_crc: %08x computed %08x\n",
				   le32_to_cpu(h->image_crc),
				   le32_to_cpu(h->image_crc_calc));
		n += sysfs_emit_at(buf, n, "flash_kb: %u\nsram_kb: %u\nuid: %*phN\n",
				   le16_to_cpu(h->flash_kb), le16_to_cpu(h->sram_kb),
				   (int)sizeof(h->uid), h->uid);
		n += sysfs_emit_at(buf, n,
				   "reset_cause: 0x%02x\nboot_failures: %u\nboot_count: %u\n",
				   h->reset_cause, h->boot_failures,
				   le16_to_cpu(h->boot_count));
		n += sysfs_emit_at(buf, n, "sensor_init: %u %u\n",
				   h->sensor_init[0], h->sensor_init[1]);
		n += sysfs_emit_at(buf, n, "fault: pc %08x lr %08x\n",
				   le32_to_cpu(h->fault_pc), le32_to_cpu(h->fault_lr));
	}
	mutex_unlock(&tg->lock);
	return n;
}
static DEVICE_ATTR_RO(firmware_info);

static int tg_check_calibration(const s32 *c)
{
	unsigned int s, t;

	for (s = 0; s < 2; s++) {
		const s32 *v = &c[s * TG_CAL_STICK];

		for (t = 0; t < 6; t++)
			if (v[t] < -32767 || v[t] > 32767)
				return -EINVAL;
		if (v[0] - v[2] < TG_STICK_MIN_HALF || v[3] - v[0] < TG_STICK_MIN_HALF ||
		    v[1] - v[4] < TG_STICK_MIN_HALF || v[5] - v[1] < TG_STICK_MIN_HALF)
			return -EINVAL;
		if (v[6] < 0 || v[6] > TG_STICK_MAX_DZ)
			return -EINVAL;
	}
	for (t = 0; t < 2; t++) {
		const s32 *v = &c[2 * TG_CAL_STICK + 2 * t];

		if (v[0] < 0 || v[0] > 65535 || v[1] < 0 || v[1] > 65535)
			return -EINVAL;
		if (abs(v[0] - v[1]) < TG_TRIGGER_MIN_SPAN)
			return -EINVAL;
	}
	return 0;
}

/* Parses exactly @n whitespace-separated decimal integers. */
static int tg_parse_s32s(const char *buf, s32 *v, unsigned int n)
{
	char *copy, *p, *tok;
	unsigned int i = 0;
	int ret = 0;

	copy = kstrdup(buf, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	p = strim(copy);
	while ((tok = strsep(&p, " \t\n")) != NULL) {
		if (!*tok)
			continue;
		if (i == n || kstrtos32(tok, 10, &v[i++])) {
			ret = -EINVAL;
			break;
		}
	}
	if (!ret && i != n)
		ret = -EINVAL;
	kfree(copy);
	return ret;
}

static ssize_t calibration_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	ssize_t n = 0;
	unsigned int i;

	mutex_lock(&tg->lock);
	for (i = 0; i < TG_CAL_VALUES; i++)
		n += sysfs_emit_at(buf, n, "%d%c", tg->cal[i],
				   i == TG_CAL_VALUES - 1 ? '\n' : ' ');
	mutex_unlock(&tg->lock);
	return n;
}

static ssize_t calibration_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct tg *tg = dev_get_drvdata(dev);
	s32 v[TG_CAL_VALUES], old[TG_CAL_VALUES];
	int ret;

	ret = tg_parse_s32s(buf, v, TG_CAL_VALUES);
	if (ret)
		return ret;
	ret = tg_check_calibration(v);
	if (ret)
		return ret;

	ret = tg_lock_running(tg);
	if (ret < 0)
		return ret;
	memcpy(old, tg->cal, sizeof(old));
	memcpy(tg->cal, v, sizeof(v));
	if (ret) {
		ret = tg_push_calibration(tg);
		if (ret)
			memcpy(tg->cal, old, sizeof(old));
	}
	mutex_unlock(&tg->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(calibration);

static int tg_get_raw(struct tg *tg, struct tgp_raw_rsp *r, bool reset)
{
	u8 flags = reset ? TGP_RAW_RESET_RANGE : 0;
	int ret;

	ret = tg_lock_running(tg);
	if (ret <= 0) {
		if (!ret)
			mutex_unlock(&tg->lock);
		return ret ? ret : -ENODEV;
	}
	ret = tg_cmd(tg, TGP_CMD_GET_RAW, &flags, 1, r, sizeof(*r));
	mutex_unlock(&tg->lock);
	if (ret < 0)
		return ret;
	return ret < sizeof(*r) ? -EPROTO : 0;
}

/* Uncalibrated values in calibration units: lx ly rx ry lt rt buttons. */
static ssize_t raw_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	struct tgp_raw_rsp r;
	int ret = tg_get_raw(tg, &r, false);

	if (ret)
		return ret;
	return sysfs_emit(buf, "%d %d %d %d %u %u 0x%04x\n",
			  (s16)le16_to_cpu(r.stick[0]), (s16)le16_to_cpu(r.stick[1]),
			  (s16)le16_to_cpu(r.stick[2]), (s16)le16_to_cpu(r.stick[3]),
			  le16_to_cpu(r.trigger[0]), le16_to_cpu(r.trigger[1]),
			  le16_to_cpu(r.buttons));
}
static DEVICE_ATTR_RO(raw);

/* Extremes since the last reset: lx_min lx_max ly_min ly_max rx_min rx_max
 * ry_min ry_max lt_min lt_max rt_min rt_max. Any write resets.
 */
static ssize_t raw_range_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	struct tgp_raw_rsp r;
	ssize_t n = 0;
	int ret = tg_get_raw(tg, &r, false);
	unsigned int i;

	if (ret)
		return ret;
	for (i = 0; i < 4; i++)
		n += sysfs_emit_at(buf, n, "%d %d ", (s16)le16_to_cpu(r.stick_min[i]),
				   (s16)le16_to_cpu(r.stick_max[i]));
	n += sysfs_emit_at(buf, n, "%u %u %u %u\n", le16_to_cpu(r.trigger_min[0]),
			   le16_to_cpu(r.trigger_max[0]), le16_to_cpu(r.trigger_min[1]),
			   le16_to_cpu(r.trigger_max[1]));
	return n;
}

static ssize_t raw_range_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct tg *tg = dev_get_drvdata(dev);
	struct tgp_raw_rsp r;
	int ret = tg_get_raw(tg, &r, true);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(raw_range);

static const char * const tg_trigger_mode_names[] = {
	[TG_TRIGGER_ANALOG] = "analog",
	[TG_TRIGGER_DIGITAL] = "digital",
	[TG_TRIGGER_BOTH] = "both",
};

static ssize_t trigger_mode_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n",
			  tg_trigger_mode_names[READ_ONCE(tg->trigger_mode)]);
}

static ssize_t trigger_mode_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct tg *tg = dev_get_drvdata(dev);
	int i = sysfs_match_string(tg_trigger_mode_names, buf);

	if (i < 0)
		return i;
	WRITE_ONCE(tg->trigger_mode, i);
	return count;
}
static DEVICE_ATTR_RW(trigger_mode);

/* "press release", calibrated trigger units (0..32767), both triggers. */
static ssize_t trigger_threshold_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u %u\n", READ_ONCE(tg->press_th),
			  READ_ONCE(tg->release_th));
}

static ssize_t trigger_threshold_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct tg *tg = dev_get_drvdata(dev);
	s32 th[2], press, release;
	u16 old_p, old_r;
	int ret;

	ret = tg_parse_s32s(buf, th, 2);
	if (ret)
		return ret;
	press = th[0];
	release = th[1];
	if (press < 1 || press > 32767 || release < 0 || release >= press)
		return -EINVAL;
	ret = tg_lock_running(tg);
	if (ret < 0)
		return ret;
	old_p = tg->press_th;
	old_r = tg->release_th;
	tg->press_th = press;
	tg->release_th = release;
	if (ret) {
		ret = tg_push_calibration(tg);
		if (ret) {
			tg->press_th = old_p;
			tg->release_th = old_r;
		}
	}
	mutex_unlock(&tg->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(trigger_threshold);

static ssize_t layout_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", tg_layout_names[READ_ONCE(tg->layout)]);
}

static ssize_t layout_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct tg *tg = dev_get_drvdata(dev);
	enum tg_layout old;
	unsigned long flags;
	int layout, ret = 0;

	layout = sysfs_match_string(tg_layout_names, buf);
	if (layout < 0)
		return -EINVAL;

	mutex_lock(&tg->pad_lock);
	old = tg->layout;
	/* Release everything so no key stays down under its old code. */
	tg_release_all(tg);
	if (tg->input && (old == TG_LAYOUT_SWITCH) == (layout == TG_LAYOUT_SWITCH)) {
		spin_lock_irqsave(&tg->rx_lock, flags);
		WRITE_ONCE(tg->layout, layout);
		spin_unlock_irqrestore(&tg->rx_lock, flags);
	} else {
		ret = tg_pad_replace(tg, layout);
		if (ret && !tg->input && tg_pad_replace(tg, old))
			dev_err(tg->dev, "no gamepad until the layout is set again\n");
	}
	mutex_unlock(&tg->pad_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(layout);

static ssize_t disable_mask_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%05x\n", READ_ONCE(tg->disable_mask));
}

static ssize_t disable_mask_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct tg *tg = dev_get_drvdata(dev);
	u8 id = TGP_P_INPUT_MASK;
	u32 mask, old;
	s32 v;
	int ret;

	ret = kstrtou32(buf, 0, &mask);
	if (ret)
		return ret;
	if (mask & ~TGP_INPUT_MASK_ALL)
		return -EINVAL;
	ret = tg_lock_running(tg);
	if (ret < 0)
		return ret;
	old = tg->disable_mask;
	tg->disable_mask = mask;
	if (ret) {
		v = ~mask & TGP_INPUT_MASK_ALL;
		ret = tg_set_params(tg, &id, &v, 1);
		if (ret)
			tg->disable_mask = old;
	}
	mutex_unlock(&tg->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(disable_mask);

static ssize_t map_mask_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%05x\n", READ_ONCE(tg->map_mask));
}

/*
 * The inputs in the mask are hidden from the gamepad and reported on the
 * mapper device instead. The last report is sent again at once with the new
 * mask, so no input stays down on either device: newly hidden inputs read
 * released on the gamepad, inputs given back resume, and the mapper device
 * reads released and centred once the mask is 0.
 */
static ssize_t map_mask_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	static const struct tgp_input zero = { 0 };
	struct tg *tg = dev_get_drvdata(dev);
	unsigned long flags;
	ktime_t now;
	u32 mask;
	int ret;

	ret = kstrtou32(buf, 0, &mask);
	if (ret)
		return ret;
	if (mask & ~TGP_INPUT_MASK_ALL)
		return -EINVAL;

	spin_lock_irqsave(&tg->rx_lock, flags);
	if (mask != tg->map_mask) {
		now = ktime_get();
		tg_emit(tg, tg->input, &tg->last_in, mask, tg->layout, now);
		tg_emit(tg, tg->mapper, mask ? &tg->last_in : &zero, 0,
			TG_LAYOUT_XBOX, now);
		WRITE_ONCE(tg->map_mask, mask);
		/* As in tg_release_all: later reports aren't stamped before now. */
		tg->ts_valid = false;
		if (ktime_after(now, tg->last_ts))
			tg->last_ts = now;
	}
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	return count;
}
static DEVICE_ATTR_RW(map_mask);

/* The stick offsets of /dev/thor-gamepad-offset: left X, left Y, right X, right Y. */
static ssize_t stick_offset_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	unsigned long flags;
	s16 o[4];

	spin_lock_irqsave(&tg->rx_lock, flags);
	memcpy(o, tg->offset, sizeof(o));
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	return sysfs_emit(buf, "%d %d %d %d\n", o[0], o[1], o[2], o[3]);
}
static DEVICE_ATTR_RO(stick_offset);

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	struct tgp_health h;
	struct tg_stats s;
	unsigned long flags;
	bool hv;
	ssize_t n = 0;

	spin_lock_irqsave(&tg->rx_lock, flags);
	s = tg->stats;
	h = tg->health;
	hv = tg->health_valid;
	spin_unlock_irqrestore(&tg->rx_lock, flags);

	n += sysfs_emit_at(buf, n, "rx_bytes: %llu\nrx_frames: %u\n", s.rx_bytes,
			   s.rx_frames);
	n += sysfs_emit_at(buf, n, "rx_crc_errors: %u\nrx_junk: %u\n",
			   s.rx_crc_errors, s.rx_junk);
	n += sysfs_emit_at(buf, n, "event_seq_gaps: %u\ninput_frames: %u\n",
			   s.evt_seq_gaps, s.input_frames);
	n += sysfs_emit_at(buf, n, "health_frames: %u\ncmd_timeouts: %u\n",
			   s.health_frames, s.cmd_timeouts);
	n += sysfs_emit_at(buf, n, "recoveries: %u\nflashes: %u\n", s.recoveries,
			   s.flashes);
	if (!hv)
		return n;
	n += sysfs_emit_at(buf, n, "mcu_uptime_ms: %u\nmcu_tx_frames: %u\nmcu_rx_frames: %u\n",
			   le32_to_cpu(h.uptime_ms), le32_to_cpu(h.tx_frames),
			   le32_to_cpu(h.rx_frames));
	n += sysfs_emit_at(buf, n, "mcu_rx_crc_errors: %u\nmcu_rx_line_errors: %u\n",
			   le16_to_cpu(h.rx_crc_errors), le16_to_cpu(h.rx_line_errors));
	n += sysfs_emit_at(buf, n, "mcu_rx_dropped: %u\nmcu_tx_dropped: %u\n",
			   le16_to_cpu(h.rx_dropped), le16_to_cpu(h.tx_dropped));
	n += sysfs_emit_at(buf, n,
			   "i2c_errors: %u %u\nsensor_reinits: %u %u\nsensor_state: %u %u\n",
			   le16_to_cpu(h.i2c_errors[0]), le16_to_cpu(h.i2c_errors[1]),
			   le16_to_cpu(h.sensor_reinits[0]),
			   le16_to_cpu(h.sensor_reinits[1]),
			   h.sensor_state[0], h.sensor_state[1]);
	n += sysfs_emit_at(buf, n, "stick_rate: %u\nreport_rate: %u\nadc_rate: %u\n",
			   le16_to_cpu(h.stick_rate), le16_to_cpu(h.report_rate),
			   le16_to_cpu(h.adc_rate));
	n += sysfs_emit_at(buf, n, "stack_free: %u\nmcu_flags: 0x%02x\n",
			   le16_to_cpu(h.stack_free), h.flags);
	return n;
}
static DEVICE_ATTR_RO(stats);

static struct attribute *tg_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_firmware_version.attr,
	&dev_attr_firmware_info.attr,
	&dev_attr_calibration.attr,
	&dev_attr_raw.attr,
	&dev_attr_raw_range.attr,
	&dev_attr_trigger_mode.attr,
	&dev_attr_trigger_threshold.attr,
	&dev_attr_layout.attr,
	&dev_attr_disable_mask.attr,
	&dev_attr_map_mask.attr,
	&dev_attr_stick_offset.attr,
	&dev_attr_stats.attr,
	NULL,
};

static const struct attribute_group tg_group = {
	.attrs = tg_attrs,
};

/* config/<name>: one MCU tunable each. */
struct tg_param_attr {
	struct device_attribute attr;
	unsigned int idx;
};

static ssize_t tg_param_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct tg *tg = dev_get_drvdata(dev);
	unsigned int i = container_of(attr, struct tg_param_attr, attr)->idx;

	return sysfs_emit(buf, "%d\n", READ_ONCE(tg->tunables[i]));
}

static ssize_t tg_param_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct tg *tg = dev_get_drvdata(dev);
	unsigned int i = container_of(attr, struct tg_param_attr, attr)->idx;
	const struct tg_param *p = &tg_tunables[i];
	u8 id = p->id;
	s32 v, old;
	int ret;

	ret = kstrtos32(buf, 0, &v);
	if (ret)
		return ret;
	if (v < p->min || v > p->max)
		return -ERANGE;
	ret = tg_lock_running(tg);
	if (ret < 0)
		return ret;
	old = tg->tunables[i];
	WRITE_ONCE(tg->tunables[i], v);
	if (ret) {
		ret = tg_set_params(tg, &id, &v, 1);
		if (ret)
			WRITE_ONCE(tg->tunables[i], old);
	}
	mutex_unlock(&tg->lock);
	return ret ? ret : count;
}

/*
 * config/rumble_strength: the "rumble" module parameter, next to the MCU
 * tunables so the handheld HAL stores and restores it like them.
 */
static ssize_t rumble_strength_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", min(READ_ONCE(rumble), 100U));
}

static ssize_t rumble_strength_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	unsigned int v;
	int ret;

	ret = kstrtouint(buf, 0, &v);
	if (ret)
		return ret;
	if (v > 100)
		return -ERANGE;
	WRITE_ONCE(rumble, v);
	tg_rumble_refresh();
	return count;
}
static DEVICE_ATTR_RW(rumble_strength);

static struct tg_param_attr tg_param_attrs[TG_NUM_TUNABLES];
static struct attribute *tg_config_attrs[TG_NUM_TUNABLES + 2];

static const struct attribute_group tg_config_group = {
	.name = "config",
	.attrs = tg_config_attrs,
};

static const struct attribute_group *tg_groups[] = {
	&tg_group,
	&tg_config_group,
	NULL,
};

static void tg_init_param_attrs(void)
{
	unsigned int i;

	for (i = 0; i < TG_NUM_TUNABLES; i++) {
		struct tg_param_attr *a = &tg_param_attrs[i];

		sysfs_attr_init(&a->attr.attr);
		a->attr.attr.name = tg_tunables[i].name;
		a->attr.attr.mode = 0644;
		a->attr.show = tg_param_show;
		a->attr.store = tg_param_store;
		a->idx = i;
		tg_config_attrs[i] = &a->attr.attr;
	}
	tg_config_attrs[TG_NUM_TUNABLES] = &dev_attr_rumble_strength.attr;
}

/* ---- Stick offset (/dev/thor-gamepad-offset) -----------------------------------
 *
 * Gyro aiming: the handheld HAL turns the gyroscope into stick deflection and
 * writes it here, up to a few hundred times a second while it is active. The
 * offsets are added to the gamepad's sticks (clamped to their range) and the
 * last report is sent again at once, so a stick held still turns too. A stick
 * hidden by map_mask reads centred, offset or not; the mapper device never
 * gets offsets.
 *
 * Each write(2) is the whole state, exactly 8 bytes: four little-endian s16,
 * left X, left Y, right X, right Y, in the sticks' units (-32767..32767). A
 * write while the MCU is not running fails with EAGAIN and is dropped.
 *
 * One writer at a time (a second open fails with EBUSY). The offsets go back
 * to 0 when the writer closes the device or dies, and when the MCU powers off.
 */
#define TG_OFFSET_DEV		"thor-gamepad-offset"

static DEFINE_MUTEX(tg_offset_lock);	/* protects the two below */
static struct tg *tg_offset_tg;		/* NULL while there is no gamepad */
static struct file *tg_offset_writer;

static int tg_offset_set(struct tg *tg, const s16 *off)
{
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&tg->rx_lock, flags);
	if (!tg->offset_live) {
		ret = -EAGAIN;
	} else if (memcmp(tg->offset, off, sizeof(tg->offset))) {
		memcpy(tg->offset, off, sizeof(tg->offset));
		tg_resend_locked(tg);
	}
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	return ret;
}

static void tg_offset_clear(struct tg *tg)
{
	static const s16 zero[4];
	unsigned long flags;

	spin_lock_irqsave(&tg->rx_lock, flags);
	if (memcmp(tg->offset, zero, sizeof(zero))) {
		memset(tg->offset, 0, sizeof(tg->offset));
		tg_resend_locked(tg);
	}
	spin_unlock_irqrestore(&tg->rx_lock, flags);
}

static int tg_offset_open(struct inode *inode, struct file *file)
{
	int ret = 0;

	if (!(file->f_mode & FMODE_WRITE) || (file->f_mode & FMODE_READ))
		return -EINVAL;
	ret = nonseekable_open(inode, file);
	if (ret)
		return ret;
	mutex_lock(&tg_offset_lock);
	if (!tg_offset_tg)
		ret = -ENODEV;
	else if (tg_offset_writer)
		ret = -EBUSY;
	else
		tg_offset_writer = file;
	mutex_unlock(&tg_offset_lock);
	return ret;
}

static int tg_offset_release(struct inode *inode, struct file *file)
{
	mutex_lock(&tg_offset_lock);
	if (tg_offset_writer == file) {
		tg_offset_writer = NULL;
		if (tg_offset_tg)
			tg_offset_clear(tg_offset_tg);
	}
	mutex_unlock(&tg_offset_lock);
	return 0;
}

static ssize_t tg_offset_write(struct file *file, const char __user *buf,
			       size_t count, loff_t *ppos)
{
	__le16 raw[4];
	s16 off[4];
	unsigned int i;
	int ret;

	if (count != sizeof(raw))
		return -EINVAL;
	if (copy_from_user(raw, buf, sizeof(raw)))
		return -EFAULT;
	for (i = 0; i < ARRAY_SIZE(off); i++)
		off[i] = (s16)le16_to_cpu(raw[i]);

	mutex_lock(&tg_offset_lock);
	ret = tg_offset_tg ? tg_offset_set(tg_offset_tg, off) : -ENODEV;
	mutex_unlock(&tg_offset_lock);
	return ret ? ret : count;
}

static const struct file_operations tg_offset_fops = {
	.owner = THIS_MODULE,
	.open = tg_offset_open,
	.release = tg_offset_release,
	.write = tg_offset_write,
	.llseek = no_llseek,
};

static struct miscdevice tg_offset_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = TG_OFFSET_DEV,
	.fops = &tg_offset_fops,
};

static void tg_offset_unregister(void *data)
{
	mutex_lock(&tg_offset_lock);
	tg_offset_tg = NULL;
	mutex_unlock(&tg_offset_lock);
	misc_deregister(&tg_offset_misc);
}

static int tg_offset_register(struct tg *tg)
{
	int ret;

	ret = misc_register(&tg_offset_misc);
	if (ret)
		return ret;
	mutex_lock(&tg_offset_lock);
	tg_offset_tg = tg;
	mutex_unlock(&tg_offset_lock);
	return devm_add_action_or_reset(tg->dev, tg_offset_unregister, NULL);
}

/* ---- Rumble ------------------------------------------------------------------
 *
 * The Thor has no motor in the controls: its one actuator is the SoC's LRA,
 * driven by qcom-hv-haptics, which the vibrator HAL also uses. The gamepad
 * offers FF_RUMBLE (ff-memless times the effects) so Android's InputDevice
 * vibrators and evdev clients can rumble it. The combined magnitude (see
 * tg_rumble_play) is played on the LRA as a constant effect through its own
 * force-feedback interface, and kept playing as described below. There is one
 * LRA and one gamepad, so the state is module-wide.
 */
/*
 * The LRA is shared with the vibrator HAL, whose every effect, stop or gain
 * change takes the single play state over and stops or rescales a rumble.
 * While a rumble is wanted it is therefore uploaded and played again every
 * TG_RUMBLE_REFRESH_MS (loading a constant effect only rewrites its registers
 * and doesn't interrupt it). The LRA also stops a constant effect by itself
 * after its replay length, a timer that only an erase restarts, so a long
 * rumble is erased and started afresh every TG_RUMBLE_RESTART_MS.
 */
#define TG_RUMBLE_MAX_MS	60000
#define TG_RUMBLE_RESTART_MS	50000
#define TG_RUMBLE_REFRESH_MS	250

/* Owner token of our effect slot on the LRA (compared, never dereferenced). */
static u8 tg_rumble_token;
#define TG_RUMBLE_OWNER		((struct file *)&tg_rumble_token)

static void tg_rumble_work(struct work_struct *work);

static struct {
	struct mutex lock;		/* the fields below but want */
	struct input_handle *lra;	/* qcom-hv-haptics, while it exists */
	int effect;			/* our effect slot on it, or -1 */
	unsigned long started;		/* jiffies of the upload after an erase */
	bool suspended;			/* no rumble until resume */
	u16 want;			/* magnitude asked for, 0..0xffff */
	struct delayed_work work;
} tg_rumble = {
	.lock = __MUTEX_INITIALIZER(tg_rumble.lock),
	.effect = -1,
	.work = __DELAYED_WORK_INITIALIZER(tg_rumble.work, tg_rumble_work, 0),
};

static void tg_rumble_stop_locked(void)
{
	if (tg_rumble.lra && tg_rumble.effect >= 0)
		input_ff_erase(tg_rumble.lra->dev, tg_rumble.effect, TG_RUMBLE_OWNER);
	tg_rumble.effect = -1;
}

static void tg_rumble_work(struct work_struct *work)
{
	struct ff_effect effect = {
		.type = FF_CONSTANT,
		.replay.length = TG_RUMBLE_MAX_MS,
	};
	u32 strength;
	u16 level;
	int ret;

	mutex_lock(&tg_rumble.lock);
	/* Read under the lock so a stop that took it first is seen. */
	strength = min(READ_ONCE(rumble), 100U);
	/* FF_CONSTANT levels are 0..0x7fff. */
	level = (u32)READ_ONCE(tg_rumble.want) * strength / 100 / 2;
	if (!tg_rumble.lra || tg_rumble.suspended)
		goto out;
	if (!level) {
		tg_rumble_stop_locked();
		goto out;
	}
	if (tg_rumble.effect >= 0 &&
	    time_after(jiffies, tg_rumble.started + msecs_to_jiffies(TG_RUMBLE_RESTART_MS)))
		tg_rumble_stop_locked();
	effect.id = tg_rumble.effect;
	effect.u.constant.level = level;
	ret = input_ff_upload(tg_rumble.lra->dev, &effect, TG_RUMBLE_OWNER);
	if (ret) {
		/* E.g. -EBUSY while the LRA calibrates: the refresh retries. */
		pr_warn_ratelimited("thor-gamepad: rumble upload failed: %d\n", ret);
	} else {
		if (tg_rumble.effect < 0)
			tg_rumble.started = jiffies;
		tg_rumble.effect = effect.id;
		input_inject_event(tg_rumble.lra, EV_FF, effect.id, 1);
	}
	/* Doesn't delay an immediate run that a new request queued meanwhile. */
	queue_delayed_work(system_wq, &tg_rumble.work, msecs_to_jiffies(TG_RUMBLE_REFRESH_MS));
out:
	mutex_unlock(&tg_rumble.lock);
}

/* Plays the current request now. */
static void tg_rumble_refresh(void)
{
	mod_delayed_work(system_wq, &tg_rumble.work, 0);
}

/*
 * ff-memless, atomic context. On a controller the weak motor is the light,
 * high-frequency one: it counts for half here, so weak-only rumble feels
 * lighter on the single LRA.
 */
static int tg_rumble_play(struct input_dev *input, void *data, struct ff_effect *effect)
{
	WRITE_ONCE(tg_rumble.want, max(effect->u.rumble.strong_magnitude,
				       (u16)(effect->u.rumble.weak_magnitude / 2)));
	tg_rumble_refresh();
	return 0;
}

/* Stops the rumble; with @suspend, keeps it stopped until tg_rumble_resume(). */
static void tg_rumble_stop(bool suspend)
{
	mutex_lock(&tg_rumble.lock);
	tg_rumble.suspended = suspend;
	WRITE_ONCE(tg_rumble.want, 0);
	tg_rumble_stop_locked();
	mutex_unlock(&tg_rumble.lock);
	cancel_delayed_work_sync(&tg_rumble.work);
}

static void tg_rumble_resume(void)
{
	mutex_lock(&tg_rumble.lock);
	tg_rumble.suspended = false;
	mutex_unlock(&tg_rumble.lock);
}

/*
 * Rumble stops before any device suspends: the LRA may suspend before the
 * gamepad, and the refresh must not start it again in between.
 */
static int tg_rumble_pm_notify(struct notifier_block *nb, unsigned long action,
			       void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		tg_rumble_stop(true);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		tg_rumble_resume();
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block tg_rumble_pm_nb = {
	.notifier_call = tg_rumble_pm_notify,
};

static int tg_lra_connect(struct input_handler *handler, struct input_dev *dev,
			  const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	if (strcmp(dev->name, "qcom-hv-haptics"))
		return -ENODEV;
	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "thor-gamepad-rumble";
	ret = input_register_handle(handle);
	if (ret) {
		kfree(handle);
		return ret;
	}
	mutex_lock(&tg_rumble.lock);
	if (tg_rumble.lra) {
		mutex_unlock(&tg_rumble.lock);
		input_unregister_handle(handle);
		kfree(handle);
		return -EBUSY;
	}
	tg_rumble.lra = handle;
	mutex_unlock(&tg_rumble.lock);
	tg_rumble_refresh();
	return 0;
}

static void tg_lra_disconnect(struct input_handle *handle)
{
	mutex_lock(&tg_rumble.lock);
	if (tg_rumble.lra == handle) {
		tg_rumble_stop_locked();
		tg_rumble.lra = NULL;
	}
	mutex_unlock(&tg_rumble.lock);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id tg_lra_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_FFBIT,
		.evbit = { [BIT_WORD(EV_FF)] = BIT_MASK(EV_FF) },
		.ffbit = { [BIT_WORD(FF_CONSTANT)] = BIT_MASK(FF_CONSTANT) },
	},
	{ }
};

static struct input_handler tg_lra_handler = {
	.name = "thor-gamepad-rumble",
	.connect = tg_lra_connect,
	.disconnect = tg_lra_disconnect,
	.id_table = tg_lra_ids,
};

static const unsigned int tg_keys[] = {
	BTN_SOUTH, BTN_EAST, BTN_NORTH, BTN_WEST, BTN_TL, BTN_TR,
	BTN_TL2, BTN_TR2, BTN_SELECT, BTN_START, BTN_THUMBL, BTN_THUMBR,
	KEY_HOME, KEY_BACK,
};

/*
 * The events of the gamepad and of the mapper device. With the switch layout
 * they are those of a Switch Pro Controller: triggers that are only buttons,
 * and BTN_MODE. SDL looks at both to find the mapping of that controller, and
 * SDL 3.4 has no other for its ID. Home stays KEY_HOME, so BTN_MODE is never
 * pressed.
 */
static void tg_input_caps(struct input_dev *input, enum tg_layout layout)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tg_keys); i++)
		input_set_capability(input, EV_KEY, tg_keys[i]);
	input_set_abs_params(input, ABS_HAT0X, -1, 1, 0, 0);
	input_set_abs_params(input, ABS_HAT0Y, -1, 1, 0, 0);
	/* Calibrated, deadzoned and filtered on the MCU: no fuzz, no flat. */
	input_set_abs_params(input, ABS_X, -32767, 32767, 0, 0);
	input_set_abs_params(input, ABS_Y, -32767, 32767, 0, 0);
	input_set_abs_params(input, ABS_RX, -32767, 32767, 0, 0);
	input_set_abs_params(input, ABS_RY, -32767, 32767, 0, 0);
	if (layout == TG_LAYOUT_SWITCH) {
		input_set_capability(input, EV_KEY, BTN_MODE);
		return;
	}
	input_set_abs_params(input, ABS_Z, 0, 32767, 0, 0);
	input_set_abs_params(input, ABS_RZ, 0, 32767, 0, 0);
}

/*
 * The touch mapper's source: the inputs in map_mask, read by the handheld
 * HAL, which turns them into touches. Android ignores this device
 * (excluded-input-devices.xml). It always uses the xbox codes.
 */
static int tg_mapper_init(struct tg *tg)
{
	struct input_dev *input;

	input = devm_input_allocate_device(tg->dev);
	if (!input)
		return -ENOMEM;
	input->name = "thor-gamepad-mapper";
	input->phys = "thor-gamepad/input1";
	input->id.bustype = BUS_VIRTUAL;
	tg_input_caps(input, TG_LAYOUT_XBOX);
	tg->mapper = input;
	return input_register_device(input);
}

/*
 * A gamepad for the layout, not registered. Not devm: a managed input device
 * stays allocated until the driver unbinds, even once unregistered.
 */
static struct input_dev *tg_pad_create(struct tg *tg, enum tg_layout layout)
{
	struct input_dev *input;
	int ret;

	input = input_allocate_device();
	if (!input)
		return ERR_PTR(-ENOMEM);
	/*
	 * The stock driver's identity, or a Switch Pro Controller's (see
	 * tg_input_caps). hid-nintendo only takes HID devices. Android applies
	 * hardware/ayn's key layout and idc of that vendor, product and
	 * version, and the uniq keeps the input descriptor (one per vendor and
	 * product), which userspace uses to tie the controller to a screen.
	 * Without it the descriptor would also clash with any USB Xbox 360 pad.
	 */
	if (layout == TG_LAYOUT_SWITCH) {
		input->name = "Nintendo Switch Pro Controller";
		input->id.vendor = 0x057e;
		input->id.product = 0x2009;
	} else {
		input->name = "Xbox Wireless Controller";
		input->id.vendor = 0x045e;
		input->id.product = 0x028e;
	}
	input->phys = "thor-gamepad/input0";
	input->uniq = "moorechip";
	input->id.bustype = BUS_VIRTUAL;
	input->id.version = 0x1234;
	input->dev.parent = tg->dev;

	tg_input_caps(input, layout);
	input_set_capability(input, EV_FF, FF_RUMBLE);
	ret = input_ff_create_memless(input, NULL, tg_rumble_play);
	if (ret) {
		input_free_device(input);
		return ERR_PTR(ret);
	}
	return input;
}

/*
 * Under pad_lock (or in probe): unplugs the gamepad, if there is one, and plugs
 * in the one of the layout. Userspace reads the identity only when a device
 * appears. The old one goes first, so that Android gives the new one its
 * controller number. On an error there may be no gamepad (tg->input is NULL).
 */
static int tg_pad_replace(struct tg *tg, enum tg_layout layout)
{
	struct input_dev *pad, *old;
	unsigned long flags;
	int ret;

	pad = tg_pad_create(tg, layout);
	if (IS_ERR(pad))
		return PTR_ERR(pad);

	spin_lock_irqsave(&tg->rx_lock, flags);
	old = tg->input;
	tg->input = NULL;
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	if (old) {
		input_unregister_device(old);
		/* A rumble must not outlast the gamepad it was sent to. */
		WRITE_ONCE(tg_rumble.want, 0);
		tg_rumble_refresh();
	}

	ret = input_register_device(pad);
	if (ret) {
		input_free_device(pad);
		return ret;
	}
	spin_lock_irqsave(&tg->rx_lock, flags);
	WRITE_ONCE(tg->layout, layout);
	tg->input = pad;
	/* What came in between. */
	tg_resend_locked(tg);
	spin_unlock_irqrestore(&tg->rx_lock, flags);
	return 0;
}

static void tg_pad_destroy(void *data)
{
	struct tg *tg = data;

	if (tg->input)
		input_unregister_device(tg->input);
}

static int tg_input_init(struct tg *tg)
{
	int ret;

	ret = tg_pad_replace(tg, tg->layout);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(tg->dev, tg_pad_destroy, tg);
	if (ret)
		return ret;
	return tg_mapper_init(tg);
}

static void tg_destroy_cdev(void *data)
{
	device_unregister(data);
}

static void tg_destroy_wq(void *data)
{
	destroy_workqueue(data);
}

static int tg_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	const char *layout;
	struct tg *tg;
	unsigned int i;
	int ret;

	tg = devm_kzalloc(dev, sizeof(*tg), GFP_KERNEL);
	if (!tg)
		return -ENOMEM;
	tg->serdev = serdev;
	tg->dev = dev;
	mutex_init(&tg->lock);
	mutex_init(&tg->pad_lock);
	spin_lock_init(&tg->rx_lock);
	spin_lock_init(&tg->power_lock);
	init_completion(&tg->pend.done);
	init_completion(&tg->lpend.done);
	init_completion(&tg->fw_done);
	INIT_WORK(&tg->power_work, tg_power_work);
	INIT_DELAYED_WORK(&tg->live_work, tg_live_work);
	serdev_device_set_drvdata(serdev, tg);
	serdev_device_set_client_ops(serdev, &tg_serdev_ops);

	for (i = 0; i < TG_NUM_TUNABLES; i++)
		tg->tunables[i] = tg_tunables[i].def;
	tg_set_cal_defaults(tg);
	tg->trigger_mode = TG_TRIGGER_BOTH;
	tg->layout = TG_LAYOUT_XBOX;
	if (!of_property_read_string(dev->of_node, "ayn,layout", &layout)) {
		ret = match_string(tg_layout_names, ARRAY_SIZE(tg_layout_names), layout);
		if (ret >= 0)
			tg->layout = ret;
	}

	tg->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(tg->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(tg->reset_gpio), "reset gpio\n");
	tg->boot_gpio = devm_gpiod_get_optional(dev, "boot", GPIOD_OUT_LOW);
	if (IS_ERR(tg->boot_gpio))
		return dev_err_probe(dev, PTR_ERR(tg->boot_gpio), "boot gpio\n");
	tg->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(tg->vdd))
		return dev_err_probe(dev, PTR_ERR(tg->vdd), "vdd supply\n");
	tg->levelshifter = devm_regulator_get(dev, "levelshifter");
	if (IS_ERR(tg->levelshifter))
		return dev_err_probe(dev, PTR_ERR(tg->levelshifter),
				     "levelshifter supply\n");

	ret = tg_find_panels(tg);
	if (ret)
		return ret;

	ret = tg_input_init(tg);
	if (ret)
		return ret;

	tg->wq = alloc_ordered_workqueue("thor-gamepad", 0);
	if (!tg->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, tg_destroy_wq, tg->wq);
	if (ret)
		return ret;

	/*
	 * No parent: the node lives at the fixed path
	 * /sys/devices/virtual/thor-gamepad/gamepad, which SELinux labels by
	 * genfscon.
	 */
	tg->cdev = device_create_with_groups(tg_class, NULL, MKDEV(0, 0), tg,
					     tg_groups, "gamepad");
	if (IS_ERR(tg->cdev))
		return PTR_ERR(tg->cdev);
	ret = devm_add_action_or_reset(dev, tg_destroy_cdev, tg->cdev);
	if (ret)
		return ret;

	ret = tg_offset_register(tg);
	if (ret)
		return ret;

	ret = tg_register_panels(tg);
	if (ret) {
		tg_unregister_panels(tg);
		return ret;
	}

	tg->fw_wait = true;
	ret = request_firmware_nowait(THIS_MODULE, FW_ACTION_UEVENT, TG_FW_NAME,
				      dev, GFP_KERNEL, tg, tg_fw_loaded);
	if (ret) {
		dev_err(dev, "cannot request %s: %d\n", TG_FW_NAME, ret);
		tg->fw_wait = false;
		complete(&tg->fw_done);
	}

	queue_work(tg->wq, &tg->power_work);
	return 0;
}

static void tg_remove(struct serdev_device *serdev)
{
	struct tg *tg = serdev_device_get_drvdata(serdev);
	unsigned long flags;

	/* The firmware callback uses tg and queues power_work. */
	wait_for_completion(&tg->fw_done);
	tg_unregister_panels(tg);
	spin_lock_irqsave(&tg->power_lock, flags);
	tg->stopping = true;
	spin_unlock_irqrestore(&tg->power_lock, flags);
	cancel_work_sync(&tg->power_work);
	cancel_delayed_work_sync(&tg->live_work);

	mutex_lock(&tg->lock);
	tg_power_off_locked(tg);
	mutex_unlock(&tg->lock);
	tg_rumble_stop(false);
	release_firmware(tg->fw);
}

/*
 * Reboot and power off: leave the MCU unpowered and in reset, so whatever
 * boots next (stock Android included) finds it starting from scratch at
 * 115200 baud rather than streaming at our faster link rate.
 */
static void tg_shutdown(struct device *dev)
{
	struct tg *tg = dev_get_drvdata(dev);
	unsigned long flags;

	if (!tg)
		return;
	spin_lock_irqsave(&tg->power_lock, flags);
	tg->stopping = true;
	spin_unlock_irqrestore(&tg->power_lock, flags);
	cancel_work_sync(&tg->power_work);
	cancel_delayed_work_sync(&tg->live_work);

	mutex_lock(&tg->lock);
	tg_power_off_locked(tg);
	mutex_unlock(&tg->lock);
	tg_rumble_stop(false);
}

static const struct of_device_id tg_of_match[] = {
	{ .compatible = "ayn,thor-gamepad" },
	{ }
};
MODULE_DEVICE_TABLE(of, tg_of_match);

static struct serdev_device_driver tg_driver = {
	.probe = tg_probe,
	.remove = tg_remove,
	.driver = {
		.name = "thor-gamepad",
		.of_match_table = tg_of_match,
		.pm = &tg_pm_ops,
		.shutdown = tg_shutdown,
	},
};

static int __init tg_init(void)
{
	int ret;

	tg_init_param_attrs();
	tg_class = class_create(THIS_MODULE, "thor-gamepad");
	if (IS_ERR(tg_class))
		return PTR_ERR(tg_class);
	ret = input_register_handler(&tg_lra_handler);
	if (ret)
		goto err_class;
	ret = register_pm_notifier(&tg_rumble_pm_nb);
	if (ret)
		goto err_handler;
	ret = serdev_device_driver_register(&tg_driver);
	if (ret)
		goto err_pm;
	return 0;

err_pm:
	unregister_pm_notifier(&tg_rumble_pm_nb);
err_handler:
	input_unregister_handler(&tg_lra_handler);
err_class:
	class_destroy(tg_class);
	return ret;
}
module_init(tg_init);

static void __exit tg_exit(void)
{
	serdev_device_driver_unregister(&tg_driver);
	unregister_pm_notifier(&tg_rumble_pm_nb);
	input_unregister_handler(&tg_lra_handler);
	cancel_delayed_work_sync(&tg_rumble.work);
	class_destroy(tg_class);
}
module_exit(tg_exit);

MODULE_FIRMWARE(TG_FW_NAME);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("AYN Thor gamepad MCU (ThorOS firmware)");
