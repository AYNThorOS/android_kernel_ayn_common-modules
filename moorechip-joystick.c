#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/regulator/consumer.h>
#include <linux/of_gpio.h>
#include <uapi/linux/sched/types.h>
#include <linux/firmware.h>
#include <linux/version.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/soc/qcom/panel_event_notifier.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <drm/drm_panel.h>
#include <asm/unaligned.h>

#define USB_VENDOR_ID_MICROSOFT 0x045e
#define USB_DEVICE_ID_MICROSOFT_XBOX_360_PAD 0x028e

#define MOORECHIP_MAX_STICK_MAG		32767
#define MOORECHIP_MAX_TRIGGER_MAG	255
#define MOORECHIP_STICK_FUZZ		250
#define MOORECHIP_STICK_FLAT		500

#define MOORECHIP_MAGIC 0x3D5AD3A5

/*
 * Largest payload of any frame in the protocol: a firmware upgrade chunk
 * (host to MCU). MCU to host frames are much smaller (status: 14 bytes,
 * version string: at most sizeof(firmware_version)).
 */
#define MOORECHIP_MAX_DATALEN	256
#define MOORECHIP_MAX_FRAME_LEN	(sizeof(struct moorechip_header) + \
				 MOORECHIP_MAX_DATALEN + 1)
#define MOORECHIP_RX_BUF_LEN	512

/*
 * SET_PARAMETER values, sent at every power on.
 *
 * The MCU only reports a new stick or trigger value once it has moved more
 * than debounce raw counts from the last one it reported (the sticks span
 * about +-1100 counts). 0 freezes every axis, so it is not allowed.
 *
 * After each status frame the MCU waits frame_rate ms before reading the
 * sensors for the next one; reading them and sending the frame takes about
 * 4.5 ms more, so 0 gives about 220 frames per second (measured on the Thor:
 * 7 ms gave 91, 4 ms 125). The SoC load was the same at every rate. -1 sends
 * a frame every 10 ms, below -1 sends none.
 */
static unsigned int debounce = 4;
module_param(debounce, uint, 0644);
MODULE_PARM_DESC(debounce,
		 "Raw counts an axis must move before the MCU reports it (1-1000, applied at the next power on)");

static int frame_rate;
module_param(frame_rate, int, 0644);
MODULE_PARM_DESC(frame_rate,
		 "MCU delay in ms after each status frame (-1 for every 10 ms, applied at the next power on)");

enum moorechip_type {
	MOORECHIP_TYPE_CMD = 1,
	MOORECHIP_TYPE_STATUS,
	MOORECHIP_TYPE_UPGRADE_DATA,
};

enum moorechip_cmd {
	MOORECHIP_CMD_NOP = 1, // returns 1
	MOORECHIP_CMD_GET_VERSION,

	// 3 and 4 are not supported in the firmware
	MOORECHIP_CMD_SET_PARAMETER = 5,
	MOORECHIP_CMD_GET_APP_SIZE,
	MOORECHIP_CMD_SET_PROCESSING_STATE,
	MOORECHIP_CMD_TEST_DATA,
	MOORECHIP_CMD_SET_TRANSMIT_STATE,

	/*
	 * Not handled by the Thor's V02.09.001.01 application, which ignores
	 * it (and has no 0xA0-0xAF calibration commands either); only sent
	 * when userspace asks for it, for units whose factory data needs it.
	 */
	MOORECHIP_CMD_SET_LEFT_STICK_AXIS_SWAP = 0xB0,

	MOORECHIP_CMD_UPGRADE_START = 0xE9,
	MOORECHIP_CMD_UPGRADE_STATE_REPORT,
	MOORECHIP_CMD_UPGRADE_SET_PARAMETER,
	MOORECHIP_CMD_UPGRADE_SUCCESS,
	MOORECHIP_CMD_UPGRADE_SAVE_LAST_FRAME,
	MOORECHIP_CMD_UPGRADE_SET_APP_FLAG
};

struct moorechip_header {
	u32 magic;
	u8 seq;
	u8 type;
	u16 datalen;
} __packed;

struct moorechip_command {
	u8 cmd;
} __packed;

struct moorechip_parameter {
	u8 cmd;
	u8 data1;
	u32 debounce;
	u32 frame_rate;
} __packed;

struct moorechip_enable {
	u8 cmd;
	u8 enable;
} __packed;

struct moorechip_upgrade_parameter {
	u8 cmd;
	u32 size;
	u32 crc;
} __packed;

enum moorechip_keys {
	MOORECHIP_BTN_UP = (1 << 0),
	MOORECHIP_BTN_DOWN = (1 << 1),
	MOORECHIP_BTN_LEFT = (1 << 2),
	MOORECHIP_BTN_RIGHT = (1 << 3),
	MOORECHIP_BTN_X = (1 << 4),
	MOORECHIP_BTN_Y = (1 << 5),
	MOORECHIP_BTN_A = (1 << 6),
	MOORECHIP_BTN_B = (1 << 7),
	MOORECHIP_BTN_TL = (1 << 8),
	MOORECHIP_BTN_TR = (1 << 9),
	MOORECHIP_BTN_SELECT = (1 << 10),
	MOORECHIP_BTN_START = (1 << 11),
	MOORECHIP_BTN_THUMBL = (1 << 12),
	MOORECHIP_BTN_THUMBR = (1 << 13),
	MOORECHIP_BTN_HOME = (1 << 14),
	MOORECHIP_BTN_BACK = (1 << 15)
};

#define MOORECHIP_DPAD_MASK	(MOORECHIP_BTN_UP | MOORECHIP_BTN_DOWN | \
				 MOORECHIP_BTN_LEFT | MOORECHIP_BTN_RIGHT)

/* Bits in moorechip_driver.fw_pending: MCU replies handled in fw_work. */
#define MOORECHIP_FW_PENDING_VERSION	0
#define MOORECHIP_FW_PENDING_RESET	1

enum moorechip_ignore_extra {
	MOORECHIP_IGNORE_LEFT_TRIGGER = (1 << 16),
	MOORECHIP_IGNORE_RIGHT_TRIGGER = (1 << 17),
	MOORECHIP_IGNORE_LEFT_STICK = (1 << 18),
	MOORECHIP_IGNORE_RIGHT_STICK = (1 << 19),
};

enum moorechip_trigger_mode {
	MOORECHIP_TRIGGER_MODE_DIGITAL = (1 << 0),
	MOORECHIP_TRIGGER_MODE_ANALOG = (1 << 1),
	MOORECHIP_TRIGGER_MODE_BOTH = MOORECHIP_TRIGGER_MODE_DIGITAL | MOORECHIP_TRIGGER_MODE_ANALOG
};

struct moorechip_key_data {
	u16 keys;
	u16 left_trigger;
	u16 right_trigger;
	s16 left_joystick_x;
	s16 left_joystick_y;
	s16 right_joystick_x;
	s16 right_joystick_y;
} __packed;

struct moorechip_abs_calib {
	int min;
	int max;
	int center;
	int deadzone;
};

struct moorechip_stick_calib {
	struct moorechip_abs_calib x;
	struct moorechip_abs_calib y;
};

struct moorechip_trigger_calib {
	int min;
	int max;
};

struct moorechip_driver {
	struct serdev_device *serdev;
	struct input_dev *input;
	struct regulator *vdd_reg;
	struct regulator *levelshifter_reg;
	int boot_gpio;
	int reset_gpio;
	bool layout_xbox;
	enum moorechip_trigger_mode trigger_mode;
	int digital_trigger_threshold;
	u8 seq;
	struct moorechip_key_data last_keys;
	/*
	 * The bootloader acknowledged SET_APP_FLAG and we sent a NOP: the
	 * reply to it means the new application runs. Only accessed from
	 * receive_buf, or while the port is closed.
	 */
	bool awaiting_app_nop;
	/*
	 * False until the first status frame after power on: that frame is
	 * then reported in full instead of only its changes. Only accessed
	 * from receive_buf, or while the port is closed.
	 */
	bool last_keys_valid;
	struct moorechip_stick_calib calib_stick_left;
	struct moorechip_stick_calib calib_stick_right;
	struct moorechip_trigger_calib calib_trigger_left;
	struct moorechip_trigger_calib calib_trigger_right;
	struct class *class;
	u32 ignore_mask;
	char firmware_version[58];
	const struct firmware *fw;
	u32 fw_sent;
	struct gpio_desc *m0_key;
	int m0_irq;
	u32 m0_code;
	struct gpio_desc *m1_key;
	int m1_irq;
	u32 m1_code;
	struct mutex lock;
	spinlock_t power_state_lock;
	void *notifier_cookie;
	void *notifier_cookie_sec;
	bool active;
	bool panel_on[2];
	bool panel_event_seen[2];
	bool system_suspended;
	bool stopping;
	bool fw_recheck;
	bool left_stick_axis_swap;
	/* Whether we hold an enable on vdd_reg; protected by lock. */
	bool vdd_on;
	/* Incremented on every power on; protected by lock. */
	unsigned int power_gen;
	/*
	 * Ordered: power_work and fw_work never run concurrently, and run in
	 * the order they were queued.
	 */
	struct workqueue_struct *wq;
	struct work_struct power_work;
	struct work_struct fw_work;
	unsigned long fw_pending;
	/* Only accessed from receive_buf, or while the port is closed. */
	u8 rx_buf[MOORECHIP_RX_BUF_LEN];
	size_t rx_len;
};

static int moorechip_send_cmd(struct moorechip_driver *moorechip, u8 type, const void *data, u16 datalen)
{
	struct device *dev = &moorechip->serdev->dev;
	int packetlen = sizeof(struct moorechip_header) + datalen + 1;
	struct moorechip_header *hdr;
	u8 *buf;
	u8 checksum = 0;
	int rc, i;

	if (!READ_ONCE(moorechip->active))
		return -EHOSTDOWN;

	buf = kzalloc(packetlen, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	hdr = (struct moorechip_header *)buf;

	hdr->magic = MOORECHIP_MAGIC;
	hdr->seq = ++moorechip->seq;
	hdr->type = type;
	hdr->datalen = datalen;

	memcpy(&buf[sizeof(struct moorechip_header)], data, datalen);

	for (i = 4; i < packetlen - 1; i++)
		checksum ^= buf[i];

	buf[packetlen - 1] = checksum;

	rc = serdev_device_write_buf(moorechip->serdev, buf, packetlen);
	if (rc < 0) {
		dev_err(dev, "Failed to send serial data; rc=%d\n", rc);
	} else if (rc != packetlen) {
		dev_err(dev, "Short serial write: %d of %d bytes\n", rc,
			packetlen);
		rc = -EIO;
	} else {
		rc = 0;
	}

	kfree(buf);

	return rc;
}

static int moorechip_nop(struct moorechip_driver *moorechip)
{
	struct moorechip_command cmd = {
		.cmd = MOORECHIP_CMD_NOP
	};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &cmd, sizeof(cmd));
}

static int moorechip_get_firmware_version(struct moorechip_driver *moorechip)
{
	struct moorechip_command cmd = {
		.cmd = MOORECHIP_CMD_GET_VERSION
	};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &cmd, sizeof(cmd));
}

static int moorechip_set_parameter(struct moorechip_driver *moorechip)
{
	u32 debounce_val = clamp_t(unsigned int, READ_ONCE(debounce), 1, 1000);
	s32 frame_rate_val = max(READ_ONCE(frame_rate), -1);

	struct moorechip_parameter param = {
		.cmd = MOORECHIP_CMD_SET_PARAMETER,
		.data1 = 1, // must be 1, hardcoded in the firmware
		.debounce = __cpu_to_be32(debounce_val),
		.frame_rate = __cpu_to_be32((u32)frame_rate_val)
	};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &param, sizeof(param));
}

static int moorechip_set_input_processing_enabled(struct moorechip_driver *moorechip, bool enable)
{
	struct moorechip_enable en = {
		.cmd = MOORECHIP_CMD_SET_PROCESSING_STATE,
		.enable = enable ? 1 : 2
	};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &en, sizeof(en));
}

static int moorechip_set_input_transmit_enabled(struct moorechip_driver *moorechip, bool enable)
{
	struct moorechip_enable en = {
		.cmd = MOORECHIP_CMD_SET_TRANSMIT_STATE,
		.enable = enable ? 2 : 1
	};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &en, sizeof(en));
}

static int moorechip_set_left_stick_axis_swap(struct moorechip_driver *moorechip, bool enable)
{
	struct moorechip_enable en = {
		.cmd = MOORECHIP_CMD_SET_LEFT_STICK_AXIS_SWAP,
		.enable = enable ? 3 : 0
	};

	moorechip->left_stick_axis_swap = enable;

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &en, sizeof(en));
}

static int moorechip_upgrade_start(struct moorechip_driver *moorechip)
{
	struct moorechip_command cmd = {
		.cmd = MOORECHIP_CMD_UPGRADE_START
	};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &cmd, sizeof(cmd));
}

static int moorechip_upgrade_set_parameter(struct moorechip_driver *moorechip, u32 size)
{
	struct moorechip_upgrade_parameter param = {
		.cmd = MOORECHIP_CMD_UPGRADE_SET_PARAMETER,
		.size = __cpu_to_be32(size),
		.crc = __cpu_to_be32(0)};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &param, sizeof(param));
}

static int moorechip_upgrade_send_chunk(struct moorechip_driver *moorechip, const u8 *data, u32 len)
{
	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_UPGRADE_DATA, data, len);
}

static int moorechip_upgrade_save_last_frame(struct moorechip_driver *moorechip)
{
	struct moorechip_command cmd = {
		.cmd = MOORECHIP_CMD_UPGRADE_SAVE_LAST_FRAME
	};

	return moorechip_send_cmd(moorechip, MOORECHIP_TYPE_CMD, &cmd, sizeof(cmd));
}

static int moorechip_upgrade_done(struct moorechip_driver *moorechip)
{
	int ret;

	ret = moorechip_set_input_transmit_enabled(moorechip, true);
	if (ret)
		return ret;
	msleep(100);

	ret = moorechip_set_parameter(moorechip);
	if (ret)
		return ret;
	msleep(100);

	ret = moorechip_set_input_processing_enabled(moorechip, true);
	if (!ret)
		WRITE_ONCE(moorechip->fw_recheck, false);

	return ret;
}

/*
 * Raw values within @deadzone of @center map to exactly 0. Outside it the
 * remaining span up to @min / @max is rescaled to the full output range, so
 * the output starts at 0 at the deadzone edge (no jump) and reaches full
 * scale at @min / @max.
 *
 * The calibration can be rewritten through sysfs while frames are processed,
 * so read each field once and validate the local copies before dividing.
 */
static s32 moorechip_map_stick_val(const struct moorechip_abs_calib *cal,
				   s32 val)
{
	s32 center = READ_ONCE(cal->center);
	s32 min = READ_ONCE(cal->min);
	s32 max = READ_ONCE(cal->max);
	s32 dz = READ_ONCE(cal->deadzone);
	s32 new_val;

	if (dz < 0 || min >= center || max <= center)
		return 0;

	if (center - min <= dz || max - center <= dz)
		return 0;

	if (abs(val - center) <= dz)
		return 0;

	if (val > center) {
		new_val = (val - center - dz) * -MOORECHIP_MAX_STICK_MAG;
		new_val /= (max - center - dz);
	} else {
		new_val = (center - val - dz) * MOORECHIP_MAX_STICK_MAG;
		new_val /= (center - min - dz);
	}
	new_val = clamp(new_val, (s32)-MOORECHIP_MAX_STICK_MAG, (s32)MOORECHIP_MAX_STICK_MAG);
	return new_val;
}

/*
 * @max is the raw value at rest (output 0) and @min the raw value when fully
 * pressed (output MOORECHIP_MAX_TRIGGER_MAG). With min < max the raw value
 * falls when the trigger is pressed; min > max describes a trigger whose raw
 * value rises when pressed. Raw values beyond either end are clamped.
 */
static s32 moorechip_map_trigger_val(const struct moorechip_trigger_calib *cal,
				     s32 val)
{
	s32 pressed = READ_ONCE(cal->min);
	s32 rest = READ_ONCE(cal->max);

	if (pressed == rest)
		return 0;

	if (pressed < rest)
		val = clamp(val, pressed, rest);
	else
		val = clamp(val, rest, pressed);

	return (rest - val) * MOORECHIP_MAX_TRIGGER_MAG / (rest - pressed);
}

static void moorechip_queue_fw_work(struct moorechip_driver *moorechip,
				    int bit)
{
	set_bit(bit, &moorechip->fw_pending);
	queue_work(moorechip->wq, &moorechip->fw_work);
}

/*
 * The MCU acknowledged the end of a firmware upgrade: reset it into the new
 * application and start reporting again.
 */
static void moorechip_upgrade_reset_locked(struct moorechip_driver *moorechip)
{
	struct device *dev = &moorechip->serdev->dev;
	int rc;

	if (moorechip->reset_gpio >= 0) {
		gpio_direction_output(moorechip->reset_gpio, 0);
		msleep(100);
		gpio_direction_output(moorechip->reset_gpio, 1);
		msleep(100);
	} else {
		if (moorechip->vdd_on) {
			regulator_disable(moorechip->vdd_reg);
			moorechip->vdd_on = false;
		}
		msleep(100);

		rc = regulator_enable(moorechip->vdd_reg);
		if (rc) {
			dev_err(dev, "Failed to enable joystick vdd regulator: %d\n",
				rc);
			return;
		}
		moorechip->vdd_on = true;
		msleep(100);
	}

	moorechip_upgrade_done(moorechip);
}

/*
 * Handles the MCU replies that need to sleep or load files, which must not
 * be done in receive_buf (the tty flip buffer work). Runs on the ordered
 * workqueue, so never concurrently with power_work.
 */
static void moorechip_fw_work(struct work_struct *work)
{
	struct moorechip_driver *moorechip =
		container_of(work, struct moorechip_driver, fw_work);
	struct device *dev = &moorechip->serdev->dev;
	char version[sizeof(moorechip->firmware_version)];
	const struct firmware *ver, *fw = NULL;
	bool upgrade = true;
	unsigned int gen;
	int rc;

	mutex_lock(&moorechip->lock);
	if (test_and_clear_bit(MOORECHIP_FW_PENDING_RESET,
			       &moorechip->fw_pending) && moorechip->active)
		moorechip_upgrade_reset_locked(moorechip);

	if (!test_and_clear_bit(MOORECHIP_FW_PENDING_VERSION,
				&moorechip->fw_pending) || !moorechip->active) {
		mutex_unlock(&moorechip->lock);
		return;
	}
	gen = moorechip->power_gen;
	memcpy(version, moorechip->firmware_version, sizeof(version));
	version[sizeof(version) - 1] = '\0';
	mutex_unlock(&moorechip->lock);

	/*
	 * Do not block power off (suspend, remove) on the firmware loader:
	 * load the files unlocked and recheck the power state afterwards.
	 */

	/* A version starting with 'B' means the MCU is in its bootloader. */
	if (version[0] != 'B') {
		rc = request_firmware(&ver, "mcuapp_firmware.txt", dev);
		if (rc < 0) {
			dev_err(dev, "Failed to get firmware version: %d\n", rc);
			upgrade = false;
		} else {
			if (!strncmp(ver->data, &version[4], ver->size)) {
				dev_dbg(dev, "Version matches.\n");
				upgrade = false;
			} else {
				dev_info(dev, "Version mismatch. Upgrading the firmware.\n");
			}
			release_firmware(ver);
		}
	}

	if (upgrade) {
		rc = request_firmware(&fw, "mcuapp_firmware.bin", dev);
		if (rc < 0) {
			dev_err(dev, "Failed to get firmware: %d\n", rc);
			fw = NULL;
		}
	}

	mutex_lock(&moorechip->lock);
	if (!moorechip->active || moorechip->power_gen != gen) {
		/* Powered off meanwhile; the next power on checks again. */
		mutex_unlock(&moorechip->lock);
		release_firmware(fw);
		return;
	}

	if (fw) {
		/*
		 * Publish the image before starting the upgrade: receive_buf
		 * sends it in chunks as the MCU acknowledges the steps.
		 */
		moorechip->fw_sent = 0;
		smp_store_release(&moorechip->fw, fw);
		rc = moorechip_upgrade_start(moorechip);
		if (rc)
			dev_err(dev, "Failed to start firmware upgrade: %d\n",
				rc);
	} else {
		moorechip_upgrade_done(moorechip);
	}
	mutex_unlock(&moorechip->lock);
}

/*
 * Parse one frame at the start of @buf. Returns the number of bytes consumed,
 * or 0 if @buf does not yet hold a complete frame.
 */
static int moorechip_process_frame(struct moorechip_driver *moorechip,
				   const u8 *buf, size_t len)
{
	struct device *dev = &moorechip->serdev->dev;
	const struct moorechip_header *hdr = (const struct moorechip_header *)buf;
	u8 checksum = 0;
	int packetlen, i;

	if (len < sizeof(struct moorechip_header) + 1) {
		dev_dbg(dev, "Too small packet!\n");
		return 0;
	}

	/*
	 * On any framing error drop a single byte and rescan, so that a real
	 * magic starting inside the discarded bytes is not skipped.
	 */
	if (hdr->magic != MOORECHIP_MAGIC) {
		dev_warn_ratelimited(dev, "Invalid magic, resyncing\n");
		return 1;
	}

	if (hdr->datalen > MOORECHIP_MAX_DATALEN) {
		dev_warn_ratelimited(dev, "Invalid length %u, resyncing\n",
				     hdr->datalen);
		return 1;
	}

	packetlen = sizeof(struct moorechip_header) + hdr->datalen + 1;

	if (len < packetlen) {
		dev_dbg(dev, "packet len mismatch!\n");
		return 0;
	}

	for (i = 4; i < packetlen - 1; i++)
		checksum ^= buf[i];

	if (buf[packetlen - 1] != checksum) {
		dev_warn_ratelimited(dev, "Invalid checksum, resyncing\n");
		return 1;
	}

	switch (hdr->type) {
		case MOORECHIP_TYPE_CMD:
		{
			const u8 *data = &buf[sizeof(struct moorechip_header)];

			if (hdr->datalen < 1) {
				dev_err(dev, "Empty command response!\n");
				break;
			}

			switch (data[0]) {
				case MOORECHIP_CMD_NOP:
				{
					if (hdr->datalen != 1)
						dev_err(dev, "Unexpected nop response!\n");

					/*
					 * The application also sends a NOP every
					 * 500 ms until it gets SET_PARAMETER, which
					 * at boot can be a while (the firmware version
					 * check waits for the firmware loader). Only
					 * the one answering our NOP after an upgrade
					 * means it is done. Resetting the MCU sleeps,
					 * so do it in fw_work.
					 */
					if (!moorechip->awaiting_app_nop)
						break;
					moorechip->awaiting_app_nop = false;
					moorechip_queue_fw_work(moorechip,
								MOORECHIP_FW_PENDING_RESET);
					break;
				}
				case MOORECHIP_CMD_GET_VERSION:
				{
					if (hdr->datalen > sizeof(moorechip->firmware_version)) {
						dev_err(dev, "Unexpected version response!\n");
						break;
					}
					memset(moorechip->firmware_version, 0, sizeof(moorechip->firmware_version));
					memcpy(moorechip->firmware_version, &data[1], hdr->datalen - 1);
					dev_info(dev, "Firmware version: %s\n", moorechip->firmware_version);

					/* request_firmware() sleeps: check in fw_work. */
					moorechip_queue_fw_work(moorechip,
								MOORECHIP_FW_PENDING_VERSION);
					break;
				}
				case MOORECHIP_CMD_SET_PARAMETER:
				{
					if (hdr->datalen != 1) {
						dev_err(dev, "Unexpected set parameter response!\n");
						break;
					}
					dev_dbg(dev, "ACK: set parameter\n");
					break;
				}
				case MOORECHIP_CMD_GET_APP_SIZE:
				{
					/* V02.09.001.01 replies with one byte. */
					if (hdr->datalen == 2)
						dev_dbg(dev, "APP SIZE: 0x%x\n", data[1]);
					else if (hdr->datalen == 3)
						dev_dbg(dev, "APP SIZE: 0x%x\n",
							get_unaligned_le16(&data[1]));
					else
						dev_err(dev, "Unexpected get app size response!\n");
					break;
				}
				case MOORECHIP_CMD_SET_PROCESSING_STATE:
				{
					dev_dbg(dev, "ACK: set parameter\n");
					break;
				}
				case MOORECHIP_CMD_TEST_DATA:
				{
					dev_dbg(dev, "test data response\n");
					break;
				}
				case MOORECHIP_CMD_SET_TRANSMIT_STATE:
				{
					dev_dbg(dev, "ACK: set parameter\n");
					break;
				}
				case MOORECHIP_CMD_UPGRADE_START:
				{
					dev_dbg(dev, "ACK: upgrade start\n");
					break;
				}
				case MOORECHIP_CMD_UPGRADE_STATE_REPORT:
				{
					const struct firmware *fw = smp_load_acquire(&moorechip->fw);

					dev_dbg(dev, "ACK: upgrade state report\n");
					if (fw)
						moorechip_upgrade_set_parameter(moorechip, fw->size);
					break;
				}
				case MOORECHIP_CMD_UPGRADE_SET_PARAMETER:
				{
					dev_dbg(dev, "ACK: upgrade set parameter\n");
					fallthrough;
				}
				case MOORECHIP_CMD_UPGRADE_SUCCESS:
				{
					const struct firmware *fw = smp_load_acquire(&moorechip->fw);

					dev_dbg(dev, "ACK: upgrade success\n");

					if (fw) {
						if (moorechip->fw_sent != fw->size) {
							int len = fw->size - moorechip->fw_sent;
							if (len > 256)
								len = 256;

							moorechip_upgrade_send_chunk(moorechip, &fw->data[moorechip->fw_sent], len);
							moorechip->fw_sent += len;
						} else {
							WRITE_ONCE(moorechip->fw, NULL);
							release_firmware(fw);
							moorechip_upgrade_save_last_frame(moorechip);
						}
					}
					break;
				}
				case MOORECHIP_CMD_UPGRADE_SAVE_LAST_FRAME:
				{
					dev_dbg(dev, "ACK: upgrade save last frame\n");
					break;
				}
				case MOORECHIP_CMD_UPGRADE_SET_APP_FLAG:
				{
					dev_dbg(dev, "ACK: upgrade set app flag\n");

					moorechip->awaiting_app_nop = true;
					moorechip_nop(moorechip);
					break;
				}
			}
			break;
		}
		case MOORECHIP_TYPE_STATUS:
		{
			struct moorechip_key_data *last_keys = &moorechip->last_keys;
			const struct moorechip_key_data *key_data = (const struct moorechip_key_data *) &buf[sizeof(struct moorechip_header)];
			/* First frame after power on: report everything. */
			bool force = !moorechip->last_keys_valid;
			u16 changed_keys;
			u16 keys;

			if (hdr->datalen != sizeof(*key_data)) {
				dev_err(dev, "Unexpected packet length for status!\n");
				return packetlen; // return packetlen here, to flush out the buffer
			}

			keys = key_data->keys;
			if (force)
				changed_keys = (u16)~moorechip->ignore_mask;
			else
				changed_keys = (last_keys->keys ^ keys) & ~moorechip->ignore_mask;

			/*
			 * Each HAT axis is shared by two buttons, so derive it
			 * from both whenever either changes: with UP held,
			 * pressing and releasing DOWN must end at -1, not 0.
			 */
			if (changed_keys & MOORECHIP_DPAD_MASK) {
				u16 dpad = keys & ~moorechip->ignore_mask;

				input_report_abs(moorechip->input, ABS_HAT0X,
						 !!(dpad & MOORECHIP_BTN_RIGHT) -
						 !!(dpad & MOORECHIP_BTN_LEFT));
				input_report_abs(moorechip->input, ABS_HAT0Y,
						 !!(dpad & MOORECHIP_BTN_DOWN) -
						 !!(dpad & MOORECHIP_BTN_UP));
			}
			if (changed_keys & MOORECHIP_BTN_X)
				input_report_key(moorechip->input, moorechip->layout_xbox ? BTN_WEST : BTN_NORTH, !!(keys & MOORECHIP_BTN_X));
			if (changed_keys & MOORECHIP_BTN_Y)
				input_report_key(moorechip->input, moorechip->layout_xbox ? BTN_NORTH : BTN_WEST, !!(keys & MOORECHIP_BTN_Y));
			if (changed_keys & MOORECHIP_BTN_A)
				input_report_key(moorechip->input, moorechip->layout_xbox ? BTN_EAST: BTN_SOUTH, !!(keys & MOORECHIP_BTN_A));
			if (changed_keys & MOORECHIP_BTN_B)
				input_report_key(moorechip->input, moorechip->layout_xbox ? BTN_SOUTH: BTN_EAST, !!(keys & MOORECHIP_BTN_B));
			if (changed_keys & MOORECHIP_BTN_TL)
				input_report_key(moorechip->input, BTN_TL, !!(keys & MOORECHIP_BTN_TL));
			if (changed_keys & MOORECHIP_BTN_TR)
				input_report_key(moorechip->input, BTN_TR, !!(keys & MOORECHIP_BTN_TR));
			if (changed_keys & MOORECHIP_BTN_SELECT)
				input_report_key(moorechip->input, BTN_SELECT, !!(keys & MOORECHIP_BTN_SELECT));
			if (changed_keys & MOORECHIP_BTN_START)
				input_report_key(moorechip->input, BTN_START, !!(keys & MOORECHIP_BTN_START));
			if (changed_keys & MOORECHIP_BTN_THUMBL)
				input_report_key(moorechip->input, BTN_THUMBL, !!(keys & MOORECHIP_BTN_THUMBL));
			if (changed_keys & MOORECHIP_BTN_THUMBR)
				input_report_key(moorechip->input, BTN_THUMBR, !!(keys & MOORECHIP_BTN_THUMBR));
			if (changed_keys & MOORECHIP_BTN_HOME)
				input_report_key(moorechip->input, KEY_HOME, !!(keys & MOORECHIP_BTN_HOME));
			if (changed_keys & MOORECHIP_BTN_BACK)
				input_report_key(moorechip->input, KEY_BACK, !!(keys & MOORECHIP_BTN_BACK));

			if (!(moorechip->ignore_mask & MOORECHIP_IGNORE_LEFT_TRIGGER)) {
				if (moorechip->trigger_mode & MOORECHIP_TRIGGER_MODE_DIGITAL) {
					bool last_active = moorechip_map_trigger_val(&moorechip->calib_trigger_left, last_keys->left_trigger) >
						moorechip->digital_trigger_threshold;
					bool now_active = moorechip_map_trigger_val(&moorechip->calib_trigger_left, key_data->left_trigger) >
						moorechip->digital_trigger_threshold;
					if (force || last_active != now_active)
						input_report_key(moorechip->input, BTN_TL2, now_active);
				}
				if (moorechip->trigger_mode & MOORECHIP_TRIGGER_MODE_ANALOG) {
					if (force || last_keys->left_trigger != key_data->left_trigger)
						input_report_abs(moorechip->input, ABS_Z,
							moorechip_map_trigger_val(&moorechip->calib_trigger_left, key_data->left_trigger));
				}
			}

			if (!(moorechip->ignore_mask & MOORECHIP_IGNORE_RIGHT_TRIGGER)) {
				if (moorechip->trigger_mode & MOORECHIP_TRIGGER_MODE_DIGITAL) {
					bool last_active = moorechip_map_trigger_val(&moorechip->calib_trigger_right, last_keys->right_trigger) >
						moorechip->digital_trigger_threshold;
					bool now_active = moorechip_map_trigger_val(&moorechip->calib_trigger_right, key_data->right_trigger) >
						moorechip->digital_trigger_threshold;
					if (force || last_active != now_active)
						input_report_key(moorechip->input, BTN_TR2, now_active);
				}
				if (moorechip->trigger_mode & MOORECHIP_TRIGGER_MODE_ANALOG) {
					if (force || last_keys->right_trigger != key_data->right_trigger)
						input_report_abs(moorechip->input, ABS_RZ,
							moorechip_map_trigger_val(&moorechip->calib_trigger_right, key_data->right_trigger));
				}
			}

			if (!(moorechip->ignore_mask & MOORECHIP_IGNORE_LEFT_STICK)) {
				if (force || last_keys->left_joystick_x != key_data->left_joystick_x)
					input_report_abs(moorechip->input, ABS_X, moorechip_map_stick_val(&moorechip->calib_stick_left.x, key_data->left_joystick_x));
				if (force || last_keys->left_joystick_y != key_data->left_joystick_y)
					input_report_abs(moorechip->input, ABS_Y, moorechip_map_stick_val(&moorechip->calib_stick_left.y, key_data->left_joystick_y));
			}

			if (!(moorechip->ignore_mask & MOORECHIP_IGNORE_RIGHT_STICK)) {
				if (force || last_keys->right_joystick_x != key_data->right_joystick_x)
					input_report_abs(moorechip->input, ABS_RX, moorechip_map_stick_val(&moorechip->calib_stick_right.x, key_data->right_joystick_x));
				if (force || last_keys->right_joystick_y != key_data->right_joystick_y)
					input_report_abs(moorechip->input, ABS_RY, moorechip_map_stick_val(&moorechip->calib_stick_right.y, key_data->right_joystick_y));
			}

			input_sync(moorechip->input);

			memcpy(last_keys, key_data, sizeof(*key_data));
			moorechip->last_keys_valid = true;
		}
	}

	return packetlen;
}

/*
 * The tty layer hands us whatever contiguous data one flip buffer chunk
 * holds, so frames may be split across calls. If we returned 0 for a partial
 * frame at the end of a chunk that already has a successor, flush_to_ldisc()
 * would stop on it forever. Instead always consume the input into our own
 * buffer and reassemble frames there.
 */
static int moorechip_joystick_receive_buf(struct serdev_device *serdev,
					  const unsigned char *buf, size_t len)
{
	struct moorechip_driver *moorechip = serdev_device_get_drvdata(serdev);
	size_t copied, off = 0;
	int consumed;

	BUILD_BUG_ON(MOORECHIP_RX_BUF_LEN < MOORECHIP_MAX_FRAME_LEN);

	if (!READ_ONCE(moorechip->active)) {
		moorechip->rx_len = 0;
		return len;
	}

	/*
	 * Cannot be 0: after the loop below less than MOORECHIP_MAX_FRAME_LEN
	 * bytes are left over.
	 */
	copied = min(len, sizeof(moorechip->rx_buf) - moorechip->rx_len);
	memcpy(moorechip->rx_buf + moorechip->rx_len, buf, copied);
	moorechip->rx_len += copied;

	while (off < moorechip->rx_len) {
		consumed = moorechip_process_frame(moorechip,
						   moorechip->rx_buf + off,
						   moorechip->rx_len - off);
		if (consumed <= 0)
			break;
		off += consumed;
	}

	moorechip->rx_len -= off;
	memmove(moorechip->rx_buf, moorechip->rx_buf + off, moorechip->rx_len);

	return copied;
}

static irqreturn_t moorechip_gpio_isr(int irq, void *dev_id)
{
	struct moorechip_driver *moorechip = dev_id;
	struct gpio_desc *key;
	u32 code;

	if (!moorechip->input)
		return IRQ_HANDLED;

	if (irq == moorechip->m0_irq) {
		code = moorechip->m0_code;
		key = moorechip->m0_key;
	} else {
		code = moorechip->m1_code;
		key = moorechip->m1_key;
	}

	if (code == KEY_RESERVED)
		return IRQ_HANDLED;

	if (code == BTN_WEST)
		code = moorechip->layout_xbox ? BTN_WEST : BTN_NORTH;
	else if (code == BTN_NORTH)
		code = moorechip->layout_xbox ? BTN_NORTH : BTN_WEST;
	else if (code == BTN_SOUTH)
		code = moorechip->layout_xbox ? BTN_EAST : BTN_SOUTH;
	else if (code == BTN_EAST)
		code = moorechip->layout_xbox ? BTN_SOUTH : BTN_EAST;

	switch (code) {
	case BTN_DPAD_LEFT:
		input_report_abs(moorechip->input, ABS_HAT0X, -gpiod_get_value_cansleep(key));
		break;

	case BTN_DPAD_RIGHT:
		input_report_abs(moorechip->input, ABS_HAT0X, gpiod_get_value_cansleep(key));
		break;

	case BTN_DPAD_UP:
		input_report_abs(moorechip->input, ABS_HAT0Y, -gpiod_get_value_cansleep(key));
		break;

	case BTN_DPAD_DOWN:
		input_report_abs(moorechip->input, ABS_HAT0Y, gpiod_get_value_cansleep(key));
		break;

	default:
		input_report_key(moorechip->input, code, gpiod_get_value_cansleep(key));
	}

	input_sync(moorechip->input);

	return IRQ_HANDLED;
}

static struct serdev_device_ops moorechip_joystick_ops = {
	.receive_buf = moorechip_joystick_receive_buf,
};

static int moorechip_joystick_register_input(struct moorechip_driver *moorechip)
{
	moorechip->input = devm_input_allocate_device(&moorechip->serdev->dev);
	if (!moorechip->input)
		return -ENOMEM;
	moorechip->input->id.bustype = BUS_VIRTUAL;
	moorechip->input->id.vendor = USB_VENDOR_ID_MICROSOFT;
	moorechip->input->id.product = USB_DEVICE_ID_MICROSOFT_XBOX_360_PAD;
	moorechip->input->id.version = 0x1234;
	moorechip->input->name = "Xbox Wireless Controller";
	moorechip->input->uniq = "moorechip";
	input_set_drvdata(moorechip->input, moorechip);

	input_set_abs_params(moorechip->input, ABS_HAT0X, -1, 1, 0, 0);
	input_set_abs_params(moorechip->input, ABS_HAT0Y, -1, 1, 0, 0);
	input_set_capability(moorechip->input, EV_KEY, BTN_NORTH);
	input_set_capability(moorechip->input, EV_KEY, BTN_WEST);
	input_set_capability(moorechip->input, EV_KEY, BTN_EAST);
	input_set_capability(moorechip->input, EV_KEY, BTN_SOUTH);
	input_set_capability(moorechip->input, EV_KEY, BTN_TL);
	input_set_capability(moorechip->input, EV_KEY, BTN_TR);
	input_set_capability(moorechip->input, EV_KEY, BTN_SELECT);
	input_set_capability(moorechip->input, EV_KEY, BTN_START);
	input_set_capability(moorechip->input, EV_KEY, BTN_THUMBL);
	input_set_capability(moorechip->input, EV_KEY, BTN_THUMBR);
	input_set_capability(moorechip->input, EV_KEY, KEY_HOME);
	input_set_capability(moorechip->input, EV_KEY, KEY_BACK);
	input_set_capability(moorechip->input, EV_KEY, BTN_TL2);
	input_set_capability(moorechip->input, EV_KEY, BTN_TR2);

	// Additional mappable options
	input_set_capability(moorechip->input, EV_KEY, BTN_C);
	input_set_capability(moorechip->input, EV_KEY, BTN_Z);
	input_set_capability(moorechip->input, EV_KEY, BTN_MODE);
	input_set_capability(moorechip->input, EV_KEY, KEY_ASSISTANT);
	input_set_capability(moorechip->input, EV_KEY, KEY_APPSELECT);
	input_set_capability(moorechip->input, EV_KEY, KEY_DO_NOT_DISTURB);
	input_set_capability(moorechip->input, EV_KEY, KEY_BRIGHTNESSDOWN);
	input_set_capability(moorechip->input, EV_KEY, KEY_BRIGHTNESSUP);
	input_set_capability(moorechip->input, EV_KEY, KEY_VOLUMEDOWN);
	input_set_capability(moorechip->input, EV_KEY, KEY_VOLUMEUP);
	input_set_capability(moorechip->input, EV_KEY, KEY_SYSRQ);
	input_set_capability(moorechip->input, EV_KEY, KEY_POWER);

	if (moorechip->trigger_mode & MOORECHIP_TRIGGER_MODE_ANALOG) {
		input_set_abs_params(moorechip->input, ABS_Z,
				     0, MOORECHIP_MAX_TRIGGER_MAG, 0, 0);
		input_set_abs_params(moorechip->input, ABS_RZ,
				     0, MOORECHIP_MAX_TRIGGER_MAG, 0, 0);
	}

	input_set_abs_params(moorechip->input, ABS_X,
			     -MOORECHIP_MAX_STICK_MAG, MOORECHIP_MAX_STICK_MAG,
			     MOORECHIP_STICK_FUZZ, MOORECHIP_STICK_FLAT);
	input_set_abs_params(moorechip->input, ABS_Y,
			     -MOORECHIP_MAX_STICK_MAG, MOORECHIP_MAX_STICK_MAG,
			     MOORECHIP_STICK_FUZZ, MOORECHIP_STICK_FLAT);

	input_set_abs_params(moorechip->input, ABS_RX,
			     -MOORECHIP_MAX_STICK_MAG, MOORECHIP_MAX_STICK_MAG,
			     MOORECHIP_STICK_FUZZ, MOORECHIP_STICK_FLAT);
	input_set_abs_params(moorechip->input, ABS_RY,
			     -MOORECHIP_MAX_STICK_MAG, MOORECHIP_MAX_STICK_MAG,
			     MOORECHIP_STICK_FUZZ, MOORECHIP_STICK_FLAT);

	return input_register_device(moorechip->input);
}

/*
 * Report everything the MCU drives as released / at rest: the buttons up,
 * the HAT centred, the triggers at 0 and the sticks at their rest output
 * (moorechip_map_stick_val() maps the centre to 0). Events the device does
 * not support (ABS_Z/ABS_RZ in digital trigger mode) are dropped by the
 * input core, as are values that do not change.
 */
static void moorechip_report_neutral(struct moorechip_driver *moorechip)
{
	static const unsigned int keys[] = {
		BTN_NORTH, BTN_WEST, BTN_EAST, BTN_SOUTH, BTN_TL, BTN_TR,
		BTN_SELECT, BTN_START, BTN_THUMBL, BTN_THUMBR, KEY_HOME,
		KEY_BACK, BTN_TL2, BTN_TR2,
	};
	static const unsigned int axes[] = {
		ABS_HAT0X, ABS_HAT0Y, ABS_Z, ABS_RZ, ABS_X, ABS_Y, ABS_RX,
		ABS_RY,
	};
	struct input_dev *input = moorechip->input;
	int i;

	if (!input)
		return;

	for (i = 0; i < ARRAY_SIZE(keys); i++)
		input_report_key(input, keys[i], 0);
	for (i = 0; i < ARRAY_SIZE(axes); i++)
		input_report_abs(input, axes[i], 0);
	input_sync(input);
}

static void moorechip_close_port_locked(struct moorechip_driver *moorechip)
{
	WRITE_ONCE(moorechip->active, false);
	/*
	 * Closing the port cancels the tty buffer work synchronously, so
	 * receive_buf is not running any more and will not run again until
	 * the next power on.
	 */
	serdev_device_close(moorechip->serdev);

	/* MCU replies of this power cycle that fw_work did not handle yet. */
	clear_bit(MOORECHIP_FW_PENDING_VERSION, &moorechip->fw_pending);
	clear_bit(MOORECHIP_FW_PENDING_RESET, &moorechip->fw_pending);

	/*
	 * Release whatever was held when the MCU went down, and make the
	 * first status frame after the next power on report everything.
	 */
	moorechip_report_neutral(moorechip);
	memset(&moorechip->last_keys, 0, sizeof(moorechip->last_keys));
	moorechip->last_keys_valid = false;
	moorechip->awaiting_app_nop = false;
}

static void moorechip_joystick_power_off_locked(
		struct moorechip_driver *moorechip)
{
	struct device *dev = &moorechip->serdev->dev;
	int ret;

	if (!moorechip->active)
		return;

	moorechip_close_port_locked(moorechip);
	if (moorechip->reset_gpio >= 0)
		gpio_direction_output(moorechip->reset_gpio, 0);
	if (moorechip->boot_gpio >= 0)
		gpio_direction_output(moorechip->boot_gpio, 0);

	if (moorechip->fw) {
		release_firmware(moorechip->fw);
		moorechip->fw = NULL;
		moorechip->fw_sent = 0;
		WRITE_ONCE(moorechip->fw_recheck, true);
	}

	ret = regulator_disable(moorechip->levelshifter_reg);
	if (ret)
		dev_warn(dev,
			 "Failed to disable joystick levelshifter regulator: %d\n",
			 ret);
	if (moorechip->vdd_on) {
		ret = regulator_disable(moorechip->vdd_reg);
		if (ret)
			dev_warn(dev,
				 "Failed to disable joystick vdd regulator: %d\n",
				 ret);
		moorechip->vdd_on = false;
	}
}

static int moorechip_joystick_power_on_locked(
		struct moorechip_driver *moorechip)
{
	struct device *dev = &moorechip->serdev->dev;
	int ret;

	if (moorechip->active)
		return 0;

	moorechip->power_gen++;

	if (moorechip->boot_gpio >= 0)
		gpio_direction_output(moorechip->boot_gpio, 0);
	if (moorechip->reset_gpio >= 0)
		gpio_direction_output(moorechip->reset_gpio, 0);

	ret = regulator_enable(moorechip->vdd_reg);
	if (ret) {
		dev_err(dev, "Failed to enable joystick vdd regulator: %d\n", ret);
		return ret;
	}
	moorechip->vdd_on = true;

	ret = regulator_enable(moorechip->levelshifter_reg);
	if (ret) {
		dev_err(dev,
			"Failed to enable joystick levelshifter regulator: %d\n",
			ret);
		goto err_disable_vdd;
	}

	moorechip->rx_len = 0;
	ret = serdev_device_open(moorechip->serdev);
	if (ret) {
		dev_err(dev, "Failed to open serdev device: %d\n", ret);
		goto err_disable_levelshifter;
	}
	serdev_device_set_flow_control(moorechip->serdev, false);
	serdev_device_set_baudrate(moorechip->serdev, 115200);
	WRITE_ONCE(moorechip->active, true);

	msleep(40);
	if (moorechip->reset_gpio >= 0) {
		gpio_direction_output(moorechip->reset_gpio, 1);
		msleep(100);
	}

	ret = moorechip_set_input_transmit_enabled(moorechip, true);
	if (ret)
		goto err_close;
	msleep(100);

	if (READ_ONCE(moorechip->fw_recheck)) {
		ret = moorechip_get_firmware_version(moorechip);
	} else {
		ret = moorechip_set_parameter(moorechip);
		if (!ret) {
			msleep(100);
			ret = moorechip_set_input_processing_enabled(moorechip,
							     true);
		}
	}
	if (ret)
		goto err_close;

	if (moorechip->left_stick_axis_swap) {
		moorechip_set_left_stick_axis_swap(moorechip, true);
	}

	return 0;

err_close:
	moorechip_close_port_locked(moorechip);
	if (moorechip->reset_gpio >= 0)
		gpio_direction_output(moorechip->reset_gpio, 0);
err_disable_levelshifter:
	regulator_disable(moorechip->levelshifter_reg);
err_disable_vdd:
	regulator_disable(moorechip->vdd_reg);
	moorechip->vdd_on = false;
	return ret;
}

static bool moorechip_power_wanted(struct moorechip_driver *moorechip)
{
	unsigned long flags;
	bool wanted;

	spin_lock_irqsave(&moorechip->power_state_lock, flags);
	wanted = !moorechip->stopping && !moorechip->system_suspended &&
		 (moorechip->panel_on[0] || moorechip->panel_on[1]);
	spin_unlock_irqrestore(&moorechip->power_state_lock, flags);

	return wanted;
}

static int moorechip_apply_power_state_locked(struct moorechip_driver *moorechip)
{
	if (moorechip_power_wanted(moorechip))
		return moorechip_joystick_power_on_locked(moorechip);

	moorechip_joystick_power_off_locked(moorechip);
	return 0;
}

static void moorechip_power_work(struct work_struct *work)
{
	struct moorechip_driver *moorechip =
		container_of(work, struct moorechip_driver, power_work);
	int ret;

	mutex_lock(&moorechip->lock);
	ret = moorechip_apply_power_state_locked(moorechip);
	if (ret)
		dev_err(&moorechip->serdev->dev,
			"Failed to update joystick power state: %d\n", ret);
	mutex_unlock(&moorechip->lock);
}

static void moorechip_panel_event_notifier_callback(
		enum panel_event_notifier_tag tag,
		struct panel_event_notification *notification, void *data)
{
	struct moorechip_driver *moorechip = data;
	unsigned long flags;
	int panel_idx;
	bool panel_on;

	if (!notification)
		return;

	switch (tag) {
	case PANEL_EVENT_NOTIFICATION_PRIMARY:
		panel_idx = 0;
		break;
	case PANEL_EVENT_NOTIFICATION_SECONDARY:
		panel_idx = 1;
		break;
	default:
		return;
	}

	switch (notification->notif_type) {
	case DRM_PANEL_EVENT_BLANK:
	case DRM_PANEL_EVENT_BLANK_LP:
		if (!notification->notif_data.early_trigger)
			return;
		panel_on = false;
		break;
	case DRM_PANEL_EVENT_UNBLANK:
		if (notification->notif_data.early_trigger)
			return;
		panel_on = true;
		break;
	default:
		return;
	}

	spin_lock_irqsave(&moorechip->power_state_lock, flags);
	if (!moorechip->stopping) {
		moorechip->panel_on[panel_idx] = panel_on;
		moorechip->panel_event_seen[panel_idx] = true;
		if (!moorechip->system_suspended)
			queue_work(moorechip->wq, &moorechip->power_work);
	}
	spin_unlock_irqrestore(&moorechip->power_state_lock, flags);
}

/*
 * Looks up the panel @property points to. Sets *@panel to NULL and returns 0
 * if the property is absent and not @required. May return -EPROBE_DEFER.
 */
static int moorechip_find_panel(struct moorechip_driver *moorechip,
				const char *property, bool required,
				struct drm_panel **panel)
{
	struct device *dev = &moorechip->serdev->dev;
	struct device_node *panel_node;
	struct drm_panel *found;

	*panel = NULL;

	panel_node = of_parse_phandle(dev->of_node, property, 0);
	if (!panel_node) {
		if (!required)
			return 0;
		return dev_err_probe(dev, -ENODEV, "Missing %s phandle\n",
					     property);
	}

	found = of_drm_find_panel(panel_node);
	of_node_put(panel_node);
	if (IS_ERR(found))
		return dev_err_probe(dev, PTR_ERR(found),
				     "Failed to find joystick %s\n", property);

	*panel = found;
	return 0;
}

static int moorechip_register_panel_notifier_one(
		struct moorechip_driver *moorechip, struct drm_panel *panel,
		const char *property, enum panel_event_notifier_tag tag,
		enum panel_event_notifier_client client, void **cookie)
{
	struct device *dev = &moorechip->serdev->dev;
	void *entry;

	entry = panel_event_notifier_register(
		tag, client, panel,
		moorechip_panel_event_notifier_callback, moorechip);
	if (IS_ERR(entry)) {
		*cookie = NULL;
		return dev_err_probe(dev, PTR_ERR(entry),
				     "Failed to register %s notifier\n", property);
	}

	*cookie = entry;
	return 0;
}

static void moorechip_unregister_panel_notifiers(
		struct moorechip_driver *moorechip)
{
	if (moorechip->notifier_cookie_sec) {
		panel_event_notifier_unregister(moorechip->notifier_cookie_sec);
		moorechip->notifier_cookie_sec = NULL;
	}

	if (moorechip->notifier_cookie) {
		panel_event_notifier_unregister(moorechip->notifier_cookie);
		moorechip->notifier_cookie = NULL;
	}
}

static void moorechip_stop_power_work(struct moorechip_driver *moorechip)
{
	unsigned long flags;

	spin_lock_irqsave(&moorechip->power_state_lock, flags);
	moorechip->stopping = true;
	moorechip->system_suspended = true;
	moorechip->panel_on[0] = false;
	moorechip->panel_on[1] = false;
	spin_unlock_irqrestore(&moorechip->power_state_lock, flags);

	moorechip_unregister_panel_notifiers(moorechip);
	cancel_work_sync(&moorechip->power_work);

	mutex_lock(&moorechip->lock);
	moorechip_joystick_power_off_locked(moorechip);
	mutex_unlock(&moorechip->lock);

	/*
	 * The port is closed now, so nothing can queue fw_work again; if it
	 * is still pending it finds its bits cleared and does nothing.
	 */
	cancel_work_sync(&moorechip->fw_work);
}

/* @panel_sec may be NULL: the joystick then follows the primary panel only. */
static int moorechip_register_panel_notifier(struct moorechip_driver *moorechip,
					     struct drm_panel *panel,
					     struct drm_panel *panel_sec)
{
	int ret;

	ret = moorechip_register_panel_notifier_one(moorechip, panel, "panel",
		PANEL_EVENT_NOTIFICATION_PRIMARY,
		PANEL_EVENT_NOTIFIER_CLIENT_JOYSTICK,
		&moorechip->notifier_cookie);
	if (ret)
		return ret;

	if (!panel_sec)
		return 0;

	ret = moorechip_register_panel_notifier_one(moorechip, panel_sec,
		"secondary-panel", PANEL_EVENT_NOTIFICATION_SECONDARY,
		PANEL_EVENT_NOTIFIER_CLIENT_JOYSTICK_SEC,
		&moorechip->notifier_cookie_sec);
	if (ret)
		dev_warn(&moorechip->serdev->dev,
			 "Secondary panel notifier unavailable, continuing primary-only: %d\n",
			 ret);

	return 0;
}

#define MOORECHIP_CALIB_NUM_FIELDS 20

/*
 * Calibration values are in units of the raw samples from the MCU (s16 for
 * the sticks, u16 for the triggers). Bounding them to that range also keeps
 * the s32 arithmetic in moorechip_map_stick_val() and
 * moorechip_map_trigger_val() from overflowing.
 */
static bool moorechip_abs_calib_valid(const struct moorechip_abs_calib *cal)
{
	if (cal->min < S16_MIN || cal->max > S16_MAX)
		return false;

	if (cal->deadzone < 0)
		return false;

	if (cal->min >= cal->center || cal->max <= cal->center)
		return false;

	return cal->center - cal->min > cal->deadzone &&
	       cal->max - cal->center > cal->deadzone;
}

static bool moorechip_stick_calib_valid(const struct moorechip_stick_calib *cal)
{
	return moorechip_abs_calib_valid(&cal->x) &&
	       moorechip_abs_calib_valid(&cal->y);
}

/* min > max is allowed, see moorechip_map_trigger_val(). */
static bool moorechip_trigger_calib_valid(const struct moorechip_trigger_calib *cal)
{
	return cal->min >= 0 && cal->min <= U16_MAX &&
	       cal->max >= 0 && cal->max <= U16_MAX &&
	       cal->min != cal->max;
}

static ssize_t set_calibration(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	struct moorechip_stick_calib stick_left, stick_right;
	struct moorechip_trigger_calib trigger_left, trigger_right;
	int vals[MOORECHIP_CALIB_NUM_FIELDS];
	char *copy, *next, *token;
	int i;

	copy = kstrdup(buf, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	next = copy;
	for (i = 0; i < MOORECHIP_CALIB_NUM_FIELDS; i++) {
		token = strsep(&next, ":");
		if (!token || kstrtoint(token, 10, &vals[i])) {
			kfree(copy);
			return -EINVAL;
		}
	}
	if (next) {
		kfree(copy);
		return -EINVAL;
	}
	kfree(copy);

	stick_left.x.min = vals[0];
	stick_left.x.max = vals[1];
	stick_left.x.center = vals[2];
	stick_left.x.deadzone = vals[3];
	stick_left.y.min = vals[4];
	stick_left.y.max = vals[5];
	stick_left.y.center = vals[6];
	stick_left.y.deadzone = vals[7];
	stick_right.x.min = vals[8];
	stick_right.x.max = vals[9];
	stick_right.x.center = vals[10];
	stick_right.x.deadzone = vals[11];
	stick_right.y.min = vals[12];
	stick_right.y.max = vals[13];
	stick_right.y.center = vals[14];
	stick_right.y.deadzone = vals[15];
	trigger_left.min = vals[16];
	trigger_left.max = vals[17];
	trigger_right.min = vals[18];
	trigger_right.max = vals[19];

	if (!moorechip_stick_calib_valid(&stick_left) ||
	    !moorechip_stick_calib_valid(&stick_right) ||
	    !moorechip_trigger_calib_valid(&trigger_left) ||
	    !moorechip_trigger_calib_valid(&trigger_right))
		return -EINVAL;

	moorechip->calib_stick_left = stick_left;
	moorechip->calib_stick_right = stick_right;
	moorechip->calib_trigger_left = trigger_left;
	moorechip->calib_trigger_right = trigger_right;

	return count;
}

static ssize_t get_calibration(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			"%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d\n",
			moorechip->calib_stick_left.x.min,
			moorechip->calib_stick_left.x.max,
			moorechip->calib_stick_left.x.center,
			moorechip->calib_stick_left.x.deadzone,
			moorechip->calib_stick_left.y.min,
			moorechip->calib_stick_left.y.max,
			moorechip->calib_stick_left.y.center,
			moorechip->calib_stick_left.y.deadzone,
			moorechip->calib_stick_right.x.min,
			moorechip->calib_stick_right.x.max,
			moorechip->calib_stick_right.x.center,
			moorechip->calib_stick_right.x.deadzone,
			moorechip->calib_stick_right.y.min,
			moorechip->calib_stick_right.y.max,
			moorechip->calib_stick_right.y.center,
			moorechip->calib_stick_right.y.deadzone,
			moorechip->calib_trigger_left.min,
			moorechip->calib_trigger_left.max,
			moorechip->calib_trigger_right.min,
			moorechip->calib_trigger_right.max);
}
static DEVICE_ATTR(calibration, 0644, get_calibration, set_calibration);

static ssize_t get_raw(struct device *dev, struct device_attribute *attr,
		       char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	struct moorechip_key_data *last_keys = &moorechip->last_keys;

	return sysfs_emit(buf, "%04x:%d:%d:%d:%d:%d:%d\n",
			last_keys->keys,
			last_keys->left_joystick_x, last_keys->left_joystick_y,
			last_keys->right_joystick_x, last_keys->right_joystick_y,
			last_keys->left_trigger, last_keys->right_trigger);
}
static DEVICE_ATTR(raw, 0444, get_raw, NULL);

static ssize_t set_layout(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	if (sysfs_streq("xbox", buf))
		moorechip->layout_xbox = true;
	else if (sysfs_streq("nintendo", buf))
		moorechip->layout_xbox = false;
	else
		return -EINVAL;

	return count;
}

static ssize_t get_layout(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	if (moorechip->layout_xbox)
		return sysfs_emit(buf, "xbox\n");
	else
		return sysfs_emit(buf, "nintendo\n");
}
static DEVICE_ATTR(layout, 0644, get_layout, set_layout);

static ssize_t set_triggers(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	if (sysfs_streq("digital", buf))
		moorechip->trigger_mode = MOORECHIP_TRIGGER_MODE_DIGITAL;
	else if (sysfs_streq("analog", buf))
		moorechip->trigger_mode = MOORECHIP_TRIGGER_MODE_ANALOG;
	else if (sysfs_streq("both", buf))
		moorechip->trigger_mode = MOORECHIP_TRIGGER_MODE_BOTH;
	else
		return -EINVAL;

	return count;
}

static ssize_t get_triggers(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	switch (moorechip->trigger_mode) {
	case MOORECHIP_TRIGGER_MODE_DIGITAL:
		return sysfs_emit(buf, "digital\n");
	case MOORECHIP_TRIGGER_MODE_ANALOG:
		return sysfs_emit(buf, "analog\n");
	case MOORECHIP_TRIGGER_MODE_BOTH:
		return sysfs_emit(buf, "both\n");
	}
	return sysfs_emit(buf, "unknown\n");
}
static DEVICE_ATTR(triggers, 0644, get_triggers, set_triggers);

static ssize_t set_digital_trigger_threshold(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	int threshold;

	if (kstrtoint(buf, 10, &threshold) || threshold < 0 || threshold > MOORECHIP_MAX_TRIGGER_MAG)
		return -EINVAL;

	moorechip->digital_trigger_threshold = threshold;

	return count;
}

static ssize_t get_digital_trigger_threshold(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", moorechip->digital_trigger_threshold);
}
static DEVICE_ATTR(digital_trigger_threshold, 0644, get_digital_trigger_threshold, set_digital_trigger_threshold);

static ssize_t set_ignore_mask(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	if (kstrtou32(buf, 16, &moorechip->ignore_mask))
		return -EINVAL;

	return count;
}

static ssize_t get_ignore_mask(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%x\n", moorechip->ignore_mask);
}
static DEVICE_ATTR(ignore_mask, 0644, get_ignore_mask, set_ignore_mask);

static ssize_t get_firmware_version(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%s\n", moorechip->firmware_version);
}
static DEVICE_ATTR(firmware_version, 0444, get_firmware_version, NULL);

static const struct {
	const char *name;
	u32 code;
} moorechip_function_map[] = {
	{ "none",   KEY_RESERVED },
	{ "home",   KEY_HOME },
	{ "select", BTN_SELECT },
	{ "start",  BTN_START },
	{ "back",   KEY_BACK },
	{ "a",      BTN_SOUTH },
	{ "b",      BTN_EAST },
	{ "x",      BTN_WEST },
	{ "y",      BTN_NORTH },
	{ "l1",     BTN_TL },
	{ "l2",     BTN_TL2 },
	{ "l3",     BTN_THUMBL },
	{ "r1",     BTN_TR },
	{ "r2",     BTN_TR2 },
	{ "r3",     BTN_THUMBR },
	{ "down",   BTN_DPAD_DOWN },
	{ "up",     BTN_DPAD_UP },
	{ "left",   BTN_DPAD_LEFT },
	{ "right",  BTN_DPAD_RIGHT },

	// Additional mappable options
	{ "c",               BTN_C },
	{ "z",               BTN_Z },
	{ "mode",            BTN_MODE },
	{ "assist",          KEY_ASSISTANT },
	{ "app_switch",      KEY_APPSELECT },
	{ "dnd",             KEY_DO_NOT_DISTURB },
	{ "brightness_down", KEY_BRIGHTNESSDOWN },
	{ "brightness_up",   KEY_BRIGHTNESSUP },
	{ "volume_down",     KEY_VOLUMEDOWN },
	{ "volume_up",       KEY_VOLUMEUP },
	{ "screenshot",      KEY_SYSRQ },
	{ "power",           KEY_POWER },
};

static ssize_t moorechip_set_function(const char *buf, size_t count, u32 *code)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(moorechip_function_map); i++) {
		if (sysfs_streq(moorechip_function_map[i].name, buf)) {
			*code = moorechip_function_map[i].code;
			return count;
		}
	}

	return -EINVAL;
}

static ssize_t moorechip_get_function(char *buf, u32 code)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(moorechip_function_map); i++) {
		if (moorechip_function_map[i].code == code)
			return sysfs_emit(buf, "%s\n", moorechip_function_map[i].name);
	}

	return -EINVAL;
}

static ssize_t set_m0_function(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	return moorechip_set_function(buf, count, &moorechip->m0_code);
}

static ssize_t get_m0_function(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	return moorechip_get_function(buf, moorechip->m0_code);
}
static DEVICE_ATTR(m0_function, 0644, get_m0_function, set_m0_function);

static ssize_t set_m1_function(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	return moorechip_set_function(buf, count, &moorechip->m1_code);
}

static ssize_t get_m1_function(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);

	return moorechip_get_function(buf, moorechip->m1_code);
}
static DEVICE_ATTR(m1_function, 0644, get_m1_function, set_m1_function);

static ssize_t set_left_stick_axis_swap(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&moorechip->lock);
	ret = moorechip_set_left_stick_axis_swap(moorechip, enable);
	mutex_unlock(&moorechip->lock);
	if (ret)
		return ret;

	return count;
}
static DEVICE_ATTR(left_stick_axis_swap, 0200, NULL, set_left_stick_axis_swap);

static struct attribute *moorechip_attrs[] = {
	&dev_attr_calibration.attr,
	&dev_attr_raw.attr,
	&dev_attr_layout.attr,
	&dev_attr_triggers.attr,
	&dev_attr_digital_trigger_threshold.attr,
	&dev_attr_ignore_mask.attr,
	&dev_attr_firmware_version.attr,
	&dev_attr_m0_function.attr,
	&dev_attr_m1_function.attr,
	&dev_attr_left_stick_axis_swap.attr,
	NULL
};

static umode_t moorechip_attr_is_visible(struct kobject *kobj,
					 struct attribute *attr, int n)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(kobj_to_dev(kobj));

	if (attr == &dev_attr_m0_function.attr && !moorechip->m0_key)
		return 0;
	if (attr == &dev_attr_m1_function.attr && !moorechip->m1_key)
		return 0;

	return attr->mode;
}

static const struct attribute_group moorechip_attr_group = {
	.attrs = moorechip_attrs,
	.is_visible = moorechip_attr_is_visible,
};

static const struct attribute_group *moorechip_attr_groups[] = {
	&moorechip_attr_group,
	NULL
};

static void moorechip_set_default_calib(struct moorechip_driver *moorechip)
{
	static const struct moorechip_abs_calib stick = {
		.min = -1350,
		.max = 1350,
		.center = 0,
		.deadzone = 0,
	};
	/* Rest at 1900, fully pressed at 0: see moorechip_map_trigger_val(). */
	static const struct moorechip_trigger_calib trigger = {
		.min = 0,
		.max = 1900,
	};

	moorechip->calib_stick_left.x = stick;
	moorechip->calib_stick_left.y = stick;
	moorechip->calib_stick_right.x = stick;
	moorechip->calib_stick_right.y = stick;
	moorechip->calib_trigger_left = trigger;
	moorechip->calib_trigger_right = trigger;
}

/*
 * Default calibration: built-in values, overridden per field by the device
 * tree. A calibration written to the "calibration" sysfs node (restored by
 * the HAL at boot) replaces all of it.
 */
static void moorechip_read_calib_dt(struct moorechip_driver *moorechip)
{
	struct device *dev = &moorechip->serdev->dev;
	struct device_node *np = dev->of_node;

	moorechip_set_default_calib(moorechip);

	of_property_read_s32(np, "moorechip,stick-left-x-min", &moorechip->calib_stick_left.x.min);
	of_property_read_s32(np, "moorechip,stick-left-x-max", &moorechip->calib_stick_left.x.max);
	of_property_read_s32(np, "moorechip,stick-left-x-center", &moorechip->calib_stick_left.x.center);
	of_property_read_s32(np, "moorechip,stick-left-x-deadzone", &moorechip->calib_stick_left.x.deadzone);
	of_property_read_s32(np, "moorechip,stick-left-y-min", &moorechip->calib_stick_left.y.min);
	of_property_read_s32(np, "moorechip,stick-left-y-max", &moorechip->calib_stick_left.y.max);
	of_property_read_s32(np, "moorechip,stick-left-y-center", &moorechip->calib_stick_left.y.center);
	of_property_read_s32(np, "moorechip,stick-left-y-deadzone", &moorechip->calib_stick_left.y.deadzone);
	of_property_read_s32(np, "moorechip,stick-right-x-min", &moorechip->calib_stick_right.x.min);
	of_property_read_s32(np, "moorechip,stick-right-x-max", &moorechip->calib_stick_right.x.max);
	of_property_read_s32(np, "moorechip,stick-right-x-center", &moorechip->calib_stick_right.x.center);
	of_property_read_s32(np, "moorechip,stick-right-x-deadzone", &moorechip->calib_stick_right.x.deadzone);
	of_property_read_s32(np, "moorechip,stick-right-y-min", &moorechip->calib_stick_right.y.min);
	of_property_read_s32(np, "moorechip,stick-right-y-max", &moorechip->calib_stick_right.y.max);
	of_property_read_s32(np, "moorechip,stick-right-y-center", &moorechip->calib_stick_right.y.center);
	of_property_read_s32(np, "moorechip,stick-right-y-deadzone", &moorechip->calib_stick_right.y.deadzone);
	of_property_read_s32(np, "moorechip,trigger-left-min", &moorechip->calib_trigger_left.min);
	of_property_read_s32(np, "moorechip,trigger-left-max", &moorechip->calib_trigger_left.max);
	of_property_read_s32(np, "moorechip,trigger-right-min", &moorechip->calib_trigger_right.min);
	of_property_read_s32(np, "moorechip,trigger-right-max", &moorechip->calib_trigger_right.max);

	if (!moorechip_stick_calib_valid(&moorechip->calib_stick_left) ||
	    !moorechip_stick_calib_valid(&moorechip->calib_stick_right) ||
	    !moorechip_trigger_calib_valid(&moorechip->calib_trigger_left) ||
	    !moorechip_trigger_calib_valid(&moorechip->calib_trigger_right)) {
		dev_warn(dev, "Invalid calibration in the device tree, using the built-in defaults\n");
		moorechip_set_default_calib(moorechip);
	}
}

/* Optional M0/M1 key: *@key is left NULL if the device tree has none. */
static int moorechip_get_m_key(struct device *dev, const char *con_id,
			       struct gpio_desc **key, int *irq)
{
	struct gpio_desc *desc;
	int ret;

	*key = NULL;

	desc = devm_gpiod_get_optional(dev, con_id, GPIOD_IN);
	if (IS_ERR(desc))
		return dev_err_probe(dev, PTR_ERR(desc), "failed to get %s\n",
				     con_id);
	if (!desc)
		return 0;

	ret = gpiod_to_irq(desc);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "Unable to get irq number for %s\n", con_id);

	*key = desc;
	*irq = ret;
	return 0;
}

static int moorechip_request_m_key_irq(struct moorechip_driver *moorechip,
				       struct gpio_desc *key, int irq,
				       const char *name)
{
	struct device *dev = &moorechip->serdev->dev;
	int ret;

	if (!key)
		return 0;

	ret = devm_request_threaded_irq(dev, irq, NULL, moorechip_gpio_isr,
		IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
		name, moorechip);
	if (ret < 0)
		dev_err(dev, "Unable to claim %s irq: %d\n", name, ret);

	return ret;
}

static void moorechip_destroy_wq(void *data)
{
	destroy_workqueue(data);
}

static int moorechip_joystick_probe(struct serdev_device *serdev)
{
	struct moorechip_driver *moorechip;
	struct device *dev = &serdev->dev;
	struct drm_panel *panel, *panel_sec;
	struct device *joystick;
	unsigned long flags;
	int ret = 0;

	moorechip = devm_kzalloc(dev, sizeof(*moorechip), GFP_KERNEL);
	if (!moorechip)
		return -ENOMEM;

	moorechip->serdev = serdev;
	mutex_init(&moorechip->lock);
	spin_lock_init(&moorechip->power_state_lock);
	INIT_WORK(&moorechip->power_work, moorechip_power_work);
	INIT_WORK(&moorechip->fw_work, moorechip_fw_work);
	moorechip->panel_on[0] = true;
	moorechip->panel_on[1] = false;
	moorechip->fw_recheck = true;
	moorechip->seq = 0;
	memset(&moorechip->last_keys, 0, sizeof(moorechip->last_keys));
	moorechip->last_keys_valid = false;
	moorechip_read_calib_dt(moorechip);
	moorechip->trigger_mode = MOORECHIP_TRIGGER_MODE_BOTH;
	moorechip->digital_trigger_threshold = MOORECHIP_MAX_TRIGGER_MAG / 2;
	moorechip->ignore_mask = 0;
	moorechip->fw = NULL;
	moorechip->m0_code = BTN_C;
	moorechip->m1_code = BTN_Z;

	if (of_property_read_bool(dev->of_node, "moorechip,layout-xbox")) {
		moorechip->layout_xbox = true;
	} else if (of_property_read_bool(dev->of_node, "moorechip,layout-nintendo")) {
		moorechip->layout_xbox = false;
	} else {
		dev_err(dev, "Layout not defined!\n");
		return -EINVAL;
	}

	/*
	 * Do everything that can defer probing before the input device is
	 * created, so that a deferred probe does not register and unregister
	 * an input device every time.
	 */
	moorechip->vdd_reg = devm_regulator_get(dev, "vdd");
	if (IS_ERR(moorechip->vdd_reg))
		return dev_err_probe(dev, PTR_ERR(moorechip->vdd_reg),
				     "Failed to get joystick vdd regulator\n");

	moorechip->levelshifter_reg = devm_regulator_get(dev, "levelshifter");
	if (IS_ERR(moorechip->levelshifter_reg))
		return dev_err_probe(dev, PTR_ERR(moorechip->levelshifter_reg),
				     "Failed to get joystick levelshifter regulator\n");

	moorechip->boot_gpio = of_get_named_gpio(dev->of_node, "moorechip,boot-gpio", 0);
	if (moorechip->boot_gpio == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (moorechip->boot_gpio >= 0) {
		ret = devm_gpio_request(dev, moorechip->boot_gpio, "joystick-boot");
		if (ret) {
			dev_err(dev, "Failed to request gpio joystick-boot\n");
			return ret;
		}
	}

	moorechip->reset_gpio = of_get_named_gpio(dev->of_node, "moorechip,reset-gpio", 0);
	if (moorechip->reset_gpio == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (moorechip->reset_gpio >= 0) {
		ret = devm_gpio_request(dev, moorechip->reset_gpio, "joystick-reset");
		if (ret) {
			dev_err(dev, "Failed to request gpio joystick-reset\n");
			return ret;
		}
	}

	ret = moorechip_find_panel(moorechip, "panel", true, &panel);
	if (ret)
		return ret;

	ret = moorechip_find_panel(moorechip, "secondary-panel", false,
				   &panel_sec);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_warn(dev, "Secondary panel unavailable, continuing primary-only: %d\n",
			 ret);

	ret = moorechip_get_m_key(dev, "m0_key", &moorechip->m0_key,
				  &moorechip->m0_irq);
	if (ret)
		return ret;

	ret = moorechip_get_m_key(dev, "m1_key", &moorechip->m1_key,
				  &moorechip->m1_irq);
	if (ret)
		return ret;

	serdev_device_set_drvdata(serdev, moorechip);
	serdev_device_set_client_ops(serdev, &moorechip_joystick_ops);
	moorechip->input = NULL;

	/*
	 * Freed by devres after remove() has cancelled the work items, and
	 * after the input device is gone.
	 */
	moorechip->wq = alloc_ordered_workqueue("moorechip-joystick", 0);
	if (!moorechip->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, moorechip_destroy_wq, moorechip->wq);
	if (ret)
		return ret;

	/*
	 * Register the input device before requesting the M0/M1 IRQs: devres
	 * releases in reverse order, so the IRQs are freed (and their handler
	 * synchronised) before the input device goes away on unbind.
	 */
	ret = moorechip_joystick_register_input(moorechip);
	if (ret)
		return ret;

	ret = moorechip_request_m_key_irq(moorechip, moorechip->m0_key,
					  moorechip->m0_irq, "m0_key");
	if (ret)
		return ret;

	ret = moorechip_request_m_key_irq(moorechip, moorechip->m1_key,
					  moorechip->m1_irq, "m1_key");
	if (ret)
		return ret;

#if (KERNEL_VERSION(6, 3, 0) <= LINUX_VERSION_CODE)
	moorechip->class = class_create("moorechip-joystick");
#else
	moorechip->class = class_create(THIS_MODULE, "moorechip-joystick");
#endif
	if (IS_ERR(moorechip->class)) {
		ret = PTR_ERR(moorechip->class);
		moorechip->class = NULL;
		return ret;
	}

	/*
	 * Create the attributes together with the device so they exist when
	 * the KOBJ_ADD uevent is sent; ueventd applies the sysfs permissions
	 * from ueventd.rc at that point.
	 */
	joystick = device_create_with_groups(moorechip->class, NULL, 0,
					     moorechip, moorechip_attr_groups,
					     "joystick");
	if (IS_ERR(joystick)) {
		ret = PTR_ERR(joystick);
		goto err_destroy_class;
	}

	/*
	 * On failure the primary notifier may already have been live and
	 * queued power_work (which may have powered the MCU up), so take the
	 * full teardown path.
	 */
	ret = moorechip_register_panel_notifier(moorechip, panel, panel_sec);
	if (ret)
		goto err_stop_power_work;

	spin_lock_irqsave(&moorechip->power_state_lock, flags);
	if (!moorechip->panel_event_seen[1])
		moorechip->panel_on[1] = !!moorechip->notifier_cookie_sec;
	spin_unlock_irqrestore(&moorechip->power_state_lock, flags);

	mutex_lock(&moorechip->lock);
	ret = moorechip_apply_power_state_locked(moorechip);
	mutex_unlock(&moorechip->lock);
	if (ret)
		goto err_stop_power_work;

	return 0;

err_stop_power_work:
	moorechip_stop_power_work(moorechip);
	device_destroy(moorechip->class, 0);
err_destroy_class:
	class_destroy(moorechip->class);
	moorechip->class = NULL;
	return ret;
}

static void moorechip_joystick_remove(struct serdev_device *serdev)
{
	struct moorechip_driver *moorechip = serdev_device_get_drvdata(serdev);

	moorechip_stop_power_work(moorechip);

	if (moorechip->class) {
		device_destroy(moorechip->class, 0);
		class_destroy(moorechip->class);
	}
}

static int __maybe_unused moorechip_joystick_suspend(struct device *dev)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&moorechip->power_state_lock, flags);
	moorechip->system_suspended = true;
	spin_unlock_irqrestore(&moorechip->power_state_lock, flags);

	cancel_work_sync(&moorechip->power_work);

	mutex_lock(&moorechip->lock);
	moorechip_joystick_power_off_locked(moorechip);
	mutex_unlock(&moorechip->lock);

	return 0;
}

static int __maybe_unused moorechip_joystick_resume(struct device *dev)
{
	struct moorechip_driver *moorechip = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&moorechip->power_state_lock, flags);
	moorechip->system_suspended = false;
	if (!moorechip->stopping)
		queue_work(moorechip->wq, &moorechip->power_work);
	spin_unlock_irqrestore(&moorechip->power_state_lock, flags);

	return 0;
}

#ifdef CONFIG_OF
static const struct of_device_id moorechip_joystick_of_match[] = {
	{ .compatible = "moorechip,joystick" },
	{},
};
MODULE_DEVICE_TABLE(of, moorechip_joystick_of_match);
#endif

static const struct dev_pm_ops moorechip_joystick_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(moorechip_joystick_suspend, moorechip_joystick_resume)
};

static struct serdev_device_driver moorechip_joystick_driver = {
	.probe = moorechip_joystick_probe,
	.remove = moorechip_joystick_remove,
	.driver = {
		.name = "moorechip-joystick",
		.of_match_table = of_match_ptr(moorechip_joystick_of_match),
		.pm = &moorechip_joystick_pm_ops,
	},
};

static int __init moorechip_joystick_init(void)
{
	return serdev_device_driver_register(&moorechip_joystick_driver);
}

static void __exit moorechip_joystick_deinit(void)
{
	serdev_device_driver_unregister(&moorechip_joystick_driver);
}

module_init(moorechip_joystick_init);
module_exit(moorechip_joystick_deinit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Balázs Triszka <info@balika011.hu>");
MODULE_DESCRIPTION("Driver for Moorechip controller over UART");
