#include <linux/device.h>
#include <linux/irq.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/hrtimer.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <linux/completion.h>
#include <linux/timer.h>
#include <linux/pm_wakeup.h>
#include <dt-bindings/interrupt-controller/arm-gic.h>
#include <linux/of_irq.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>
#include <linux/led-class-multicolor.h>
#include <linux/soc/qcom/panel_event_notifier.h>
#include <linux/version.h>
#include <linux/workqueue.h>

#define HTR3212_SHUTDOWN	0x00
#define 	HTR3212_SHUTDOWN_OFF		0
#define 	HTR3212_SHUTDOWN_ON			1
#define HTR3212_PWM(idx)	(0x0D + idx)
#define HTR3212_PWM_UPDATE	0x25
#define HTR3212_CTRL(idx)	(0x32 + idx)
#define 	HTR3212_CTRL_LED_OFF		0
#define 	HTR3212_CTRL_LED_ON			1
#define 	HTR3212_CTRL_CURRENT_MAX	(0 << 1)
#define 	HTR3212_CTRL_CURRENT_HALF	(1 << 1)
#define 	HTR3212_CTRL_CURRENT_THIRD	(2 << 1)
#define 	HTR3212_CTRL_CURRENT_FORTH	(3 << 1)
#define HTR3212_GLOBAL_CTRL 0x4A
#define 	HTR3212_GLOBAL_CTRL_ENABLE	0
#define 	HTR3212_GLOBAL_CTRL_DISABLE	1
#define HTR3212_OUT_FREQ 	0x4B
#define 	HTR3212_OUT_FREQ_3KHZ 		0
#define 	HTR3212_OUT_FREQ_22KHZ 		1
#define HTR3212_RESET	 	0x4F

#define HTR3212_NUM_CHANNELS	12

/* How long all LEDs stay dark before the chip's supply is released. */
#define HTR3212_POWER_OFF_DELAY_MS	1000

#define HTR3212_DRV_NAME "HTR3212"

/*
 * The HTR3212 register map is that of the IS31FL3236 / SN3236 family with
 * the 12 outputs at OUT13..OUT24 (SHUTDOWN 0x00, PWM update 0x25, global
 * control 0x4A, output frequency 0x4B, reset 0x4F). Those parts advance the
 * register address after each data byte of a write, so an LED's consecutive
 * PWM registers can be written in one transfer. There is no HTR3212 datasheet
 * to confirm it: if the stick colours come out wrong, turn this off.
 */
static bool burst_write = true;
module_param(burst_write, bool, 0644);
MODULE_PARM_DESC(burst_write,
		 "Write an LED's consecutive registers in one auto-increment I2C transfer");

struct htr3212_status;

struct htr3212_led_group {
	struct htr3212_status *htr3212;
	struct led_classdev_mc mcled_cdev;
	/* The sub-LED channels are consecutive, in subled_info order. */
	bool consecutive;
};

struct htr3212_status {
	struct i2c_client *client;
	struct regulator *vdd_reg;
	int group_count;
	struct htr3212_led_group *led_groups;
	void *notifier_cookie;
	void *notifier_cookie_sec;
	struct mutex lock;
	bool panel_on[2];
	/* Whether the chip is (to be) in software shutdown. */
	bool shutdown;
	/* Whether this driver holds an enable on vdd_reg. */
	bool vdd_enabled;
	/* No hardware access: probe not done, system suspend or removal. */
	bool hw_blocked;
	/* Channels with a non-zero PWM value. */
	u16 lit_channels;
	/* Releases vdd_reg once all LEDs have been dark for a while. */
	struct delayed_work power_off_work;
};

static int htr3212_write_buf(struct i2c_client *client, u8 *buf, u16 len)
{
	int ret = 0;
	struct i2c_msg msgs;

	memset(&msgs, 0, sizeof(struct i2c_msg));
	msgs.addr = client->addr;
	msgs.flags = 0;
	msgs.buf = buf;
	msgs.len = len;

	ret = i2c_transfer(client->adapter, &msgs, 1);
	if (ret != 1) {
		if (ret >= 0)
			ret = -EIO;
		dev_err(&client->dev, "i2c_transfer(write) fail %d\n", ret);
		return ret;
	}

	return 0;
}

static int htr3212_write_reg(struct i2c_client *client, u8 addr, u8 value)
{
	u8 buf[] = {addr, value};

	return htr3212_write_buf(client, buf, sizeof(buf));
}

static bool htr3212_channels_consecutive(const struct led_classdev_mc *mcled_cdev)
{
	unsigned int i;

	if (mcled_cdev->num_colors < 2)
		return false;

	for (i = 1; i < mcled_cdev->num_colors; i++) {
		if (mcled_cdev->subled_info[i].channel !=
		    mcled_cdev->subled_info[0].channel + i)
			return false;
	}

	return true;
}

/*
 * Writes values[i] to register base + channel of each sub-LED of the group:
 * in one auto-increment burst when the channels are consecutive, else one
 * register at a time.
 */
static int htr3212_write_group_regs(struct htr3212_status *htr3212,
				    struct htr3212_led_group *group, u8 base,
				    const u8 *values)
{
	struct led_classdev_mc *mcled_cdev = &group->mcled_cdev;
	struct mc_subled *subled_info = mcled_cdev->subled_info;
	u8 buf[1 + HTR3212_NUM_CHANNELS];
	unsigned int i;
	int ret;

	if (group->consecutive && READ_ONCE(burst_write)) {
		buf[0] = base + subled_info[0].channel;
		memcpy(&buf[1], values, mcled_cdev->num_colors);
		return htr3212_write_buf(htr3212->client, buf,
					 1 + mcled_cdev->num_colors);
	}

	for (i = 0; i < mcled_cdev->num_colors; i++) {
		ret = htr3212_write_reg(htr3212->client,
					base + subled_info[i].channel,
					values[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int htr3212_write_group_pwm(struct htr3212_status *htr3212,
				   struct htr3212_led_group *group)
{
	struct led_classdev_mc *mcled_cdev = &group->mcled_cdev;
	u8 pwm[HTR3212_NUM_CHANNELS];
	unsigned int i;

	for (i = 0; i < mcled_cdev->num_colors; i++)
		pwm[i] = mcled_cdev->subled_info[i].brightness;

	return htr3212_write_group_regs(htr3212, group, HTR3212_PWM(0), pwm);
}

/* Program the chip from its power-on defaults to the current state. */
static void htr3212_hw_init_locked(struct htr3212_status *htr3212)
{
	struct i2c_client *client = htr3212->client;
	u8 ctrl[HTR3212_NUM_CHANNELS];
	int i;

	memset(ctrl, HTR3212_CTRL_LED_ON | HTR3212_CTRL_CURRENT_MAX,
	       sizeof(ctrl));

	htr3212_write_reg(client, HTR3212_GLOBAL_CTRL,
			  HTR3212_GLOBAL_CTRL_ENABLE);
	htr3212_write_reg(client, HTR3212_OUT_FREQ, HTR3212_OUT_FREQ_22KHZ);

	for (i = 0; i < htr3212->group_count; i++) {
		struct htr3212_led_group *group = &htr3212->led_groups[i];

		htr3212_write_group_regs(htr3212, group, HTR3212_CTRL(0), ctrl);
		htr3212_write_group_pwm(htr3212, group);
	}

	htr3212_write_reg(client, HTR3212_PWM_UPDATE, 0x00);
	htr3212_write_reg(client, HTR3212_SHUTDOWN,
			  htr3212->shutdown ? HTR3212_SHUTDOWN_OFF :
					      HTR3212_SHUTDOWN_ON);
}

static int htr3212_power_on_locked(struct htr3212_status *htr3212)
{
	int rc;

	if (htr3212->vdd_enabled)
		return 0;

	rc = regulator_enable(htr3212->vdd_reg);
	if (rc) {
		dev_err(&htr3212->client->dev,
			"Failed to enable vdd regulator: %d\n", rc);
		return rc;
	}
	htr3212->vdd_enabled = true;

	msleep(20);
	htr3212_hw_init_locked(htr3212);

	return 0;
}

static void htr3212_power_off_locked(struct htr3212_status *htr3212)
{
	if (!htr3212->vdd_enabled)
		return;

	regulator_disable(htr3212->vdd_reg);
	htr3212->vdd_enabled = false;
}

/*
 * Brings the chip to the state its LEDs and panels ask for: running while
 * an LED is lit and a linked panel is on, in software shutdown otherwise.
 * Once all of its LEDs are dark the supply is released too, after a grace
 * period so that patterns and fades passing through dark don't cycle it:
 * the supply only switches on the all dark <-> some lit transitions.
 */
static int htr3212_apply_state_locked(struct htr3212_status *htr3212)
{
	bool lit = htr3212->lit_channels != 0;
	bool shutdown = !lit ||
			(!htr3212->panel_on[0] && !htr3212->panel_on[1]);
	int rc = 0;

	if (htr3212->hw_blocked) {
		htr3212->shutdown = shutdown;
		return 0;
	}

	if (lit) {
		cancel_delayed_work(&htr3212->power_off_work);
		if (!htr3212->vdd_enabled) {
			/* Programs the current PWM values and shutdown state. */
			htr3212->shutdown = shutdown;
			return htr3212_power_on_locked(htr3212);
		}
	}

	if (htr3212->vdd_enabled && htr3212->shutdown != shutdown)
		rc = htr3212_write_reg(htr3212->client, HTR3212_SHUTDOWN,
				       shutdown ? HTR3212_SHUTDOWN_OFF :
						  HTR3212_SHUTDOWN_ON);
	htr3212->shutdown = shutdown;

	if (!lit && htr3212->vdd_enabled)
		queue_delayed_work(system_power_efficient_wq,
				   &htr3212->power_off_work,
				   msecs_to_jiffies(HTR3212_POWER_OFF_DELAY_MS));

	return rc;
}

static void htr3212_power_off_work(struct work_struct *work)
{
	struct htr3212_status *htr3212 =
		container_of(to_delayed_work(work), struct htr3212_status,
			     power_off_work);

	mutex_lock(&htr3212->lock);
	/* The chip is already in software shutdown. */
	if (!htr3212->lit_channels)
		htr3212_power_off_locked(htr3212);
	mutex_unlock(&htr3212->lock);
}

static int htr3212_brightness_set(struct led_classdev *cdev,
				  enum led_brightness brightness)
{
	struct led_classdev_mc *mcled_cdev = lcdev_to_mccdev(cdev);
	struct htr3212_led_group *group =
		container_of(mcled_cdev, struct htr3212_led_group, mcled_cdev);
	struct htr3212_status *htr3212 = group->htr3212;
	unsigned int i;
	int ret = 0;

	mutex_lock(&htr3212->lock);
	led_mc_calc_color_components(mcled_cdev, brightness);

	for (i = 0; i < mcled_cdev->num_colors; i++) {
		struct mc_subled *subled_info = &mcled_cdev->subled_info[i];

		if (subled_info->brightness)
			htr3212->lit_channels |= BIT(subled_info->channel);
		else
			htr3212->lit_channels &= ~BIT(subled_info->channel);
	}

	/*
	 * Powered down: the new values are applied by the next power on.
	 * Zeros are written too, as the chip can leave software shutdown
	 * again before its supply goes.
	 */
	if (htr3212->vdd_enabled) {
		ret = htr3212_write_group_pwm(htr3212, group);
		if (!ret)
			ret = htr3212_write_reg(htr3212->client,
						HTR3212_PWM_UPDATE, 0x00);
		if (ret)
			goto out;
	}

	ret = htr3212_apply_state_locked(htr3212);
out:
	mutex_unlock(&htr3212->lock);

	return ret;
}

static void htr3212_panel_event_notifier_callback(
	enum panel_event_notifier_tag tag,
	struct panel_event_notification *notification, void *data)
{
	struct htr3212_status *htr3212 = data;
	int panel_idx;

	if (!notification) {
		dev_err(&htr3212->client->dev, "Invalid panel notification\n");
		return;
	}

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

	dev_dbg(&htr3212->client->dev, "panel event received, type: %d\n", notification->notif_type);
	mutex_lock(&htr3212->lock);
	switch (notification->notif_type) {
	case DRM_PANEL_EVENT_BLANK:
	case DRM_PANEL_EVENT_BLANK_LP:
		htr3212->panel_on[panel_idx] = false;
		htr3212_apply_state_locked(htr3212);
		break;
	case DRM_PANEL_EVENT_UNBLANK:
		htr3212->panel_on[panel_idx] = true;
		htr3212_apply_state_locked(htr3212);
		break;
	default:
		dev_dbg(&htr3212->client->dev, "Ignore panel event: %d\n", notification->notif_type);
		break;
	}
	mutex_unlock(&htr3212->lock);
}

static void htr3212_unregister_panel_notifiers(struct htr3212_status *htr3212)
{
	if (htr3212->notifier_cookie_sec) {
		panel_event_notifier_unregister(htr3212->notifier_cookie_sec);
		htr3212->notifier_cookie_sec = NULL;
	}

	if (htr3212->notifier_cookie) {
		panel_event_notifier_unregister(htr3212->notifier_cookie);
		htr3212->notifier_cookie = NULL;
	}
}

static enum panel_event_notifier_client htr3212_secondary_client(
		enum panel_event_notifier_client primary_client)
{
	switch (primary_client) {
	case PANEL_EVENT_NOTIFIER_CLIENT_LIGHTS_LEFT:
		return PANEL_EVENT_NOTIFIER_CLIENT_LIGHTS_LEFT_SEC;
	case PANEL_EVENT_NOTIFIER_CLIENT_LIGHTS_RIGHT:
		return PANEL_EVENT_NOTIFIER_CLIENT_LIGHTS_RIGHT_SEC;
	default:
		return PANEL_EVENT_NOTIFIER_CLIENT_MAX;
	}
}

static int htr3212_register_panel_notifier(struct htr3212_status *htr3212)
{
	struct device_node *np = htr3212->client->dev.of_node;
	struct device_node *pnode;
	struct drm_panel *panel = NULL;
	void *cookie = NULL;
	enum panel_event_notifier_client primary_client;
	enum panel_event_notifier_client secondary_client;
	int i, count, rc;

	count = of_count_phandle_with_args(np, "panel", NULL);
	if (count <= 0)
		return 0;

	for (i = 0; i < count; i++) {
		pnode = of_parse_phandle(np, "panel", i);
		if (!pnode)
			return -ENODEV;

		panel = of_drm_find_panel(pnode);
		of_node_put(pnode);
		if (!IS_ERR(panel)) {
			break;
		}
	}

	if (!panel || IS_ERR(panel)) {
		rc = PTR_ERR(panel);
		if (rc != -EPROBE_DEFER)
			dev_err(&htr3212->client->dev, "failed to find active panel, rc=%d\n", rc);

		return rc;
	}

	primary_client = PANEL_EVENT_NOTIFIER_CLIENT_LIGHTS_LEFT;
	cookie = panel_event_notifier_register(
		PANEL_EVENT_NOTIFICATION_PRIMARY,
		primary_client, panel,
		htr3212_panel_event_notifier_callback, (void *)htr3212);

	if (IS_ERR(cookie) && PTR_ERR(cookie) == -EEXIST) {
		primary_client = PANEL_EVENT_NOTIFIER_CLIENT_LIGHTS_RIGHT;
		cookie = panel_event_notifier_register(
			PANEL_EVENT_NOTIFICATION_PRIMARY,
			primary_client, panel,
			htr3212_panel_event_notifier_callback, (void *)htr3212);
	}

	if (IS_ERR(cookie)) {
		rc = PTR_ERR(cookie);
		dev_err(&htr3212->client->dev, "failed to register panel event notifier, rc=%d\n", rc);
		return rc;
	}

	dev_dbg(&htr3212->client->dev, "register panel notifier successfully\n");
	htr3212->notifier_cookie = cookie;

	pnode = of_parse_phandle(np, "secondary-panel", 0);
	if (!pnode)
		return 0;

	panel = of_drm_find_panel(pnode);
	of_node_put(pnode);
	if (IS_ERR(panel)) {
		rc = PTR_ERR(panel);
		dev_warn(&htr3212->client->dev,
			 "Secondary panel notifier unavailable, continuing primary-only: %d\n",
			 rc);
		return 0;
	}

	secondary_client = htr3212_secondary_client(primary_client);
	if (secondary_client == PANEL_EVENT_NOTIFIER_CLIENT_MAX) {
		dev_err(&htr3212->client->dev,
			"invalid secondary panel notifier client\n");
		return 0;
	}

	cookie = panel_event_notifier_register(
		PANEL_EVENT_NOTIFICATION_SECONDARY,
		secondary_client, panel,
		htr3212_panel_event_notifier_callback, (void *)htr3212);
	if (IS_ERR(cookie)) {
		rc = PTR_ERR(cookie);
		dev_warn(&htr3212->client->dev,
			 "Secondary panel notifier unavailable, continuing primary-only: %d\n",
			 rc);
		return 0;
	}

	htr3212->notifier_cookie_sec = cookie;
	return 0;
}

#if (KERNEL_VERSION(6, 3, 0) <= LINUX_VERSION_CODE)
static int htr3212_probe(struct i2c_client *client)
#else
static int htr3212_probe(struct i2c_client *client, const struct i2c_device_id *idp)
#endif
{
	int rc = 0, group_count = 0, group_idx = 0;
	struct htr3212_status *htr3212;
	struct fwnode_handle *child = NULL, *led_node = NULL;
	struct led_init_data init_data = {};

	htr3212 = devm_kzalloc(&client->dev, sizeof(*htr3212), GFP_KERNEL);
	if (!htr3212)
		return -ENOMEM;

	dev_set_drvdata(&client->dev, htr3212);

	htr3212->client = client;
	mutex_init(&htr3212->lock);
	INIT_DELAYED_WORK(&htr3212->power_off_work, htr3212_power_off_work);
	htr3212->panel_on[0] = true;
	htr3212->panel_on[1] = false;
	/* Until the LEDs are registered; all of them start dark. */
	htr3212->hw_blocked = true;
	htr3212->shutdown = true;

	htr3212->vdd_reg = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(htr3212->vdd_reg)) {
		rc = PTR_ERR(htr3212->vdd_reg);
		dev_err(&client->dev, "Failed to get vdd regulator\n");
		return rc;
	}

	if (htr3212_register_panel_notifier(htr3212) == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	htr3212->panel_on[1] = !!htr3212->notifier_cookie_sec;

	device_for_each_child_node (&client->dev, child)
		++group_count;

	htr3212->led_groups =
		devm_kcalloc(&client->dev, group_count,
			     sizeof(struct htr3212_led_group), GFP_KERNEL);
	if (!htr3212->led_groups) {
		rc = -ENOMEM;
		goto err_unregister;
	}
	htr3212->group_count = group_count;

	device_for_each_child_node (&client->dev, child) {
		struct htr3212_led_group *group =
			&htr3212->led_groups[group_idx];
		struct led_classdev_mc *mcled_cdev = &group->mcled_cdev;
		int led_count = 0, led_idx = 0;

		group->htr3212 = htr3212;

		fwnode_for_each_child_node (child, led_node)
			++led_count;

		if (led_count > HTR3212_NUM_CHANNELS) {
			dev_err(&client->dev, "Too many LEDs in a group: %d\n",
				led_count);
			rc = -EINVAL;
			goto child_out;
		}

		mcled_cdev->num_colors = led_count;
		mcled_cdev->subled_info =
			devm_kcalloc(&client->dev, led_count,
				     sizeof(struct mc_subled), GFP_KERNEL);
		if (!mcled_cdev->subled_info) {
			rc = -ENOMEM;
			goto child_out;
		}

		fwnode_for_each_child_node (child, led_node) {
			struct mc_subled *subled_info =
				&mcled_cdev->subled_info[led_idx];

			rc = fwnode_property_read_u32(led_node, "reg",
						      &subled_info->channel);
			if (rc) {
				dev_err(&client->dev, "Cannot read channel\n");
				goto led_out;
			}
			if (subled_info->channel >= HTR3212_NUM_CHANNELS) {
				dev_err(&client->dev, "Invalid channel %u\n",
					subled_info->channel);
				rc = -EINVAL;
				goto led_out;
			}

			rc = fwnode_property_read_u32(
				led_node, "color", &subled_info->color_index);
			if (rc) {
				dev_err(&client->dev, "Cannot read color\n");
				goto led_out;
			}

			++led_idx;
		};

		group->consecutive = htr3212_channels_consecutive(mcled_cdev);
		mcled_cdev->led_cdev.brightness_set_blocking =
			htr3212_brightness_set;
		init_data.fwnode = child;

		rc = devm_led_classdev_multicolor_register_ext(
			&client->dev, mcled_cdev, &init_data);
		if (rc) {
			dev_err(&client->dev, "led register err: %d\n", rc);
			goto child_out;
		}
		++group_idx;
	};

	/* Powers the chip up only if an LED was lit meanwhile. */
	mutex_lock(&htr3212->lock);
	htr3212->hw_blocked = false;
	rc = htr3212_apply_state_locked(htr3212);
	mutex_unlock(&htr3212->lock);
	if (rc)
		goto err_unregister;

	return 0;

led_out:
	fwnode_handle_put(led_node);
child_out:
	fwnode_handle_put(child);
err_unregister:
	htr3212_unregister_panel_notifiers(htr3212);
	return rc;
}

#if (KERNEL_VERSION(6, 3, 0) <= LINUX_VERSION_CODE)
static void htr3212_remove(struct i2c_client *client)
#else
static int htr3212_remove(struct i2c_client *client)
#endif
{
	struct htr3212_status *htr3212 = dev_get_drvdata(&client->dev);

	htr3212_unregister_panel_notifiers(htr3212);

	mutex_lock(&htr3212->lock);
	/* The LEDs are unregistered after this: leave the hardware alone. */
	htr3212->hw_blocked = true;
	if (htr3212->vdd_enabled)
		htr3212_write_reg(htr3212->client, HTR3212_SHUTDOWN,
				  HTR3212_SHUTDOWN_OFF);
	htr3212_power_off_locked(htr3212);
	mutex_unlock(&htr3212->lock);
	cancel_delayed_work_sync(&htr3212->power_off_work);

#if (KERNEL_VERSION(6, 3, 0) > LINUX_VERSION_CODE)
	return 0;
#endif
}

static int __maybe_unused htr3212_suspend(struct device *dev)
{
	struct htr3212_status *htr3212 = dev_get_drvdata(dev);

	mutex_lock(&htr3212->lock);
	/* LED updates meanwhile are applied on resume. */
	htr3212->hw_blocked = true;
	htr3212_power_off_locked(htr3212);
	mutex_unlock(&htr3212->lock);
	cancel_delayed_work_sync(&htr3212->power_off_work);

	return 0;
}

static int __maybe_unused htr3212_resume(struct device *dev)
{
	struct htr3212_status *htr3212 = dev_get_drvdata(dev);
	int rc;

	/* Powers the chip up only if an LED is lit. */
	mutex_lock(&htr3212->lock);
	htr3212->hw_blocked = false;
	rc = htr3212_apply_state_locked(htr3212);
	mutex_unlock(&htr3212->lock);

	return rc;
}

static const struct of_device_id htr3212_of_match_table[] = {
	{ .compatible = "yongfukang,htr3212", },
	{},
};

static const struct i2c_device_id htr3212_device_id[] = {
	{HTR3212_DRV_NAME, 0},
	{}
};

static const struct dev_pm_ops htr3212_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(htr3212_suspend, htr3212_resume)
};

static struct i2c_driver htr3212_i2c_driver = {
	.driver = {
		.name = HTR3212_DRV_NAME,
		.of_match_table = htr3212_of_match_table,
		.pm = &htr3212_pm_ops,
	},
	.probe = htr3212_probe,
	.remove = htr3212_remove,
	.id_table = htr3212_device_id,
};

static int __init htr3212_driver_init(void)
{
	return i2c_add_driver(&htr3212_i2c_driver);
}

static void __exit htr3212_driver_exit(void)
{
	i2c_del_driver(&htr3212_i2c_driver);
}

module_init(htr3212_driver_init);
module_exit(htr3212_driver_exit);

MODULE_DESCRIPTION("HTR3212 Driver");
MODULE_LICENSE("GPL v2");
