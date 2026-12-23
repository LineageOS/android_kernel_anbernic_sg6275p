#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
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

#define USB_VENDOR_ID_MICROSOFT 0x045e
#define USB_DEVICE_ID_MICROSOFT_XBOX_360_PAD 0x028e

#define ANBERNIC_MAX_STICK_MAG		32767
#define ANBERNIC_MAX_TRIGGER_MAG	255
#define ANBERNIC_STICK_FUZZ		250
#define ANBERNIC_STICK_FLAT		500

#define ANBERNIC_MAGIC 0x3A5A

struct anbernic_req {
	u16 magic;
	u8 unknown[5];

	union {
		u8 data[0x36];
		struct {
			u8 led_mode;
			u8 led_switch;
			u8 led_level;
			u8 led_speed;
			struct {
				u8 r;
				u8 g;
				u8 b;
			} leds[16];
			u8 tag0;
			u8 tag1;
		};
	};

	u16 crc;
	u8 unknown2;
} __packed;

struct anbernic_resp {
	u8 unused[0x20];
	u16 magic;
	union {
		u8 data[0xC];
		struct {
			u16 ly;
			u16 lx;
			u16 ry;
			u16 rx;
			u16 lt;
			u16 rt;
		};
	};
	u16 checksum;
	u8 unknown[0xd];
	u8 mcu_info[3];
} __packed;

enum anbernic_keys {
	ANBERNIC_BTN_UP = (1 << 0),
	ANBERNIC_BTN_DOWN = (1 << 1),
	ANBERNIC_BTN_LEFT = (1 << 2),
	ANBERNIC_BTN_RIGHT = (1 << 3),
	ANBERNIC_BTN_X = (1 << 4),
	ANBERNIC_BTN_Y = (1 << 5),
	ANBERNIC_BTN_A = (1 << 6),
	ANBERNIC_BTN_B = (1 << 7),
	ANBERNIC_BTN_TL = (1 << 8),
	ANBERNIC_BTN_TR = (1 << 9),
	ANBERNIC_BTN_SELECT = (1 << 10),
	ANBERNIC_BTN_START = (1 << 11),
	ANBERNIC_BTN_THUMBL = (1 << 12),
	ANBERNIC_BTN_THUMBR = (1 << 13),
	ANBERNIC_BTN_HOME = (1 << 14),
	ANBERNIC_BTN_BACK = (1 << 15),
	ANBERNIC_LEFT_TRIGGER = (1 << 16),
	ANBERNIC_RIGHT_TRIGGER = (1 << 17),
	ANBERNIC_LEFT_STICK = (1 << 18),
	ANBERNIC_RIGHT_STICK = (1 << 19),
};

enum anbernic_trigger_mode {
	ANBERNIC_TRIGGER_MODE_DIGITAL = (1 << 0),
	ANBERNIC_TRIGGER_MODE_ANALOG = (1 << 1),
	ANBERNIC_TRIGGER_MODE_BOTH = ANBERNIC_TRIGGER_MODE_DIGITAL | ANBERNIC_TRIGGER_MODE_ANALOG
};

struct anbernic_abs_calib {
	int min;
	int max;
	int center;
	int deadzone;
};

struct anbernic_stick_calib {
	struct anbernic_abs_calib x;
	struct anbernic_abs_calib y;
};

struct anbernic_key_data {
	enum anbernic_keys keys;
	u16 left_joystick_x;
	u16 left_joystick_y;
	u16 right_joystick_x;
	u16 right_joystick_y;
};

struct anbernic_driver {
	struct spi_device *spi;
	struct input_dev *input;
	struct regulator *vdd_reg;
	struct regulator *hall_reg;
	bool layout_xbox;
	enum anbernic_trigger_mode trigger_mode;
	u8 seq;
	struct anbernic_key_data last_keys;
	struct anbernic_stick_calib calib_stick_left;
	struct anbernic_stick_calib calib_stick_right;
	struct class *class;
	u32 ignore_mask;
	struct gpio_desc *up_gpio;
	int up_irq;
	struct gpio_desc *down_gpio;
	int down_irq;
	struct gpio_desc *left_gpio;
	int left_irq;
	struct gpio_desc *right_gpio;
	int right_irq;
	struct gpio_desc *x_gpio;
	int x_irq;
	struct gpio_desc *y_gpio;
	int y_irq;
	struct gpio_desc *a_gpio;
	int a_irq;
	struct gpio_desc *b_gpio;
	int b_irq;
	struct gpio_desc *l1_gpio;
	int l1_irq;
	struct gpio_desc *l2_gpio;
	int l2_irq;
	struct gpio_desc *l3_gpio;
	int l3_irq;
	struct gpio_desc *r1_gpio;
	int r1_irq;
	struct gpio_desc *r2_gpio;
	int r2_irq;
	struct gpio_desc *r3_gpio;
	int r3_irq;
	struct gpio_desc *start_gpio;
	int start_irq;
	struct gpio_desc *select_gpio;
	int select_irq;
	struct gpio_desc *home_gpio;
	int home_irq;
	struct gpio_desc *back_gpio;
	int back_irq;
	struct mutex lock;
	spinlock_t power_state_lock;
	void *notifier_cookie;
	void *notifier_cookie_sec;
	bool active;
	bool panel_on[2];
	bool panel_event_seen[2];
	bool system_suspended;
	bool stopping;
	struct work_struct power_work;
};

static const u16 crc16_tab[] = {
	0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
	0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
	0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
	0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
	0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
	0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
	0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
	0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
	0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
	0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
	0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
	0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
	0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
	0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
	0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
	0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
	0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
	0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
	0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
	0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
	0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
	0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
	0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
	0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
	0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
	0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
	0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
	0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
	0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
	0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
	0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
	0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0,
};

static u16 calc_crc16(const void *data, int len)
{
	const u8 *q = data;
	u16 crc = 0;

	while (len-- > 0)
		crc = crc16_tab[(crc >> 8 ^ *q++) & 0xff] ^ (crc << 8);

	return (crc << 8) | (crc >> 8);
}

static u16 calc_sum(const void *data, int len)
{
	const u8 *q = data;
	u16 sum = 0;

	while (len-- > 0)
		sum += *q++;

	return sum;
}

static s32 anbernic_map_stick_val(struct anbernic_abs_calib *cal, s32 val)
{
	s32 center = cal->center;
	s32 min = cal->min;
	s32 max = cal->max;
	s32 dz = cal->deadzone;
	s32 new_val, range;

	if (dz < 0 || min >= center || max <= center)
		return 0;

	if (center - min <= dz || max - center <= dz)
		return 0;

	if (abs(val - center) <= dz)
		return 0;

	/* Saturate over the outermost 10% of travel */
	if (val > center) {
		range = max - center - dz;
		range -= range / 10;
		new_val = (val - center - dz) * ANBERNIC_MAX_STICK_MAG;
		new_val /= range;
	} else {
		range = center - min - dz;
		range -= range / 10;
		new_val = (center - val - dz) * -ANBERNIC_MAX_STICK_MAG;
		new_val /= range;
	}
	new_val = clamp(new_val, (s32)-ANBERNIC_MAX_STICK_MAG, (s32)ANBERNIC_MAX_STICK_MAG);
	return new_val;
}

static void anbernic_poll(struct input_dev *input)
{
	struct anbernic_driver *anbernic = input_get_drvdata(input);
	struct spi_device *spi = anbernic->spi;
	struct anbernic_req req;
	struct anbernic_resp resp;
	struct spi_transfer xfers = {
		.tx_buf		= &req,
		.rx_buf		= &resp,
		.len		= sizeof(req),
	};
	int err;

	if (!anbernic->active)
		return;

	memset(&req, 0, sizeof(req));
	req.magic = ANBERNIC_MAGIC;
	req.unknown[0] = 0x66;
	req.unknown[1] = 0x66;
	req.unknown[3] = 0x0d;
	req.unknown[4] = 0x0a;
	req.tag1 = ++anbernic->seq;
	req.crc = calc_crc16(req.data, sizeof(req.data));

	err = spi_sync_transfer(spi, &xfers, 1);
	if (err) {
		dev_err(&spi->dev,
			"%s: failed to SPI xfers mode: %d\n",
			__func__, err);
		return;
	}

	if (resp.magic != ANBERNIC_MAGIC) {
		dev_err(&spi->dev, "Response magic missmatch!\n");
		return;
	}

	if (resp.checksum != calc_sum(resp.data, sizeof(resp.data))) {
		dev_err(&spi->dev, "Response checksum missmatch!\n");
		return;
	}

	if (!(anbernic->ignore_mask & ANBERNIC_LEFT_STICK)) {
		if (anbernic->last_keys.left_joystick_x != resp.lx)
			input_report_abs(anbernic->input, ABS_X, anbernic_map_stick_val(&anbernic->calib_stick_left.x, resp.lx));
		if (anbernic->last_keys.left_joystick_y != resp.ly)
			input_report_abs(anbernic->input, ABS_Y, anbernic_map_stick_val(&anbernic->calib_stick_left.y, resp.ly));
	}

	if (!(anbernic->ignore_mask & ANBERNIC_RIGHT_STICK)) {
		if (anbernic->last_keys.right_joystick_x != resp.rx)
			input_report_abs(anbernic->input, ABS_RX, anbernic_map_stick_val(&anbernic->calib_stick_right.x, resp.rx));
		if (anbernic->last_keys.right_joystick_y != resp.ry)
			input_report_abs(anbernic->input, ABS_RY, anbernic_map_stick_val(&anbernic->calib_stick_right.y, resp.ry));
	}

	anbernic->last_keys.left_joystick_x = resp.lx;
	anbernic->last_keys.left_joystick_y = resp.ly;
	anbernic->last_keys.right_joystick_x = resp.rx;
	anbernic->last_keys.right_joystick_y = resp.ry;

	input_sync(anbernic->input);
}

static irqreturn_t anbernic_gpio_isr(int irq, void *dev_id)
{
	struct anbernic_driver *anbernic = dev_id;
	struct gpio_desc *gpio;
	u32 code;
	enum anbernic_keys mask;
	bool pressed;

	if (!anbernic->input)
		return IRQ_HANDLED;

	if (irq == anbernic->up_irq) {
		code = BTN_DPAD_UP;
		gpio = anbernic->up_gpio;
		mask = ANBERNIC_BTN_UP;
	} else if (irq == anbernic->down_irq) {
		code = BTN_DPAD_DOWN;
		gpio = anbernic->down_gpio;
		mask = ANBERNIC_BTN_DOWN;
	} else if (irq == anbernic->left_irq) {
		code = BTN_DPAD_LEFT;
		gpio = anbernic->left_gpio;
		mask = ANBERNIC_BTN_LEFT;
	} else if (irq == anbernic->right_irq) {
		code = BTN_DPAD_RIGHT;
		gpio = anbernic->right_gpio;
		mask = ANBERNIC_BTN_RIGHT;
	} else if (irq == anbernic->a_irq) {
		code = BTN_EAST;
		gpio = anbernic->a_gpio;
		mask = ANBERNIC_BTN_A;
	} else if (irq == anbernic->b_irq) {
		code = BTN_SOUTH;
		gpio = anbernic->b_gpio;
		mask = ANBERNIC_BTN_B;
	} else if (irq == anbernic->y_irq) {
		code = BTN_NORTH;
		gpio = anbernic->y_gpio;
		mask = ANBERNIC_BTN_Y;
	} else if (irq == anbernic->x_irq) {
		code = BTN_WEST;
		gpio = anbernic->x_gpio;
		mask = ANBERNIC_BTN_X;
	} else if (irq == anbernic->l1_irq) {
		code = BTN_TL;
		gpio = anbernic->l1_gpio;
		mask = ANBERNIC_BTN_TL;
	} else if (irq == anbernic->l2_irq) {
		code = BTN_TL2;
		gpio = anbernic->l2_gpio;
		mask = ANBERNIC_LEFT_TRIGGER;
	} else if (irq == anbernic->l3_irq) {
		code = BTN_THUMBL;
		gpio = anbernic->l3_gpio;
		mask = ANBERNIC_BTN_THUMBL;
	} else if (irq == anbernic->r1_irq) {
		code = BTN_TR;
		gpio = anbernic->r1_gpio;
		mask = ANBERNIC_BTN_TR;
	} else if (irq == anbernic->r2_irq) {
		code = BTN_TR2;
		gpio = anbernic->r2_gpio;
		mask = ANBERNIC_RIGHT_TRIGGER;
	} else if (irq == anbernic->r3_irq) {
		code = BTN_THUMBR;
		gpio = anbernic->r3_gpio;
		mask = ANBERNIC_BTN_THUMBR;
	} else if (irq == anbernic->start_irq) {
		code = BTN_START;
		gpio = anbernic->start_gpio;
		mask = ANBERNIC_BTN_START;
	} else if (irq == anbernic->select_irq) {
		code = BTN_SELECT;
		gpio = anbernic->select_gpio;
		mask = ANBERNIC_BTN_SELECT;
	} else if (irq == anbernic->home_irq) {
		code = KEY_HOME;
		gpio = anbernic->home_gpio;
		mask = ANBERNIC_BTN_HOME;
	} else if (irq == anbernic->back_irq) {
		code = KEY_BACK;
		gpio = anbernic->back_gpio;
		mask = ANBERNIC_BTN_BACK;
	} else
		return IRQ_HANDLED;

	pressed = gpiod_get_value_cansleep(gpio);

	if (!!(anbernic->last_keys.keys & mask) == pressed)
		return IRQ_HANDLED;

	if (code == BTN_WEST)
		code = anbernic->layout_xbox ? BTN_WEST : BTN_NORTH;
	else if (code == BTN_NORTH)
		code = anbernic->layout_xbox ? BTN_NORTH : BTN_WEST;
	else if (code == BTN_SOUTH)
		code = anbernic->layout_xbox ? BTN_EAST : BTN_SOUTH;
	else if (code == BTN_EAST)
		code = anbernic->layout_xbox ? BTN_SOUTH : BTN_EAST;

	if (!(anbernic->ignore_mask & mask)) {
		switch (code) {
		case BTN_DPAD_LEFT:
			input_report_abs(anbernic->input, ABS_HAT0X, -pressed);
			break;

		case BTN_DPAD_RIGHT:
			input_report_abs(anbernic->input, ABS_HAT0X, pressed);
			break;

		case BTN_DPAD_UP:
			input_report_abs(anbernic->input, ABS_HAT0Y, -pressed);
			break;

		case BTN_DPAD_DOWN:
			input_report_abs(anbernic->input, ABS_HAT0Y, pressed);
			break;

		case BTN_TL2:
			if (anbernic->trigger_mode & ANBERNIC_TRIGGER_MODE_DIGITAL) {
				input_report_key(anbernic->input, BTN_TL2, pressed);
			}
			if (anbernic->trigger_mode & ANBERNIC_TRIGGER_MODE_ANALOG) {
				input_report_abs(anbernic->input, ABS_Z, pressed ? ANBERNIC_MAX_TRIGGER_MAG : 0);
			}
			break;

		case BTN_TR2:
			if (anbernic->trigger_mode & ANBERNIC_TRIGGER_MODE_DIGITAL) {
				input_report_key(anbernic->input, BTN_TR2, pressed);
			}
			if (anbernic->trigger_mode & ANBERNIC_TRIGGER_MODE_ANALOG) {
				input_report_abs(anbernic->input, ABS_RZ, pressed ? ANBERNIC_MAX_TRIGGER_MAG : 0);
			}
			break;

		default:
			input_report_key(anbernic->input, code, pressed);
		}
	}

	input_sync(anbernic->input);

	anbernic->last_keys.keys = (anbernic->last_keys.keys & ~mask) | (pressed ? mask : 0);

	return IRQ_HANDLED;
}

static int anbernic_joystick_register_input(struct anbernic_driver *anbernic)
{
	int err;
	anbernic->input = devm_input_allocate_device(&anbernic->spi->dev);
	if (!anbernic->input)
		return -ENOMEM;

	anbernic->input->id.bustype = BUS_VIRTUAL;
	anbernic->input->id.vendor = USB_VENDOR_ID_MICROSOFT;
	anbernic->input->id.product = USB_DEVICE_ID_MICROSOFT_XBOX_360_PAD;
	anbernic->input->id.version = 0x1234;
	anbernic->input->name = "Xbox Wireless Controller";
	anbernic->input->uniq = "anbernic";
	input_set_drvdata(anbernic->input, anbernic);

	input_set_abs_params(anbernic->input, ABS_HAT0X, -1, 1, 0, 0);
	input_set_abs_params(anbernic->input, ABS_HAT0Y, -1, 1, 0, 0);
	input_set_capability(anbernic->input, EV_KEY, BTN_NORTH);
	input_set_capability(anbernic->input, EV_KEY, BTN_WEST);
	input_set_capability(anbernic->input, EV_KEY, BTN_EAST);
	input_set_capability(anbernic->input, EV_KEY, BTN_SOUTH);
	input_set_capability(anbernic->input, EV_KEY, BTN_TL);
	input_set_capability(anbernic->input, EV_KEY, BTN_TR);
	input_set_capability(anbernic->input, EV_KEY, BTN_SELECT);
	input_set_capability(anbernic->input, EV_KEY, BTN_START);
	input_set_capability(anbernic->input, EV_KEY, BTN_THUMBL);
	input_set_capability(anbernic->input, EV_KEY, BTN_THUMBR);
	input_set_capability(anbernic->input, EV_KEY, KEY_HOME);
	input_set_capability(anbernic->input, EV_KEY, KEY_BACK);
	input_set_capability(anbernic->input, EV_KEY, BTN_TL2);
	input_set_capability(anbernic->input, EV_KEY, BTN_TR2);

	if (anbernic->trigger_mode & ANBERNIC_TRIGGER_MODE_ANALOG) {
		input_set_abs_params(anbernic->input, ABS_Z,
				     0, ANBERNIC_MAX_TRIGGER_MAG, 0, 0);
		input_set_abs_params(anbernic->input, ABS_RZ,
				     0, ANBERNIC_MAX_TRIGGER_MAG, 0, 0);
	}

	input_set_abs_params(anbernic->input, ABS_X,
			     -ANBERNIC_MAX_STICK_MAG, ANBERNIC_MAX_STICK_MAG,
			     ANBERNIC_STICK_FUZZ, ANBERNIC_STICK_FLAT);
	input_set_abs_params(anbernic->input, ABS_Y,
			     -ANBERNIC_MAX_STICK_MAG, ANBERNIC_MAX_STICK_MAG,
			     ANBERNIC_STICK_FUZZ, ANBERNIC_STICK_FLAT);

	input_set_abs_params(anbernic->input, ABS_RX,
			     -ANBERNIC_MAX_STICK_MAG, ANBERNIC_MAX_STICK_MAG,
			     ANBERNIC_STICK_FUZZ, ANBERNIC_STICK_FLAT);
	input_set_abs_params(anbernic->input, ABS_RY,
			     -ANBERNIC_MAX_STICK_MAG, ANBERNIC_MAX_STICK_MAG,
			     ANBERNIC_STICK_FUZZ, ANBERNIC_STICK_FLAT);

	err = input_setup_polling(anbernic->input, anbernic_poll);
	if (err) {
		dev_err(&anbernic->spi->dev, "failed to set up polling: %d\n", err);
		return err;
	}

	/* poll interval is about 60fps */
	input_set_poll_interval(anbernic->input, 16);
	input_set_min_poll_interval(anbernic->input, 8);
	input_set_max_poll_interval(anbernic->input, 32);

	return input_register_device(anbernic->input);
}

static void anbernic_joystick_power_off_locked(struct anbernic_driver *anbernic)
{
	struct device *dev = &anbernic->spi->dev;
	int ret;

	if (!anbernic->active)
		return;

	WRITE_ONCE(anbernic->active, false);

	ret = regulator_disable(anbernic->hall_reg);
	if (ret)
		dev_warn(dev,
			 "Failed to disable joystick hall regulator: %d\n",
			 ret);
	ret = regulator_disable(anbernic->vdd_reg);
	if (ret)
		dev_warn(dev, "Failed to disable joystick vdd regulator: %d\n",
			 ret);
}

static int anbernic_joystick_power_on_locked(struct anbernic_driver *anbernic)
{
	struct device *dev = &anbernic->spi->dev;
	int ret;

	if (anbernic->active)
		return 0;

	ret = regulator_enable(anbernic->vdd_reg);
	if (ret) {
		dev_err(dev, "Failed to enable joystick vdd regulator: %d\n", ret);
		goto err;
	}

	ret = regulator_enable(anbernic->hall_reg);
	if (ret) {
		dev_err(dev, "Failed to enable joystick hall regulator: %d\n", ret);
		goto err_disable_vdd;
	}

	WRITE_ONCE(anbernic->active, true);

	return 0;

err_disable_vdd:
	regulator_disable(anbernic->vdd_reg);
err:
	return ret;
}

static bool anbernic_power_wanted(struct anbernic_driver *anbernic)
{
	unsigned long flags;
	bool wanted;

	spin_lock_irqsave(&anbernic->power_state_lock, flags);
	wanted = !anbernic->stopping && !anbernic->system_suspended &&
		 (anbernic->panel_on[0] || anbernic->panel_on[1]);
	spin_unlock_irqrestore(&anbernic->power_state_lock, flags);

	return wanted;
}

static int anbernic_apply_power_state_locked(struct anbernic_driver *anbernic)
{
	if (anbernic_power_wanted(anbernic))
		return anbernic_joystick_power_on_locked(anbernic);

	anbernic_joystick_power_off_locked(anbernic);
	return 0;
}

static void anbernic_power_work(struct work_struct *work)
{
	struct anbernic_driver *anbernic =
		container_of(work, struct anbernic_driver, power_work);
	int ret;

	mutex_lock(&anbernic->lock);
	ret = anbernic_apply_power_state_locked(anbernic);
	if (ret)
		dev_err(&anbernic->spi->dev,
			"Failed to update joystick power state: %d\n", ret);
	mutex_unlock(&anbernic->lock);
}

static void anbernic_panel_event_notifier_callback(
		enum panel_event_notifier_tag tag,
		struct panel_event_notification *notification, void *data)
{
	struct anbernic_driver *anbernic = data;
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

	spin_lock_irqsave(&anbernic->power_state_lock, flags);
	if (!anbernic->stopping) {
		anbernic->panel_on[panel_idx] = panel_on;
		anbernic->panel_event_seen[panel_idx] = true;
		if (!anbernic->system_suspended)
			schedule_work(&anbernic->power_work);
	}
	spin_unlock_irqrestore(&anbernic->power_state_lock, flags);
}

static int anbernic_register_panel_notifier_one(
		struct anbernic_driver *anbernic, const char *property,
		enum panel_event_notifier_tag tag,
		enum panel_event_notifier_client client, void **cookie,
		bool required)
{
	struct device *dev = &anbernic->spi->dev;
	struct device_node *panel_node;
	struct drm_panel *panel;
	int ret;

	panel_node = of_parse_phandle(dev->of_node, property, 0);
	if (!panel_node) {
		if (!required)
			return 0;
		return dev_err_probe(dev, -ENODEV, "Missing %s phandle\n",
					     property);
	}

	panel = of_drm_find_panel(panel_node);
	of_node_put(panel_node);
	if (IS_ERR(panel))
		return dev_err_probe(dev, PTR_ERR(panel),
				     "Failed to find joystick %s\n", property);

	*cookie = panel_event_notifier_register(
		tag, client, panel,
		anbernic_panel_event_notifier_callback, anbernic);
	if (IS_ERR(*cookie)) {
		ret = PTR_ERR(*cookie);
		*cookie = NULL;
		return dev_err_probe(dev, ret,
				     "Failed to register %s notifier\n", property);
	}

	return 0;
}

static void anbernic_unregister_panel_notifiers(struct anbernic_driver *anbernic)
{
	if (anbernic->notifier_cookie_sec) {
		panel_event_notifier_unregister(anbernic->notifier_cookie_sec);
		anbernic->notifier_cookie_sec = NULL;
	}

	if (anbernic->notifier_cookie) {
		panel_event_notifier_unregister(anbernic->notifier_cookie);
		anbernic->notifier_cookie = NULL;
	}
}

static void anbernic_stop_power_work(struct anbernic_driver *anbernic)
{
	unsigned long flags;

	spin_lock_irqsave(&anbernic->power_state_lock, flags);
	anbernic->stopping = true;
	anbernic->system_suspended = true;
	anbernic->panel_on[0] = false;
	anbernic->panel_on[1] = false;
	spin_unlock_irqrestore(&anbernic->power_state_lock, flags);

	anbernic_unregister_panel_notifiers(anbernic);
	cancel_work_sync(&anbernic->power_work);

	mutex_lock(&anbernic->lock);
	anbernic_joystick_power_off_locked(anbernic);
	mutex_unlock(&anbernic->lock);
}

static int anbernic_register_panel_notifier(struct anbernic_driver *anbernic)
{
	int ret;

	ret = anbernic_register_panel_notifier_one(anbernic, "panel",
		PANEL_EVENT_NOTIFICATION_PRIMARY,
		PANEL_EVENT_NOTIFIER_CLIENT_JOYSTICK,
		&anbernic->notifier_cookie, true);
	if (ret)
		return ret;

	ret = anbernic_register_panel_notifier_one(anbernic,
		"secondary-panel", PANEL_EVENT_NOTIFICATION_SECONDARY,
		PANEL_EVENT_NOTIFIER_CLIENT_JOYSTICK_SEC,
		&anbernic->notifier_cookie_sec, false);
	if (ret == -EPROBE_DEFER) {
		anbernic_unregister_panel_notifiers(anbernic);
		return ret;
	}
	if (ret)
		dev_warn(&anbernic->spi->dev,
			 "Secondary panel notifier unavailable, continuing primary-only: %d\n",
			 ret);

	return 0;
}

#define ANBERNIC_CALIB_NUM_FIELDS 20

static bool anbernic_abs_calib_valid(const struct anbernic_abs_calib *cal)
{
	if (cal->deadzone < 0)
		return false;

	if (cal->min >= cal->center || cal->max <= cal->center)
		return false;

	return cal->center - cal->min > cal->deadzone &&
	       cal->max - cal->center > cal->deadzone;
}

static bool anbernic_stick_calib_valid(const struct anbernic_stick_calib *cal)
{
	return anbernic_abs_calib_valid(&cal->x) &&
	       anbernic_abs_calib_valid(&cal->y);
}

static ssize_t set_calibration(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);
	struct anbernic_stick_calib stick_left, stick_right;
	int vals[ANBERNIC_CALIB_NUM_FIELDS];
	char *copy, *next, *token;
	int i;

	copy = kstrdup(buf, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	next = copy;
	for (i = 0; i < ANBERNIC_CALIB_NUM_FIELDS; i++) {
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

	if (!anbernic_stick_calib_valid(&stick_left) ||
	    !anbernic_stick_calib_valid(&stick_right))
		return -EINVAL;

	anbernic->calib_stick_left = stick_left;
	anbernic->calib_stick_right = stick_right;

	return count;
}

static ssize_t get_calibration(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			"%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d:%d\n",
			anbernic->calib_stick_left.x.min,
			anbernic->calib_stick_left.x.max,
			anbernic->calib_stick_left.x.center,
			anbernic->calib_stick_left.x.deadzone,
			anbernic->calib_stick_left.y.min,
			anbernic->calib_stick_left.y.max,
			anbernic->calib_stick_left.y.center,
			anbernic->calib_stick_left.y.deadzone,
			anbernic->calib_stick_right.x.min,
			anbernic->calib_stick_right.x.max,
			anbernic->calib_stick_right.x.center,
			anbernic->calib_stick_right.x.deadzone,
			anbernic->calib_stick_right.y.min,
			anbernic->calib_stick_right.y.max,
			anbernic->calib_stick_right.y.center,
			anbernic->calib_stick_right.y.deadzone);
}
static DEVICE_ATTR(calibration, 0644, get_calibration, set_calibration);

static ssize_t get_raw(struct device *dev, struct device_attribute *attr,
		       char *buf)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);
	struct anbernic_key_data *last_keys = &anbernic->last_keys;

	return sysfs_emit(buf, "%04x:%d:%d:%d:%d\n",
			last_keys->keys,
			last_keys->left_joystick_x, last_keys->left_joystick_y,
			last_keys->right_joystick_x, last_keys->right_joystick_y);
}
static DEVICE_ATTR(raw, 0444, get_raw, NULL);

static ssize_t set_layout(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);

	if (sysfs_streq("xbox", buf))
		anbernic->layout_xbox = true;
	else if (sysfs_streq("nintendo", buf))
		anbernic->layout_xbox = false;
	else
		return -EINVAL;

	return count;
}

static ssize_t get_layout(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);
	if (anbernic->layout_xbox)
		return sysfs_emit(buf, "xbox\n");
	else
		return sysfs_emit(buf, "nintendo\n");
}
static DEVICE_ATTR(layout, 0644, get_layout, set_layout);

static ssize_t set_triggers(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);

	if (sysfs_streq("digital", buf))
		anbernic->trigger_mode = ANBERNIC_TRIGGER_MODE_DIGITAL;
	else if (sysfs_streq("analog", buf))
		anbernic->trigger_mode = ANBERNIC_TRIGGER_MODE_ANALOG;
	else if (sysfs_streq("both", buf))
		anbernic->trigger_mode = ANBERNIC_TRIGGER_MODE_BOTH;
	else
		return -EINVAL;

	return count;
}

static ssize_t get_triggers(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);
	switch (anbernic->trigger_mode) {
	case ANBERNIC_TRIGGER_MODE_DIGITAL:
		return sysfs_emit(buf, "digital\n");
	case ANBERNIC_TRIGGER_MODE_ANALOG:
		return sysfs_emit(buf, "analog\n");
	case ANBERNIC_TRIGGER_MODE_BOTH:
		return sysfs_emit(buf, "both\n");
	}
	return sysfs_emit(buf, "unknown\n");
}
static DEVICE_ATTR(triggers, 0644, get_triggers, set_triggers);

static ssize_t set_ignore_mask(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);

	if (kstrtou32(buf, 16, &anbernic->ignore_mask))
		return -EINVAL;

	return count;
}

static ssize_t get_ignore_mask(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct anbernic_driver *anbernic = dev_get_drvdata(dev);
	return sysfs_emit(buf, "%x\n", anbernic->ignore_mask);
}
static DEVICE_ATTR(ignore_mask, 0644, get_ignore_mask, set_ignore_mask);

static int anbernic_get_gpio(struct anbernic_driver *anbernic, const char *name,
			  struct gpio_desc **p_gpio, int *p_irq)
{
	struct device *dev = &anbernic->spi->dev;
	int ret;
	struct gpio_desc *gpio;

	gpio = devm_gpiod_get(dev, name, GPIOD_IN);
	if (IS_ERR(gpio)) {
		ret = PTR_ERR(gpio);
		dev_err(dev, "failed to get %s key: %d\n", name, ret);
		return ret;
	}
	*p_gpio = gpio;
	
	ret = gpiod_to_irq(gpio);
	if (ret < 0) {
		dev_err(dev, "Unable to get irq number for %s key: %d\n", name, ret);
		return ret;
	}
	*p_irq = ret;

	ret = devm_request_any_context_irq(dev, *p_irq,
		anbernic_gpio_isr, IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
		name, anbernic);
	if (ret < 0) {
		dev_err(dev, "Unable to claim %s key irq: %d\n", name, ret);
		return ret;
	}

	return 0;
}

static int anbernic_joystick_probe(struct spi_device *spi)
{
	struct anbernic_driver *anbernic;
	struct device *dev = &spi->dev;
	struct device *joystick;
	unsigned long flags;
	int ret = 0;

	anbernic = devm_kzalloc(dev, sizeof(*anbernic), GFP_KERNEL);
	if (!anbernic)
		return -ENOMEM;

	spi->mode = SPI_MODE_3;
	spi->bits_per_word = 8;
	spi_setup(spi);

	anbernic->spi = spi;
	mutex_init(&anbernic->lock);
	spin_lock_init(&anbernic->power_state_lock);
	INIT_WORK(&anbernic->power_work, anbernic_power_work);
	anbernic->panel_on[0] = true;
	anbernic->panel_on[1] = false;
	anbernic->seq = 0;
	memset(&anbernic->last_keys, 0, sizeof(anbernic->last_keys));
	anbernic->calib_stick_left.x.min = 0;
	anbernic->calib_stick_left.x.max = 4096;
	anbernic->calib_stick_left.x.center = 2048;
	anbernic->calib_stick_left.y.min = 0;
	anbernic->calib_stick_left.y.max = 4096;
	anbernic->calib_stick_left.y.center = 2048;
	anbernic->calib_stick_right.x.min = 0;
	anbernic->calib_stick_right.x.max = 4096;
	anbernic->calib_stick_right.x.center = 2048;
	anbernic->calib_stick_right.y.min = 0;
	anbernic->calib_stick_right.y.max = 4096;
	anbernic->calib_stick_right.y.center = 2048;
	of_property_read_u32(dev->of_node, "anbernic,stick-left-x-min", &anbernic->calib_stick_left.x.min);
	of_property_read_u32(dev->of_node, "anbernic,stick-left-x-max", &anbernic->calib_stick_left.x.max);
	of_property_read_u32(dev->of_node, "anbernic,stick-left-x-center", &anbernic->calib_stick_left.x.center);
	of_property_read_u32(dev->of_node, "anbernic,stick-left-y-min", &anbernic->calib_stick_left.y.min);
	of_property_read_u32(dev->of_node, "anbernic,stick-left-y-max", &anbernic->calib_stick_left.y.max);
	of_property_read_u32(dev->of_node, "anbernic,stick-left-y-center", &anbernic->calib_stick_left.y.center);
	of_property_read_u32(dev->of_node, "anbernic,stick-right-x-min", &anbernic->calib_stick_right.x.min);
	of_property_read_u32(dev->of_node, "anbernic,stick-right-x-max", &anbernic->calib_stick_right.x.max);
	of_property_read_u32(dev->of_node, "anbernic,stick-right-x-center", &anbernic->calib_stick_right.x.center);
	of_property_read_u32(dev->of_node, "anbernic,stick-right-y-min", &anbernic->calib_stick_right.y.min);
	of_property_read_u32(dev->of_node, "anbernic,stick-right-y-max", &anbernic->calib_stick_right.y.max);
	of_property_read_u32(dev->of_node, "anbernic,stick-right-y-center", &anbernic->calib_stick_right.y.center);
	anbernic->trigger_mode = ANBERNIC_TRIGGER_MODE_BOTH;
	anbernic->ignore_mask = 0;

	anbernic->vdd_reg = devm_regulator_get(dev, "vdd");
	if (IS_ERR(anbernic->vdd_reg)) {
		ret = PTR_ERR(anbernic->vdd_reg);
		dev_err(dev, "Failed to get joystick vdd regulator\n");
		return ret;
	}

	anbernic->hall_reg = devm_regulator_get(dev, "hall");
	if (IS_ERR(anbernic->hall_reg)) {
		ret = PTR_ERR(anbernic->hall_reg);
		dev_err(dev, "Failed to get joystick hall regulator\n");
		return ret;
	}

	spi_set_drvdata(spi, anbernic);
	anbernic->input = NULL;

	if (of_property_read_bool(dev->of_node, "anbernic,layout-xbox")) {
		anbernic->layout_xbox = true;
	} else if (of_property_read_bool(dev->of_node, "anbernic,layout-nintendo")) {
		anbernic->layout_xbox = false;
	} else {
		dev_err(dev, "Layout not defined!\n");
		return -EINVAL;
	}

	ret = anbernic_get_gpio(anbernic, "up", &anbernic->up_gpio, &anbernic->up_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "down", &anbernic->down_gpio, &anbernic->down_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "left", &anbernic->left_gpio, &anbernic->left_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "right", &anbernic->right_gpio, &anbernic->right_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "x", &anbernic->x_gpio, &anbernic->x_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "y", &anbernic->y_gpio, &anbernic->y_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "a", &anbernic->a_gpio, &anbernic->a_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "b", &anbernic->b_gpio, &anbernic->b_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "l1", &anbernic->l1_gpio, &anbernic->l1_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "l2", &anbernic->l2_gpio, &anbernic->l2_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "l3", &anbernic->l3_gpio, &anbernic->l3_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "r1", &anbernic->r1_gpio, &anbernic->r1_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "r2", &anbernic->r2_gpio, &anbernic->r2_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "r3", &anbernic->r3_gpio, &anbernic->r3_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "start", &anbernic->start_gpio, &anbernic->start_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "select", &anbernic->select_gpio, &anbernic->select_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "home", &anbernic->home_gpio, &anbernic->home_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_get_gpio(anbernic, "back", &anbernic->back_gpio, &anbernic->back_irq);
	if (ret < 0)
		goto err;

	ret = anbernic_joystick_register_input(anbernic);
	if (ret)
		goto err;

#if (KERNEL_VERSION(6, 3, 0) <= LINUX_VERSION_CODE)
	anbernic->class = class_create("anbernic-joystick");
#else
	anbernic->class = class_create(THIS_MODULE, "anbernic-joystick");
#endif
	if (IS_ERR(anbernic->class)) {
		ret = PTR_ERR(anbernic->class);
		anbernic->class = NULL;
		goto err;
	}

	joystick = device_create(anbernic->class, NULL, 0, NULL, "joystick");
	if (IS_ERR(joystick)) {
		ret = PTR_ERR(joystick);
		goto err_destroy_class;
	}
	dev_set_drvdata(joystick, anbernic);
	device_create_file(joystick, &dev_attr_calibration);
	device_create_file(joystick, &dev_attr_raw);
	device_create_file(joystick, &dev_attr_layout);
	device_create_file(joystick, &dev_attr_triggers);
	device_create_file(joystick, &dev_attr_ignore_mask);

	ret = anbernic_register_panel_notifier(anbernic);
	if (ret)
		goto err_destroy_class_device;

	spin_lock_irqsave(&anbernic->power_state_lock, flags);
	if (!anbernic->panel_event_seen[1])
		anbernic->panel_on[1] = !!anbernic->notifier_cookie_sec;
	spin_unlock_irqrestore(&anbernic->power_state_lock, flags);

	mutex_lock(&anbernic->lock);
	ret = anbernic_apply_power_state_locked(anbernic);
	mutex_unlock(&anbernic->lock);
	if (ret)
		goto err_stop_power_work;

	return 0;

err_stop_power_work:
	anbernic_stop_power_work(anbernic);
err_destroy_class_device:
	device_destroy(anbernic->class, 0);
err_destroy_class:
	class_destroy(anbernic->class);
	anbernic->class = NULL;
err:
	return ret;
}

static void anbernic_joystick_remove(struct spi_device *spi)
{
	struct anbernic_driver *anbernic = spi_get_drvdata(spi);

	anbernic_stop_power_work(anbernic);

	if (anbernic->class) {
		device_destroy(anbernic->class, 0);
		class_destroy(anbernic->class);
	}
}

static int __maybe_unused anbernic_joystick_suspend(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct anbernic_driver *anbernic = spi_get_drvdata(spi);
	unsigned long flags;

	spin_lock_irqsave(&anbernic->power_state_lock, flags);
	anbernic->system_suspended = true;
	spin_unlock_irqrestore(&anbernic->power_state_lock, flags);

	cancel_work_sync(&anbernic->power_work);

	mutex_lock(&anbernic->lock);
	anbernic_joystick_power_off_locked(anbernic);
	mutex_unlock(&anbernic->lock);

	return 0;
}

static int __maybe_unused anbernic_joystick_resume(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct anbernic_driver *anbernic = spi_get_drvdata(spi);
	unsigned long flags;

	spin_lock_irqsave(&anbernic->power_state_lock, flags);
	anbernic->system_suspended = false;
	if (!anbernic->stopping)
		schedule_work(&anbernic->power_work);
	spin_unlock_irqrestore(&anbernic->power_state_lock, flags);

	return 0;
}

static const struct of_device_id anbernic_joystick_of_match[] = {
	{ .compatible = "anbernic,joystick" },
	{},
};
MODULE_DEVICE_TABLE(of, anbernic_joystick_of_match);

static const struct dev_pm_ops anbernic_joystick_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(anbernic_joystick_suspend, anbernic_joystick_resume)
};

static const struct spi_device_id anbernic_id[] = {
	{ "anbernic,joystick", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, anbernic_id);

static struct spi_driver anbernic_joystick_driver = {
	.probe = anbernic_joystick_probe,
	.remove = anbernic_joystick_remove,
	.driver = {
		.name = "anbernic-joystick",
		.of_match_table = of_match_ptr(anbernic_joystick_of_match),
		.pm = &anbernic_joystick_pm_ops,
	},
	.id_table = anbernic_id,
};

module_spi_driver(anbernic_joystick_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Balázs Triszka <info@balika011.hu>");
MODULE_DESCRIPTION("Driver for Anbernic controller over SPI");
