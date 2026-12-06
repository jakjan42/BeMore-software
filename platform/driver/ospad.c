#include <linux/module.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/i2c.h>

#define OSPAD_DEBUG

enum i2c_regs {
	OSPAD_REG_CMD = 0,
	OSPAD_REG_STATUS,
	OSPAD_REG_DATA,
};

enum status {
	STATUS_OK,
	STATUS_RESERVED,
	STATUS_CALIBRATING,
};

#define OSPAD_DATA_BYTES_COUNT 6

#define OSPAD_JOYLX 1//0
#define OSPAD_JOYLY 0//1
#define OSPAD_JOYRX 3//2
#define OSPAD_JOYRY 2//3
#define OSPAD_BTN1 4
#define OSPAD_BTN2 5

const u32 btn1_codes[] = {
	BTN_TR,
	BTN_TR2,
	BTN_DPAD_UP,
	BTN_DPAD_LEFT,
	BTN_DPAD_DOWN,
	BTN_DPAD_RIGHT,
	KEY_0,
	KEY_0,
};

const u32 btn2_codes[] = {
	KEY_0,
	KEY_0,
	BTN_TL,
	BTN_TL2,
	BTN_NORTH,
	BTN_EAST,
	BTN_SOUTH,
	BTN_WEST,
};

#define OSPAD_JOYS_MAX_VAL  255
#define OSPAD_JOYS_MIN_VAL  0
#define OSPAD_JOYS_FUZZ     4
#define OSPAD_JOYS_FLAT     16
#define OSPAD_POLL_INTERVAL 10
#define OSPAD_POLL_MIN      8
#define OSPAD_POLL_MAX      20


struct padinfo {
	char phys[32];
	struct input_dev *dev;
	struct i2c_client *client;
};

static struct i2c_client *ospad_client;

static int ospad_probe(struct i2c_client *client);

static struct of_device_id ospad_ids[] = {
	{ .compatible = "p560,ospad" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, ospad_ids);

static struct i2c_device_id ospad[] = {
	{ KBUILD_MODNAME },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(i2c, ospad);


static struct i2c_driver ospad_driver = {
	.probe = ospad_probe,
	.id_table = ospad,
	.driver = {
		.name = "ospad",
		.of_match_table = of_match_ptr(ospad_ids),
	},
};

static inline s32 ospad_read_byte(struct i2c_client *client, u8 reg)
{
	return i2c_smbus_read_byte_data(client, reg);
}

static inline void ospad_send_data_req(struct i2c_client *client, u8 cmd)
{
	i2c_smbus_write_byte_data(client, OSPAD_REG_STATUS, cmd);
}


static void ospad_poll(struct input_dev *input)
{
	u8 i;
	s32 ret;
	struct padinfo *info = input_get_drvdata(input);

	u8 inbuf[OSPAD_DATA_BYTES_COUNT];
	ret = i2c_smbus_read_i2c_block_data(info->client,
		OSPAD_REG_DATA, OSPAD_DATA_BYTES_COUNT, inbuf);
#ifdef OSPAD_DEBUG
	printk("ret:%d:%02x:%02x:%02x:%02x:%02x:%02x\n",
		ret,
		inbuf[0],
		inbuf[1],
		inbuf[2],
		inbuf[3],
		inbuf[4],
		inbuf[5]
	);
#endif // OSPAD_DEBUG

	if (ret < 0)
		return;

	// input_report_abs(input, ABS_X, 0xFF-inbuf[OSPAD_JOYLX]);
	// input_report_abs(input, ABS_Y, 0xFF-inbuf[OSPAD_JOYLY]);
	// input_report_abs(input, ABS_RX, 0xFF-inbuf[OSPAD_JOYRX]);
	// input_report_abs(input, ABS_RY, 0xFF-inbuf[OSPAD_JOYRY]);

	for (i = 0; i < sizeof(btn1_codes) / sizeof(*btn1_codes); i++) {
		input_report_key(input, btn1_codes[i],
			         !!(inbuf[OSPAD_BTN1] & (1UL << i)));
	}
	for (i = 0; i < sizeof(btn2_codes) / sizeof(*btn2_codes); i++) {
		input_report_key(input, btn2_codes[i],
			         !!(inbuf[OSPAD_BTN2] & (1UL << i)));
	}

	input_sync(input);
}


static int ospad_probe(struct i2c_client *client) {
	printk("Probing ospad\n");

	size_t i;
	s32 ret;
	ospad_client = client;

	struct padinfo *info = devm_kzalloc(&client->dev,
	                                   sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;


	info->client = client;
	snprintf(info->phys, sizeof(info->phys),
	         "i2c/%s", dev_name(&client->dev));
	i2c_set_clientdata(client, info);

	info->dev = devm_input_allocate_device(&client->dev);
	if (!info->dev)
		return -ENOMEM;

	info->dev->id.bustype = BUS_I2C;
	info->dev->name = "ospad";
	info->dev->phys = info->phys;
	input_set_drvdata(info->dev, info);

	input_set_abs_params(info->dev, ABS_X, OSPAD_JOYS_MIN_VAL, OSPAD_JOYS_MAX_VAL,
	                     OSPAD_JOYS_FUZZ, OSPAD_JOYS_FLAT);
	input_set_abs_params(info->dev, ABS_Y, OSPAD_JOYS_MIN_VAL, OSPAD_JOYS_MAX_VAL,
	                     OSPAD_JOYS_FUZZ, OSPAD_JOYS_FLAT);
	input_set_abs_params(info->dev, ABS_RX, OSPAD_JOYS_MIN_VAL, OSPAD_JOYS_MAX_VAL,
	                     OSPAD_JOYS_FUZZ, OSPAD_JOYS_FLAT);
	input_set_abs_params(info->dev, ABS_RY, OSPAD_JOYS_MIN_VAL, OSPAD_JOYS_MAX_VAL,
	                     OSPAD_JOYS_FUZZ, OSPAD_JOYS_FLAT);


	for (i = 0; i < sizeof(btn1_codes) / sizeof(*btn1_codes); i++)
		input_set_capability(info->dev, EV_KEY, btn1_codes[i]);

	for (i = 0; i < sizeof(btn2_codes) / sizeof(*btn2_codes); i++)
		input_set_capability(info->dev, EV_KEY, btn2_codes[i]);

	ret = input_setup_polling(info->dev, ospad_poll);
	if (ret) {
		dev_err(&client->dev, "Failed to setup polling: %d\n", ret);
		return ret;
	}

	input_set_poll_interval(info->dev, OSPAD_POLL_INTERVAL);
	input_set_min_poll_interval(info->dev, OSPAD_POLL_MIN);
	input_set_max_poll_interval(info->dev, OSPAD_POLL_MAX);

	ret = input_register_device(info->dev);
	if (ret)
		dev_err(&client->dev, "Failed to register device: %d\n", ret);

	return ret;
}


module_i2c_driver(ospad_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Jakub Jankowski <jj.jankowski01@gmail.com>");
MODULE_DESCRIPTION("A driver for the pads for a homebrew console");
