// SPDX-License-Identifier: GPL-2.0
/*
 * AXS15260 (AxsTech "CTS") capacitive touch panel driver for MT6765 BF61.
 *
 * Reconstructed from the stock BF61 kernel Image (kallsyms symbols:
 * axs15260_mtk_touch/tpd_control.c, axs_ts_probe, axs_ts_interrupt,
 * axs_read_fw_version, axs_write_bytes_read_bytes, axs_reset_proc, ...).
 *
 * Factory behaviour kept 1:1:
 *   - registers as an MTK TPD "capacitive" driver via tpd_driver_add()
 *   - i2c device comes from the "mediatek,cap_touch" DT node on i2c0 @ 0x5D
 *   - probe: check fw version (reg 0x0C, 2 bytes) to validate the bus
 *   - report: bulk read (<= 255 bytes); frame[0] = gesture, frame[1] = point
 *     count (low nibble), then 6 bytes per point:
 *       X = ((p[0] & 0x0F) << 8) | p[1]
 *       Y = ((p[2] & 0x0F) << 8) | p[3]
 *       press flag = p[0] >> 6, track id = p[2] >> 4,
 *       weight = p[4] >> 4, area = p[4] & 0x0F... (kept as factory)
 *     points with (p[0] & 0xF0) >= 0x50 are invalid (release-all path)
 *   - reset through tpd_gpio_output(1) (state_eint_output*) and the DT
 *     "tpd-rst-ext-gpio"/rst_output pinctrl states via tpd_gpio_output(0)
 */

#define LOG_TAG "[AXS]"

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/uaccess.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/regulator/consumer.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <linux/fb.h>
#include <linux/pm_wakeup.h>

#include "tpd.h"

#define AXS_MAX_TOUCH_NUM	5
#define AXS_POINT_STRIDE	6
#define AXS_BUF_LEN		255
#define AXS_FW_VER_REG		0x0C
#define AXS_DEFAULT_I2C_ADDR	0x5D


/* driver version, mirrors factory string format */
#define AXS_DRIVER_VERSION	"MTK-BF61-rev1"

struct axs_point_data {
	int x;
	int y;
	int press;
	int track_id;
	int weight;
	int area;
};

struct axs_ts_data {
	struct i2c_client *client;
	struct input_dev *input;
	int irq;
	struct mutex report_lock;

	int rst_gpio;
	int use_ext_gpio;

	int max_touch_num;
	int x_max;
	int y_max;

	bool suspended;
	bool probe_done;
	bool boot_is_dram;

	u8 *buf;
	struct axs_point_data points[AXS_MAX_TOUCH_NUM];
	unsigned int touch_count;
	unsigned int irq_count;

	struct workqueue_struct *wq;
	struct delayed_work init_work;

	char fw_name[64];

	struct regulator *vdd;
};

static struct axs_ts_data *g_axs_data;
static unsigned int g_axs_fw_ver;

static bool axs_log_en;
module_param_named(log_en, axs_log_en, bool, 0644);

#define axs_dbg(fmt, ...) \
	do { if (axs_log_en) pr_info(LOG_TAG "%s:" fmt, __func__, ##__VA_ARGS__); } while (0)
#define axs_err(fmt, ...) \
	pr_err("[AXS ERROR]%s:" fmt, __func__, ##__VA_ARGS__)

/* ============================ bus layer ============================ */

static int axs_write_bytes(struct i2c_client *client, u8 *buf, int len)
{
	int ret;

	if (!client || !buf || len <= 0)
		return -EINVAL;

	ret = i2c_master_send(client, buf, len);
	if (ret < 0) {
		if (axs_log_en)
			axs_err("i2c_transfer(write) fail,ret:%d\n", ret);
		return ret;
	}
	return 0;
}

static int axs_read_bytes(struct i2c_client *client, u8 *buf, int len)
{
	int ret;

	if (!client || !buf || len <= 0)
		return -EINVAL;

	ret = i2c_master_recv(client, buf, len);
	if (ret < 0) {
		if (axs_log_en)
			axs_err("i2c_transfer(read) fail,ret:%d\n", ret);
		return ret;
	}
	return 0;
}

static int axs_write_bytes_read_bytes(struct i2c_client *client,
	u8 *wbuf, int wlen, u8 *rbuf, int rlen)
{
	int ret;

	ret = axs_write_bytes(client, wbuf, wlen);
	if (ret)
		return ret;

	return axs_read_bytes(client, rbuf, rlen);
}

/* factory axs_read_regs: write reg, read len */
static int axs_read_regs(struct i2c_client *client, u8 reg, u8 *buf, int len)
{
	return axs_write_bytes_read_bytes(client, &reg, 1, buf, len);
}

static int axs_read_buf(u8 *buf, int len)
{
	return axs_read_bytes(g_axs_data->client, buf, len);
}

/* ============================ reset ============================ */

static void axs_hw_reset(int delay_ms)
{
	/* high 1ms -> low 10ms -> high (matches factory axs_reset_proc);
	 * tpd_gpio_output serializes internally with the TPD core mutex */
	tpd_gpio_output(0, 1);
	msleep(1);
	tpd_gpio_output(0, 0);
	msleep(10);
	tpd_gpio_output(0, 1);
	if (delay_ms)
		msleep(delay_ms);
}

static void axs_reset_proc(int delay_ms)
{
	axs_hw_reset(delay_ms);
}

/* ============================ firmware version ============================ */

static int axs_read_fw_version(struct i2c_client *client)
{
	u8 buf[4];
	int ret;

	/* factory: cmd 0x0C, read 2 bytes */
	ret = axs_read_regs(client, AXS_FW_VER_REG, buf, 2);
	if (ret)
		return ret;

	g_axs_fw_ver = (buf[0] << 8) | buf[1];
	return 0;
}

__maybe_unused static int axs_fwupg_get_ver_in_tp(void)
{
	int ret;

	ret = axs_read_fw_version(g_axs_data->client);
	if (ret) {
		axs_err("get fw ver in tp fail\n");
		return -1;
	}
	axs_dbg("get tp fw ver:%x\n", g_axs_fw_ver);
	return g_axs_fw_ver;
}

/* ============================ touch report ============================ */

static void axs_release_all_finger(void)
{
	struct axs_ts_data *ts = g_axs_data;
	int i;

	for (i = 0; i < AXS_MAX_TOUCH_NUM; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_report_key(ts->input, BTN_TOUCH, 0);
	input_sync(ts->input);
	ts->touch_count = 0;
}

static irqreturn_t axs_ts_interrupt(int irq, void *dev_id)
{
	struct axs_ts_data *ts = dev_id;
	u8 *buf;
	int i, point_num, id, x, y, press;

	if (!ts)
		return IRQ_HANDLED;

	if (ts->suspended)
		return IRQ_HANDLED;

	mutex_lock(&ts->report_lock);

	buf = ts->buf;
	memset(buf, 0xFF, AXS_BUF_LEN);
	if (axs_read_buf(buf, AXS_BUF_LEN) < 0)
		goto out;

	/* gesture byte: 0 => all released */
	if (buf[0] == 0) {
		axs_dbg("release all app point\n");
		if (ts->touch_count) {
			axs_release_all_finger();
		}
		goto out;
	}

	point_num = buf[1] & 0x0F;
	if (point_num > AXS_MAX_TOUCH_NUM) {
		if (axs_log_en)
			axs_err("invalid point_num(%d)\n", point_num);
		point_num = AXS_MAX_TOUCH_NUM;
	}

	if (point_num == 0)
		goto out;

	for (i = 0; i < point_num; i++) {
		u8 *p = buf + 2 + i * AXS_POINT_STRIDE;
		struct axs_point_data *pd = &ts->points[i];

		/* factory validity check on the x-high nibble area */
		if ((p[1] & 0xF0) >= 0x50)
			break;

		x = ((p[0] & 0x0F) << 8) | p[1];
		y = ((p[2] & 0x0F) << 8) | p[3];
		press = p[0] >> 6;
		id = p[2] >> 4;
		pd->weight = p[4] >> 4;
		pd->area = p[4] & 0x0F;
		pd->x = x;
		pd->y = y;
		pd->press = press;
		pd->track_id = id;

		if (pd->track_id >= AXS_MAX_TOUCH_NUM)
			continue;

		input_mt_slot(ts->input, pd->track_id);
		if (press) {
			input_report_abs(ts->input, ABS_MT_TRACKING_ID,
				pd->track_id);
			input_report_abs(ts->input, ABS_MT_POSITION_X,
				pd->x);
			input_report_abs(ts->input, ABS_MT_POSITION_Y,
				pd->y);
			input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
				pd->weight ? pd->weight : 1);
			input_report_abs(ts->input, ABS_MT_WIDTH_MAJOR,
				pd->area);
			input_report_key(ts->input, BTN_TOUCH, 1);
			ts->touch_count++;
			axs_dbg("[B]P%d(%d, %d) DOWN!\n", pd->track_id,
				pd->x, pd->y);
		} else {
			input_mt_report_slot_state(ts->input,
				MT_TOOL_FINGER, false);
			axs_dbg("[B]P%d UP!\n", pd->track_id);
		}
	}

	input_sync(ts->input);

out:
	mutex_unlock(&ts->report_lock);
	return IRQ_HANDLED;
}

static void axs_irq_disable(void)
{
	struct axs_ts_data *ts = g_axs_data;

	if (ts->irq)
		disable_irq_nosync(ts->irq);
}

static void axs_irq_enable(void)
{
	struct axs_ts_data *ts = g_axs_data;

	if (ts->irq)
		enable_irq(ts->irq);
}

/* ============================ power ============================ */

static int axs_power_source_init(struct axs_ts_data *ts)
{
	/* optional regulator from DT ("vtouch-supply" on BF61 overlay) */
	ts->vdd = devm_regulator_get_optional(&ts->client->dev, "vtouch");
	if (IS_ERR(ts->vdd)) {
		int err = PTR_ERR(ts->vdd);

		if (err == -ENODEV || err == -ENOENT) {
			ts->vdd = NULL;
			return 0;
		}
		axs_err("get vdd regulator failed,ret=%d\n", err);
		return err;
	}
	return 0;
}

static int axs_power_on(struct axs_ts_data *ts, bool on)
{
	int ret;

	if (!ts->vdd)
		return 0;

	if (on)
		ret = regulator_enable(ts->vdd);
	else
		ret = regulator_disable(ts->vdd);
	if (ret)
		axs_err("%s vdd failed,ret=%d\n", on ? "enable" : "disable",
			ret);
	return ret;
}

/* ============================ suspend / resume ============================ */

static void axs_ts_suspend_entry(struct axs_ts_data *ts)
{
	mutex_lock(&ts->report_lock);
	if (ts->suspended) {
		mutex_unlock(&ts->report_lock);
		return;
	}
	ts->suspended = true;
	mutex_unlock(&ts->report_lock);

	axs_irq_disable();
	axs_release_all_finger();
	axs_power_on(ts, false);
}

static void axs_ts_resume_entry(struct axs_ts_data *ts)
{
	mutex_lock(&ts->report_lock);
	if (!ts->suspended) {
		mutex_unlock(&ts->report_lock);
		return;
	}
	ts->suspended = false;
	mutex_unlock(&ts->report_lock);

	axs_power_on(ts, true);
	msleep(10);
	axs_reset_proc(120);
	axs_irq_enable();
}

/* factory fb_notify hooks */
static int axs_fb_notifier_callback(struct notifier_block *self,
	unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	struct axs_ts_data *ts = g_axs_data;
	int blank;

	if (!ts || !ts->probe_done)
		return 0;

	if (event != FB_EVENT_BLANK)
		return 0;

	blank = *(int *)evdata->data;
	switch (blank) {
	case FB_BLANK_UNBLANK:
		axs_ts_resume_entry(ts);
		break;
	case FB_BLANK_POWERDOWN:
		axs_ts_suspend_entry(ts);
		break;
	default:
		break;
	}
	return 0;
}

static struct notifier_block axs_fb_notifier = {
	.notifier_call = axs_fb_notifier_callback,
};

/* ============================ proc / sysfs debug ============================ */

static int axs_proc_read(struct seq_file *m, void *v)
{
	struct axs_ts_data *ts = g_axs_data;
	int ret;
	u8 buf[2];

	if (!ts) {
		seq_printf(m, "axs device not ready\n");
		return 0;
	}

	ret = axs_read_regs(ts->client, AXS_FW_VER_REG, buf, 2);
	if (ret) {
		seq_printf(m, "read fw version fail,ret:%d\n", ret);
	} else {
		seq_printf(m, "fw version: 0x%02x%02x\n", buf[0], buf[1]);
		seq_printf(m, "irq count  : %u\n", ts->irq_count);
	}
	return 0;
}

static int axs_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, axs_proc_read, NULL);
}

static const struct file_operations axs_proc_fops = {
	.owner = THIS_MODULE,
	.open = axs_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int axs_create_proc_file(void)
{
	struct proc_dir_entry *ent;

	ent = proc_create("axs_ts", 0644, NULL, &axs_proc_fops);
	if (!ent) {
		axs_err("axs_create_proc_file fail!\n");
		return -ENOMEM;
	}
	return 0;
}

static void axs_release_proc_file(void)
{
	remove_proc_entry("axs_ts", NULL);
}

/* ============================ probe ============================ */

static int axs_ts_parse_dt(struct axs_ts_data *ts)
{
	struct device_node *np;
	int err;

	/* MTK TPD framework node: "mediatek,touch" family, set up by mtk_tpd */
	tpd_get_dts_info();

	ts->max_touch_num = tpd_dts_data.touch_max_num ?
		tpd_dts_data.touch_max_num : AXS_MAX_TOUCH_NUM;
	ts->use_ext_gpio = tpd_dts_data.tpd_use_ext_gpio;
	ts->rst_gpio = tpd_dts_data.rst_ext_gpio_num;

	ts->x_max = TPD_RES_X;
	ts->y_max = TPD_RES_Y;

	np = of_find_compatible_node(NULL, NULL, "mediatek,cap_touch");
	if (np) {
		ts->irq = irq_of_parse_and_map(np, 0);
		if (!ts->irq)
			axs_err("Can not find touch eint device node!\n");
		of_node_put(np);
	}

	err = axs_power_source_init(ts);
	if (err)
		return err;

	return 0;
}

static int axs_input_init(struct axs_ts_data *ts)
{
	struct input_dev *input;
	int ret;

	input = input_allocate_device();
	if (!input) {
		axs_err("Failed to allocate memory for input device\n");
		return -ENOMEM;
	}
	ts->input = input;

	input->name = "axs-ts";
	input->id.bustype = BUS_I2C;
	input->dev.parent = &ts->client->dev;

	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_capability(input, EV_ABS, ABS_MT_TOUCH_MAJOR);
	input_set_capability(input, EV_ABS, ABS_MT_WIDTH_MAJOR);
	input_set_capability(input, EV_KEY, BTN_TOUCH);

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->x_max - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->y_max - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_WIDTH_MAJOR, 0, 200, 0, 0);

	input_mt_init_slots(input, AXS_MAX_TOUCH_NUM, INPUT_MT_DIRECT);

	input_set_drvdata(input, ts);

	ret = input_register_device(input);
	if (ret) {
		axs_err("Input device registration failed\n");
		input_free_device(input);
		ts->input = NULL;
		return ret;
	}
	return 0;
}

static int axs_ts_probe_entry(struct axs_ts_data *ts)
{
	int ret;

	mutex_init(&ts->report_lock);

	ret = axs_ts_parse_dt(ts);
	if (ret)
		return ret;

	ret = axs_power_on(ts, true);
	if (ret)
		return ret;

	msleep(10);
	axs_reset_proc(120);

	/* factory probe validates the device by reading fw version */
	ret = axs_read_fw_version(ts->client);
	if (ret) {
		axs_err("axs_ts_probe fail\n");
		return -ENODEV;
	}
	axs_dbg("fw version=0x%4x\n", g_axs_fw_ver);

	ret = axs_input_init(ts);
	if (ret)
		return ret;

	ts->buf = devm_kzalloc(&ts->client->dev, AXS_BUF_LEN, GFP_KERNEL);
	if (!ts->buf)
		return -ENOMEM;

	ts->wq = create_singlethread_workqueue("axs_wq");
	if (!ts->wq) {
		axs_err("create axs workqueue fail\n");
		return -ENOMEM;
	}

	ret = devm_request_threaded_irq(&ts->client->dev, ts->irq,
		NULL, axs_ts_interrupt, IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
		"axs_ts", ts);
	if (ret) {
		axs_err("request irq failed\n");
		return ret;
	}
	device_init_wakeup(&ts->client->dev, true);

	fb_register_client(&axs_fb_notifier);

	axs_create_proc_file();

	ts->probe_done = true;
	g_axs_data = ts;

	axs_dbg("axs_ts_probe successfully\n");
	return 0;
}

/* i2c probe: called from the "mediatek,cap_touch" DT node on i2c0 */
static int axs_ts_probe(struct i2c_client *client,
	const struct i2c_device_id *id)
{
	struct axs_ts_data *ts;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		axs_err("I2C not supported\n");
		return -ENODEV;
	}

	ts = devm_kzalloc(&client->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	i2c_set_clientdata(client, ts);

	if (client->addr == 0)
		client->addr = AXS_DEFAULT_I2C_ADDR;

	ret = axs_ts_probe_entry(ts);
	if (ret) {
		axs_err("AxsTech touch screen driver init failed!\n");
		return ret;
	}

	pr_info(LOG_TAG "%s: Touch Screen(I2C BUS) driver prboe...\n", __func__);
	pr_info(LOG_TAG "%s: Driver version: %s\n", __func__, AXS_DRIVER_VERSION);
	return 0;
}

static int axs_ts_remove(struct i2c_client *client)
{
	struct axs_ts_data *ts = i2c_get_clientdata(client);

	if (!ts)
		return 0;

	ts->probe_done = false;
	fb_unregister_client(&axs_fb_notifier);
	axs_release_proc_file();
	if (ts->irq)
		free_irq(ts->irq, ts);
	if (ts->wq)
		destroy_workqueue(ts->wq);
	if (ts->input)
		input_unregister_device(ts->input);
	g_axs_data = NULL;
	return 0;
}

static int axs_ts_suspend(struct device *dev)
{
	if (g_axs_data && g_axs_data->probe_done)
		axs_ts_suspend_entry(g_axs_data);
	return 0;
}

static int axs_ts_resume(struct device *dev)
{
	if (g_axs_data && g_axs_data->probe_done)
		axs_ts_resume_entry(g_axs_data);
	return 0;
}

static const struct dev_pm_ops axs_pm_ops = {
	.suspend = axs_ts_suspend,
	.resume = axs_ts_resume,
};

static const struct i2c_device_id axs_ts_id[] = {
	{"axs_ts", 0},
	{},
};
MODULE_DEVICE_TABLE(i2c, axs_ts_id);

static const struct of_device_id axs_dt_match[] = {
	{ .compatible = "mediatek,cap_touch" },
	{},
};
MODULE_DEVICE_TABLE(of, axs_dt_match);

static struct i2c_driver axs_ts_driver = {
	.probe = axs_ts_probe,
	.remove = axs_ts_remove,
	.id_table = axs_ts_id,
	.driver = {
		.name = "axs_ts",
		.pm = &axs_pm_ops,
		.of_match_table = of_match_ptr(axs_dt_match),
	},
};

/* MTK TPD registration wrapper (factory "Cap touch panel driver") */
static int axs_tpd_local_init(void)
{
	tpd_get_dts_info();
	return 0;
}

static void axs_tpd_suspend(struct device *h)
{
	if (g_axs_data && g_axs_data->probe_done)
		axs_ts_suspend_entry(g_axs_data);
}

static void axs_tpd_resume(struct device *h)
{
	if (g_axs_data && g_axs_data->probe_done)
		axs_ts_resume_entry(g_axs_data);
}

static struct tpd_driver_t axs_tpd_driver = {
	.tpd_device_name = "axs_ts",
	.tpd_local_init = axs_tpd_local_init,
	.suspend = axs_tpd_suspend,
	.resume = axs_tpd_resume,
	.tpd_have_button = 0,
};

static int __init axs_ts_driver_init(void)
{
	int ret;

	/* factory: register the capacitive panel driver with the TPD core */
	ret = tpd_driver_add(&axs_tpd_driver);
	if (ret) {
		pr_err("[AXS ERROR]%s:[TPD]: Add AXS Touch driver failed!!\n",
			__func__);
		return ret;
	}

	/* i2c client comes from the "mediatek,cap_touch" DT node on i2c0 */
	ret = i2c_add_driver(&axs_ts_driver);
	if (ret)
		return ret;

	return 0;
}

static void __exit axs_ts_driver_exit(void)
{
	i2c_del_driver(&axs_ts_driver);
	tpd_driver_remove(&axs_tpd_driver);
}

module_init(axs_ts_driver_init);
module_exit(axs_ts_driver_exit);

MODULE_DESCRIPTION("AXS15260 touch panel driver for MT6765 BF61");
MODULE_AUTHOR("reconstructed from stock BF61 kernel");
MODULE_LICENSE("GPL");
