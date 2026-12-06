// SPDX-License-Identifier: GPL-2.0
/*
 * 3.5 mm jack. this is literally a driver for an audio jack. 
 * they even made THAT work via the modem!! why nokia whyyy
 */

#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/rapuyama-pmic.h>

#define RJ_POLL_MS	250
#define RJ_PLUGGED	512	/* raw below = a plug in */

struct rapuyama_jack {
	u32 channel;
};

static int rapuyama_jack_read(struct rapuyama_jack *rj, bool *in)
{
	u16 raw;
	int ret;

	ret = rapuyama_pmic_adc(rj->channel, &raw);
	if (!ret)
		*in = raw < RJ_PLUGGED;
	return ret;
}

static void rapuyama_jack_poll(struct input_dev *input)
{
	struct rapuyama_jack *rj = input_get_drvdata(input);
	bool in;

	if (rapuyama_jack_read(rj, &in))
		return;
	input_report_switch(input, SW_HEADPHONE_INSERT, in);
	input_sync(input);
}

static int rapuyama_jack_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rapuyama_jack *rj;
	struct input_dev *input;
	bool in;
	int ret;

	rj = devm_kzalloc(dev, sizeof(*rj), GFP_KERNEL);
	if (!rj)
		return -ENOMEM;
	if (of_property_read_u32(dev->of_node, "nokia,adc-channel", &rj->channel))
		return dev_err_probe(dev, -EINVAL, "no nokia,adc-channel\n");

	ret = rapuyama_jack_read(rj, &in);
	if (ret)
		return dev_err_probe(dev, ret, "no pmic adc\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "rapuyama-jack";
	input->phys = "rapuyama-jack/input0";
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_SW, SW_HEADPHONE_INSERT);
	input_set_drvdata(input, rj);

	ret = input_setup_polling(input, rapuyama_jack_poll);
	if (ret)
		return ret;
	input_set_poll_interval(input, RJ_POLL_MS);

	ret = input_register_device(input);
	if (ret)
		return ret;
	input_report_switch(input, SW_HEADPHONE_INSERT, in);
	input_sync(input);
	dev_info(dev, "adc channel %u, polled every %d ms, %s\n", rj->channel,
		 RJ_POLL_MS, in ? "plugged" : "empty");
	return 0;
}

static const struct of_device_id rapuyama_jack_of_match[] = {
	{ .compatible = "nokia,rapuyama-jack" },
	{ }
};
MODULE_DEVICE_TABLE(of, rapuyama_jack_of_match);

static struct platform_driver rapuyama_jack_driver = {
	.driver = {
		.name = "rapuyama-jack",
		.of_match_table = rapuyama_jack_of_match,
	},
	.probe = rapuyama_jack_probe,
};
module_platform_driver(rapuyama_jack_driver);

MODULE_DESCRIPTION("Nokia E6 (RapuYama) 3.5 mm jack detection on the gazoo pmic adc, polled");
MODULE_LICENSE("GPL");
