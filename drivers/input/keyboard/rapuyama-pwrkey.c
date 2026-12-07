// SPDX-License-Identifier: GPL-2.0
/*
 * E6 power key, on the gazoo pmic
 */

#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/soc/rapuyama-pmic.h>

#define RP_POLL_MS	100

static void rapuyama_pwrkey_poll(struct input_dev *input)
{
	bool down;

	if (rapuyama_pmic_pwrkey(&down))
		return;
	input_report_key(input, KEY_POWER, down);
	input_sync(input);
}

static int rapuyama_pwrkey_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct input_dev *input;
	bool down;
	int ret;

	ret = rapuyama_pmic_pwrkey(&down);
	if (ret)
		return dev_err_probe(dev, ret, "no pmic\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "rapuyama-pwrkey";
	input->phys = "rapuyama-pwrkey/input0";
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_KEY, KEY_POWER);

	ret = input_setup_polling(input, rapuyama_pwrkey_poll);
	if (ret)
		return ret;
	input_set_poll_interval(input, RP_POLL_MS);

	ret = input_register_device(input);
	if (ret)
		return ret;
	dev_info(dev, "polled every %d ms, key %s\n", RP_POLL_MS,
		 down ? "down" : "up");
	return 0;
}

static const struct of_device_id rapuyama_pwrkey_of_match[] = {
	{ .compatible = "nokia,rapuyama-pwrkey" },
	{ }
};
MODULE_DEVICE_TABLE(of, rapuyama_pwrkey_of_match);

static struct platform_driver rapuyama_pwrkey_driver = {
	.driver = {
		.name = "rapuyama-pwrkey",
		.of_match_table = rapuyama_pwrkey_of_match,
	},
	.probe = rapuyama_pwrkey_probe,
};
module_platform_driver(rapuyama_pwrkey_driver);

MODULE_DESCRIPTION("Nokia E6 (RapuYama) power key on the gazoo pmic, polled");
MODULE_LICENSE("GPL");
