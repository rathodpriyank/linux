// SPDX-License-Identifier: GPL-2.0
/*
 * PCI Express Lane Margining at Receiver
 *
 * Lane Margining at Receiver (PCIe r6.0, sec 8.4.4) allows software to
 * determine the voltage and timing margins of each lane on a PCIe link. The
 * extended capability (ID 0x27) is optional for Receivers operating at
 * 16.0 GT/s (Gen4) and 32.0 GT/s (Gen5), and mandatory from 64.0 GT/s (Gen6)
 * onwards.
 *
 * This implementation exposes per-device debugfs entries to read margining
 * capabilities and issue margining commands. No margin command is ever issued
 * from the enumeration path: detection only reads cached link state plus the
 * capability list, so adding a device incurs no additional link traffic or
 * polling delay. All margining I/O is deferred to debugfs access.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/pci.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include "../pci.h"

/* Margin type encodings (PCIe r6.0 Table 4-19) */
#define LMR_TYPE_REPORT_CAPS		0x1
#define LMR_TYPE_REPORT_VOL_STEPS	0x2
#define LMR_TYPE_REPORT_TIM_STEPS	0x3

/* Margin payload bits for the capability report */
#define LMR_CAP_VOL_SUP			BIT(0)
#define LMR_CAP_IND_UD_VOL		BIT(1)
#define LMR_CAP_IND_LR_TIM		BIT(2)
#define LMR_CAP_SAMPLE_MULTI_RCV	BIT(3)
#define LMR_CAP_IND_ERR_SAMPLER		BIT(4)

/* Payload field widths for the step-count reports */
#define LMR_NUM_TIMING_STEPS_MASK	0x3F
#define LMR_NUM_VOLTAGE_STEPS_MASK	0x7F

/* Per-device margining state */
struct pci_margin_dev {
	struct pci_dev *dev;
	u16 cap;		/* LMR capability offset in config space */
	u16 last_status;	/* response of the last margin_cmd write */
	struct dentry *debugfs;	/* debugfs directory */
	struct mutex lock;	/* serialize config-space access + last_status */
};

/* Map a link speed to its PCIe generation number for reporting. */
static int lmr_link_gen(enum pci_bus_speed speed)
{
	if (speed >= PCIE_SPEED_64_0GT)
		return 6;
	if (speed >= PCIE_SPEED_32_0GT)
		return 5;
	return 4;
}

/*
 * Issue a single margin command and return the lane status response.
 * Caller must hold mdev->lock.
 */
static int margin_cmd(struct pci_margin_dev *mdev, u8 rcvno, u8 type,
		      u8 payload, u16 *status)
{
	u16 ctrl;
	u16 sts;
	int timeout = 100;	/* ms */

	ctrl = FIELD_PREP(PCI_LMR_LANE_CTL_RCVNO, rcvno) |
	       FIELD_PREP(PCI_LMR_LANE_CTL_TYPE, type) |
	       FIELD_PREP(PCI_LMR_LANE_CTL_PAYLOAD, payload);

	pci_write_config_word(mdev->dev, mdev->cap + PCI_LMR_LANE_CTL, ctrl);

	/* Poll for the response — Receiver echoes the command fields */
	while (timeout--) {
		pci_read_config_word(mdev->dev, mdev->cap + PCI_LMR_LANE_STS,
				     &sts);
		if ((sts & PCI_LMR_LANE_STS_RCVNO) ==
		    FIELD_PREP(PCI_LMR_LANE_STS_RCVNO, rcvno) &&
		    (sts & PCI_LMR_LANE_STS_TYPE) ==
		    FIELD_PREP(PCI_LMR_LANE_STS_TYPE, type))
			break;
		usleep_range(1000, 2000);
	}

	if (timeout < 0)
		return -ETIMEDOUT;

	*status = sts;
	return 0;
}

/*
 * Issue a "report" margin command on receiver 0 and return its payload.
 * Takes mdev->lock for the duration of the config-space exchange.
 */
static int margin_report(struct pci_margin_dev *mdev, u8 type, u8 *payload)
{
	u16 sts;
	int ret;

	mutex_lock(&mdev->lock);
	ret = margin_cmd(mdev, 0, type, 0, &sts);
	mutex_unlock(&mdev->lock);
	if (ret)
		return ret;

	*payload = FIELD_GET(PCI_LMR_LANE_STS_PAYLOAD, sts);
	return 0;
}

/* --- read-only debugfs files (seq_file) --- */

static int margin_caps_show(struct seq_file *s, void *unused)
{
	u8 payload;
	int ret;

	ret = margin_report(s->private, LMR_TYPE_REPORT_CAPS, &payload);
	if (ret)
		return ret;

	seq_printf(s, "voltage_supported: %u\n", !!(payload & LMR_CAP_VOL_SUP));
	seq_printf(s, "ind_up_down_voltage: %u\n", !!(payload & LMR_CAP_IND_UD_VOL));
	seq_printf(s, "ind_left_right_timing: %u\n", !!(payload & LMR_CAP_IND_LR_TIM));
	seq_printf(s, "sample_multi_receiver: %u\n", !!(payload & LMR_CAP_SAMPLE_MULTI_RCV));
	seq_printf(s, "ind_error_sampler: %u\n", !!(payload & LMR_CAP_IND_ERR_SAMPLER));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(margin_caps);

static int margin_num_timing_steps_show(struct seq_file *s, void *unused)
{
	u8 payload;
	int ret;

	ret = margin_report(s->private, LMR_TYPE_REPORT_TIM_STEPS, &payload);
	if (ret)
		return ret;

	seq_printf(s, "%u\n", payload & LMR_NUM_TIMING_STEPS_MASK);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(margin_num_timing_steps);

static int margin_num_voltage_steps_show(struct seq_file *s, void *unused)
{
	u8 payload;
	int ret;

	ret = margin_report(s->private, LMR_TYPE_REPORT_VOL_STEPS, &payload);
	if (ret)
		return ret;

	seq_printf(s, "%u\n", payload & LMR_NUM_VOLTAGE_STEPS_MASK);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(margin_num_voltage_steps);

static int margin_port_status_show(struct seq_file *s, void *unused)
{
	struct pci_margin_dev *mdev = s->private;
	u16 port_sts;

	pci_read_config_word(mdev->dev, mdev->cap + PCI_LMR_PORT_STS, &port_sts);

	seq_printf(s, "margin_ready: %u\n",
		   !!(port_sts & PCI_LMR_PORT_STS_MARGIN_READY));
	seq_printf(s, "software_ready: %u\n",
		   !!(port_sts & PCI_LMR_PORT_STS_SW_READY));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(margin_port_status);

/* --- debugfs file_operations: margin command (read/write) --- */

/*
 * Write "rcvno type payload" to issue an arbitrary margin command; the raw
 * lane status response is cached and can be read back from the same file.
 *
 * Example: echo "0 3 10" > /sys/kernel/debug/pcie_lmr_<dev>/margin_cmd
 *          cat /sys/kernel/debug/pcie_lmr_<dev>/margin_cmd
 *          reads: "status: 0x1234"
 */
static ssize_t margin_cmd_write(struct file *file, const char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct pci_margin_dev *mdev = file->private_data;
	unsigned int rcvno, type, payload;
	u16 port_sts, sts;
	char buf[32];
	int ret;

	if (count >= sizeof(buf))
		return -EINVAL;

	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;

	buf[count] = '\0';

	if (sscanf(buf, "%u %u %u", &rcvno, &type, &payload) != 3)
		return -EINVAL;

	if (rcvno > 6 || type > 7 || payload > 0xFF)
		return -EINVAL;

	mutex_lock(&mdev->lock);
	/* Only issue commands to a Receiver that reports it is ready. */
	pci_read_config_word(mdev->dev, mdev->cap + PCI_LMR_PORT_STS, &port_sts);
	if (!(port_sts & PCI_LMR_PORT_STS_MARGIN_READY))
		ret = -EBUSY;
	else
		ret = margin_cmd(mdev, rcvno, type, payload, &sts);
	if (!ret)
		mdev->last_status = sts;
	mutex_unlock(&mdev->lock);
	if (ret)
		return ret;

	return count;
}

static ssize_t margin_cmd_read(struct file *file, char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	struct pci_margin_dev *mdev = file->private_data;
	char buf[32];
	u16 sts;
	int len;

	mutex_lock(&mdev->lock);
	sts = mdev->last_status;
	mutex_unlock(&mdev->lock);

	len = scnprintf(buf, sizeof(buf), "status: 0x%04x\n", sts);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations margin_cmd_fops = {
	.open	= simple_open,
	.read	= margin_cmd_read,
	.write	= margin_cmd_write,
};

/* --- Initialization / teardown --- */

static void pci_margin_debugfs_init(struct pci_margin_dev *mdev)
{
	char dirname[64];

	snprintf(dirname, sizeof(dirname), "pcie_lmr_%s",
		 dev_name(&mdev->dev->dev));

	mdev->debugfs = debugfs_create_dir(dirname, NULL);

	debugfs_create_file("capabilities", 0444, mdev->debugfs, mdev,
			    &margin_caps_fops);
	debugfs_create_file("num_timing_steps", 0444, mdev->debugfs, mdev,
			    &margin_num_timing_steps_fops);
	debugfs_create_file("num_voltage_steps", 0444, mdev->debugfs, mdev,
			    &margin_num_voltage_steps_fops);
	debugfs_create_file("port_status", 0444, mdev->debugfs, mdev,
			    &margin_port_status_fops);
	debugfs_create_file("margin_cmd", 0600, mdev->debugfs, mdev,
			    &margin_cmd_fops);
}

/*
 * pci_lmr_init() - Detect and initialise Lane Margining for a PCIe device.
 *
 * Called from pci_init_capabilities() during device enumeration. If the
 * device supports at least Gen4 (16.0 GT/s) and advertises the Lane
 * Margining at Receiver extended capability, allocate the per-device
 * margining state and create debugfs entries.
 *
 * Lane Margining is optional for Gen4/Gen5 and mandatory from Gen6 onwards,
 * so a missing capability is only flagged on Gen6+ hardware.
 */
void pci_lmr_init(struct pci_dev *dev)
{
	struct pci_margin_dev *mdev;
	enum pci_bus_speed speed;
	u16 lmr;

	/* Cheapest checks first to keep the enumeration path fast. */
	if (!pci_is_pcie(dev))
		return;

	/*
	 * Lane Margining at Receiver is only defined for devices capable of
	 * 16.0 GT/s (Gen4) or higher data rates. Skip anything slower before
	 * walking the extended capability list.
	 */
	speed = pcie_get_speed_cap(dev);
	if (speed < PCIE_SPEED_16_0GT)
		return;

	lmr = pci_find_ext_capability(dev, PCI_EXT_CAP_ID_LMR);
	if (!lmr) {
		/* Gen6+ devices are required to implement LMR. */
		if (speed >= PCIE_SPEED_64_0GT)
			pci_warn(dev, "Gen6+ device missing mandatory Lane Margining capability\n");
		return;
	}

	mdev = kzalloc(sizeof(*mdev), GFP_KERNEL);
	if (!mdev)
		return;

	mdev->dev = dev;
	mdev->cap = lmr;
	mutex_init(&mdev->lock);

	pci_margin_debugfs_init(mdev);

	dev->lmr = mdev;

	pci_info(dev, "Lane Margining at Receiver (Gen%u) capability detected\n",
		 lmr_link_gen(speed));
}

void pci_lmr_exit(struct pci_dev *dev)
{
	struct pci_margin_dev *mdev = dev->lmr;

	if (!mdev)
		return;

	debugfs_remove_recursive(mdev->debugfs);
	mutex_destroy(&mdev->lock);
	kfree(mdev);
	dev->lmr = NULL;
}
