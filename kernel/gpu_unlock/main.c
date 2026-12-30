// SPDX-License-Identifier: GPL-2.0-only
#include <linux/async.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/suspend.h>

#include "unlock_610.h"
#include "recipes.h"

static char *targets;
module_param(targets, charp, 0444);
MODULE_PARM_DESC(targets, "\"all\" or comma-separated PCI addresses of supported Ampere cards to unlock");

static bool resume = true;
module_param(resume, bool, 0644);
MODULE_PARM_DESC(resume, "Unlock the cards again after resume from suspend, which powers them off (default: on)");

/*
 * AD102 OVR-race prototype watcher. Mode 1 is logonly: a kthread polls the
 * WPR sync registers during the stock driver's GSP boot and logs the
 * transitions (T_gsp, WPR1 lock, margins vs the userspace race defaults in
 * nv-uefi-unlocker diag-unlock.py). It reads BAR0 only and never writes
 * device registers. Boot path only; resume does not spawn it.
 */
static int ovr_watch;
module_param(ovr_watch, int, 0444);
MODULE_PARM_DESC(ovr_watch, "AD102 OVR race prototype: 1=logonly WPR watcher, read-only (default: 0=off)");

#define GU_OVR_WATCH_DEVICE 0x2684 /* AD102 (RTX 4090), prototype scope */
#define GU_WPR_READ_OFFSET 0x001fa814u
#define GU_WPR_WRITE_OFFSET 0x001fa818u
#define GU_WPR1_LO_OFFSET 0x001fa81cu
#define GU_WPR_MAP_LEN 0x200000u /* covers WPR regs at 0x1fa814..0x1fa820 */
#define GU_OVR_WATCH_TIMEOUT_MS 180000
#define GU_OVR_DROP_MS 335 /* userspace race default, for margin logging */

/* A target card. Those unlocked at boot stay listed, with a reference, to be
 * unlocked again after each resume. */
struct card {
	struct list_head node;
	struct gu_device device;
	bool unlocked;
	bool prepared;
	struct task_struct *ovr_watcher;
};

static LIST_HEAD(cards);
static ASYNC_DOMAIN_EXCLUSIVE(unlock_domain);
static struct gpu_unlock_610_shared shared;

/* The next supported NVIDIA card after from, like pci_get_device(). */
static struct pci_dev *next_supported(struct pci_dev *from, const struct gu_card **recipe)
{
	struct pci_dev *pdev = from;

	while ((pdev = pci_get_device(PCI_VENDOR_ID_NVIDIA, PCI_ANY_ID, pdev)))
		if ((*recipe = gu_card_find(pdev->device)))
			return pdev;
	return NULL;
}

static bool ovr_watch_is_tgsp(u32 read, u32 write)
{
	/* Both sync registers must match; the 0x08000e00 transient is rejected. */
	return read == write && (read == 0x08000800u || read == 0x08000f00u);
}

static bool ovr_watch_is_lock(u32 read, u32 write)
{
	/* Sync bits plus the WPR1 lock bit 0x80, both registers in agreement. */
	return read == write && (read == 0x08000880u || read == 0x08000f80u);
}

static void ovr_watch_log(struct pci_dev *pdev, s64 elapsed_ns, const char *what,
			  u32 read, u32 write, u32 wpr1_lo)
{
	pci_info(pdev, "gpu_unlock: ovr-watch +%lld.%03lldms %s READ=%#x WRITE=%#x WPR1_LO=%#x\n",
		 elapsed_ns / 1000000, (elapsed_ns % 1000000) / 1000, what,
		 read, write, wpr1_lo);
}

/*
 * Logonly prototype: poll the WPR sync registers and timestamp the
 * transitions the stock driver's GSP boot produces. Reads BAR0 through a
 * private ioremap (the boot path releases its BAR0 region at handoff and
 * must leave devres empty for the driver). Never writes device registers.
 */
static int ovr_watch_fn(void *data)
{
	struct card *card = data;
	struct pci_dev *pdev = card->device.pdev;
	void __iomem *bar = NULL;
	s64 start = ktime_get_ns(), tgsp = -1, lock = -1;
	u32 prev_read = U32_MAX, prev_write = U32_MAX, prev_lo = U32_MAX;

	if (pci_resource_len(pdev, 0) > GU_WPR_MAP_LEN)
		bar = ioremap(pci_resource_start(pdev, 0), GU_WPR_MAP_LEN);
	if (!bar) {
		pci_err(pdev, "gpu_unlock: ovr-watch cannot map BAR0, watcher exiting\n");
		return -ENODEV;
	}
	pci_info(pdev, "gpu_unlock: ovr-watch logonly watcher started\n");

	while (!kthread_should_stop()) {
		s64 now = ktime_get_ns();
		u32 read, write, lo;

		if (now - start > (s64)GU_OVR_WATCH_TIMEOUT_MS * 1000000) {
			pci_info(pdev, "gpu_unlock: ovr-watch timeout after %dms (tgsp=%s lock=%s)\n",
				 GU_OVR_WATCH_TIMEOUT_MS,
				 tgsp >= 0 ? "seen" : "not seen", lock >= 0 ? "seen" : "not seen");
			break;
		}
		read = readl(bar + GU_WPR_READ_OFFSET);
		write = readl(bar + GU_WPR_WRITE_OFFSET);
		lo = readl(bar + GU_WPR1_LO_OFFSET);
		if (read != prev_read || write != prev_write || lo != prev_lo) {
			s64 elapsed = now - start;

			if (tgsp < 0 && ovr_watch_is_tgsp(read, write)) {
				tgsp = now;
				ovr_watch_log(pdev, elapsed, "T_gsp", read, write, lo);
			} else if (tgsp >= 0 && lock < 0 && ovr_watch_is_lock(read, write)) {
				s64 drop = tgsp + (s64)GU_OVR_DROP_MS * 1000000;

				lock = now;
				ovr_watch_log(pdev, elapsed, "WPR1 LOCK", read, write, lo);
				pci_info(pdev, "gpu_unlock: ovr-watch tgsp->lock %lldms, hypothetical drop(+%dms)->lock margin %lldms\n",
					 (lock - tgsp) / 1000000, GU_OVR_DROP_MS,
					 (lock - drop) / 1000000);
				break;
			} else {
				ovr_watch_log(pdev, elapsed, "WPR change", read, write, lo);
			}
			prev_read = read;
			prev_write = write;
			prev_lo = lo;
		}
		msleep(1);
	}

	iounmap(bar);
	if (lock < 0)
		pci_info(pdev, "gpu_unlock: ovr-watch exiting without WPR1 lock\n");
	return 0;
}

static void maybe_start_ovr_watcher(struct card *card)
{
	if (ovr_watch != 1)
		return;
	if (card->device.pdev->device != GU_OVR_WATCH_DEVICE) {
		pci_info(card->device.pdev,
			 "gpu_unlock: ovr-watch skipped, device %#x is not the AD102 prototype target %#x\n",
			 card->device.pdev->device, GU_OVR_WATCH_DEVICE);
		return;
	}
	card->ovr_watcher = kthread_run(ovr_watch_fn, card, "gpu_unlock-ovr-watch");
	if (IS_ERR(card->ovr_watcher)) {
		pci_err(card->device.pdev, "gpu_unlock: ovr-watch kthread spawn failed (%ld)\n",
			PTR_ERR(card->ovr_watcher));
		card->ovr_watcher = NULL;
	}
}

/* At boot, before nvidia binds the card. Runs concurrently for each card. */
static void unlock_one(void *data, async_cookie_t cookie)
{
	struct card *card = data;
	struct pci_dev *pdev = card->device.pdev;
	int ret;

	pci_dev_lock(pdev);
	ret = pdev->driver ? -EBUSY : gpu_unlock_610_unlock(&card->device, &shared, false);
	pci_dev_unlock(pdev);
	if (ret)
		pci_err(pdev, "gpu_unlock: unlock failed (%d)\n", ret);
	else
		pci_info(pdev, "gpu_unlock: unlocked\n");
	card->unlocked = !ret;
	if (!ret)
		maybe_start_ovr_watcher(card);
}

/* After resume, before nvidia resumes the card it suspended. Losing power in
 * suspend to RAM reset the selectors. Runs concurrently for each card. */
static void unlock_again(void *data, async_cookie_t cookie)
{
	struct card *card = data;
	struct pci_dev *pdev = card->device.pdev;
	bool nvidia;
	int ret = 0;

	pci_dev_lock(pdev);
	nvidia = pdev->driver && !strcmp(pdev->driver->name, "nvidia");
	if (nvidia)
		ret = gpu_unlock_610_unlock(&card->device, &shared, true);
	pci_dev_unlock(pdev);
	if (!nvidia)
		pci_info(pdev, "gpu_unlock: not bound to nvidia, left as is after resume\n");
	else if (ret == -EALREADY)
		pci_info(pdev, "gpu_unlock: still unlocked after resume\n");
	else if (ret)
		pci_err(pdev, "gpu_unlock: unlock after resume failed (%d)\n", ret);
	else
		pci_info(pdev, "gpu_unlock: unlocked again after resume\n");
}

/* Prepare all selected firmware families, then run the ready cards concurrently. */
static void unlock_cards(async_func_t unlock)
{
	struct card *card;
	int ret;

	list_for_each_entry(card, &cards, node) {
		ret = gpu_unlock_610_load_shared(&card->device, &shared);
		card->prepared = !ret;
		if (ret)
			pci_err(card->device.pdev, "gpu_unlock: firmware load failed (%d)\n", ret);
	}
	/* Publish the completed cache only after every selected family is prepared. */
	list_for_each_entry(card, &cards, node) {
		if (card->prepared)
			async_schedule_domain(unlock, card, &unlock_domain);
	}
	async_synchronize_full_domain(&unlock_domain);
	gpu_unlock_610_release_shared(&shared);
}

static void drop_card(struct card *card)
{
	list_del(&card->node);
	pci_dev_put(card->device.pdev);
	kfree(card);
}

/* nvidia resumes its cards from its own notifier, at the default priority 0,
 * once this returns: every card must be finished by then. */
static int gpu_unlock_pm_notify(struct notifier_block *nb, unsigned long event, void *unused)
{
	if (event == PM_POST_SUSPEND && resume)
		unlock_cards(unlock_again);
	return NOTIFY_DONE;
}

static struct notifier_block pm_nb = {
	.notifier_call = gpu_unlock_pm_notify,
	.priority = 1,
};

/* True when the comma-separated targets list names this PCI device. */
static bool listed(const char *name)
{
	const char *entry, *end;

	for (entry = targets; *entry; entry = *end ? end + 1 : end) {
		end = strchrnul(entry, ',');
		if (strlen(name) == end - entry && !strncasecmp(name, entry, end - entry))
			return true;
	}
	return false;
}

static void report_unmatched(void)
{
	const char *entry, *end;
	struct card *card;
	bool matched;

	for (entry = targets; *entry; entry = *end ? end + 1 : end) {
		end = strchrnul(entry, ',');
		matched = false;
		list_for_each_entry(card, &cards, node) {
			const char *name = pci_name(card->device.pdev);

			if (strlen(name) == end - entry && !strncasecmp(name, entry, end - entry)) {
				matched = true;
				break;
			}
		}
		if (!matched)
			pr_err("gpu_unlock: no supported card at \"%.*s\"\n",
			       (int)(end - entry), entry);
	}
}

static int __init gpu_unlock_init(void)
{
	struct pci_dev *pdev = NULL;
	struct card *card, *next;
	const struct gu_card *recipe;
	bool all, enumerated = true;

	/* Loaded ahead of nvidia on every boot; the command line is the opt-in. */
	if (!targets || !*targets)
		return 0;
	all = !strcmp(targets, "all");
	while ((pdev = next_supported(pdev, &recipe))) {
		if (!all && !listed(pci_name(pdev)))
			continue;
		card = kzalloc(sizeof(*card), GFP_KERNEL);
		if (!card) {
			pci_err(pdev, "gpu_unlock: card allocation failed\n");
			enumerated = false;
			pci_dev_put(pdev);
			break;
		}
		card->device.pdev = pci_dev_get(pdev);
		card->device.recipe = recipe;
		list_add_tail(&card->node, &cards);
	}
	if (!all && enumerated)
		report_unmatched();
	/* nvidia loads once this returns: every card must be finished by then. */
	unlock_cards(unlock_one);
	list_for_each_entry_safe(card, next, &cards, node)
		if (!card->unlocked)
			drop_card(card);
	if (!list_empty(&cards))
		register_pm_notifier(&pm_nb);
	return 0;
}

static void __exit gpu_unlock_exit(void)
{
	struct card *card, *next;

	/* Stop watchers first: they hold a BAR0 ioremap and read the device. */
	list_for_each_entry(card, &cards, node)
		if (card->ovr_watcher)
			kthread_stop(card->ovr_watcher);
	if (!list_empty(&cards))
		unregister_pm_notifier(&pm_nb);
	list_for_each_entry_safe(card, next, &cards, node)
		drop_card(card);
}

module_init(gpu_unlock_init);
module_exit(gpu_unlock_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Ampere pre-driver hardware unlock");
MODULE_VERSION("2.0.0");
