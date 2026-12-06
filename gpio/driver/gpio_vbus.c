// SPDX-License-Identifier: GPL-2.0
/*
 * gpio_vbus - dynamic GPIO character devices, "virtual buses" and
 *             bus-value -> input-key rules.
 *
 * Control devices (write-only, created at module load):
 *   /dev/gpio_create      "<name>:<pin>[:r|w]"         -> /dev/<name>
 *   /dev/gpio_delete      "<name>"                     delete a GPIO device
 *                         "gpiobus<id>"                delete a virtual bus
 *                         "rule:<bus>:<value>:<code>"  delete a bus->key rule
 *                         "evrule:<key>:<bus>:<value>" delete a key->bus rule
 *   /dev/gpio_bus_create  "<id>:<p1>,<p2>,...,<pN>[:r|w]" -> /dev/gpiobus<id>
 *   /dev/gpio_rule        "<bus>:<value>:<code>"       add bus-value -> key rule
 *                         (bus must be readable)
 *   /dev/gpio_event_rule  "<event_key>:<vbus_id>:<value>"
 *                         when key <event_key> is pressed on any input
 *                         device, write <value> to virtual bus <vbus_id>
 *                         (bus must be writable)
 *
 * <pin> is "<offset>" (line offset on the chip named by the 'gpiochip'
 * module parameter) or "<chip_label>:<offset>". Chip labels are listed in
 * /sys/class/gpio/gpiochipN/label or by `gpioinfo`. Pins are acquired through
 * the GPIO descriptor consumer API (gpiod_get_index() via a lookup table).
 *
 * Mode (fixed at creation, default "r"):
 *   r  readable: pins are requested as inputs; the device can be read, writes
 *      fail with -EPERM. Readable buses may be the source of bus->key rules.
 *   w  writable: pins are requested as outputs (driven low initially); the
 *      device can be written, reads fail with -EPERM. Writable buses may be
 *      the target of key->bus rules.
 *
 * Per-pin device: read -> "0\n"/"1\n"; write "0"/"1".
 * Bus device:     read -> decimal value; write decimal value.
 *                 The FIRST pin in the list is the most significant bit.
 *
 * Bus->key rules: every poll_ms a readable bus is sampled. A value counts only
 * once it has been stable for debounce_ms (pins rarely change simultaneously).
 * While the stable value equals <value>, KEY <code> is held (pressed on match,
 * released when the value changes).
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/kref.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/machine.h>
#include <linux/platform_device.h>
#include <linux/input.h>
#include <linux/workqueue.h>
#include <linux/ctype.h>
#include <linux/string.h>
#include <linux/err.h>
#include <linux/kfifo.h>
#include <linux/spinlock.h>

#define NAME_CREATE	"gpio_create"
#define NAME_DELETE	"gpio_delete"
#define NAME_BUS	"gpio_bus_create"
#define NAME_RULE	"gpio_rule"
#define NAME_EVRULE	"gpio_event_rule"

#define MAX_NAME	31
#define MAX_BUS_PINS	64
#define CMD_MAX		256

static unsigned int poll_ms = 20;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "Virtual bus polling period in ms (default 20)");

static bool debug;
module_param(debug, bool, 0644);
MODULE_PARM_DESC(debug, "Log bus value changes and rule matches to the kernel log");
#define vdbg(fmt, ...) \
	do { if (debug) pr_info("gpio_vbus: " fmt, ##__VA_ARGS__); } while (0)

static unsigned int debounce_ms = 30;
module_param(debounce_ms, uint, 0644);
MODULE_PARM_DESC(debounce_ms, "Readable bus value must be stable this long (ms) before rules see it (default 30)");

static char *default_chip;
module_param_named(gpiochip, default_chip, charp, 0444);
MODULE_PARM_DESC(gpiochip,
		 "Label of the gpio chip used when a pin is given as a bare offset");

static bool ev_from_self;
module_param(ev_from_self, bool, 0444);
MODULE_PARM_DESC(ev_from_self,
		 "Also react to keys emitted by this driver's own input device (load time only; may loop)");

static DEFINE_MUTEX(g_lock);		/* protects the lists below */
static LIST_HEAD(gpio_devs);
static LIST_HEAD(bus_devs);
static LIST_HEAD(rules);
static struct input_dev *idev;
static struct delayed_work poll_work;
static struct platform_device *vbus_pdev;	/* consumer device for gpiod_get() */

/* key-event -> bus-write rules. Matched in atomic (input event) context, so
 * they live under a spinlock and actions are deferred to a work item. */
struct ev_rule {
	struct list_head node;
	unsigned int code;
	unsigned int bus_id;
	u64 value;
};

struct ev_action {
	unsigned int bus_id;
	u64 value;
};

static DEFINE_SPINLOCK(ev_lock);	/* protects ev_rules and ev_fifo */
static LIST_HEAD(ev_rules);
static DEFINE_KFIFO(ev_fifo, struct ev_action, 64);
static struct work_struct ev_work;

/* ---------------------------------------------------------------- types */

struct gpio_dev {
	struct list_head node;
	struct miscdevice misc;
	char name[MAX_NAME + 1];
	struct gpio_desc *desc;
	bool writable;
	bool dead;
	struct mutex lock;
	struct kref ref;
};

struct bus_dev {
	struct list_head node;
	struct miscdevice misc;
	char name[MAX_NAME + 1];
	unsigned int id;
	struct gpio_desc *pins[MAX_BUS_PINS];
	unsigned int npins;
	bool writable;
	u64 raw;		/* last sampled value (poll_fn only) */
	unsigned int raw_cnt;	/* consecutive samples equal to raw */
	u64 stable;		/* last debounced value (poll_fn only) */
	bool have_stable;
	bool dead;
	struct mutex lock;
	struct kref ref;
};

struct rule {
	struct list_head node;
	unsigned int bus_id;
	u64 value;
	unsigned int code;
	bool active;
};

/* -------------------------------------------------------------- helpers */

static char *get_cmd(const char __user *u, size_t len, char *buf)
{
	if (!len || len >= CMD_MAX)
		return ERR_PTR(-EINVAL);
	if (copy_from_user(buf, u, len))
		return ERR_PTR(-EFAULT);
	buf[len] = '\0';
	return strim(buf);
}

static bool valid_name(const char *s)
{
	size_t n = strlen(s), i;

	if (!n || n > MAX_NAME)
		return false;
	for (i = 0; i < n; i++)
		if (!isalnum(s[i]) && s[i] != '_' && s[i] != '-')
			return false;
	return true;
}

/* g_lock must be held */
static bool name_in_use(const char *name)
{
	struct gpio_dev *g;
	struct bus_dev *b;

	if (!strcmp(name, NAME_CREATE) || !strcmp(name, NAME_DELETE) ||
	    !strcmp(name, NAME_BUS) || !strcmp(name, NAME_RULE) ||
	    !strcmp(name, NAME_EVRULE))
		return true;
	list_for_each_entry(g, &gpio_devs, node)
		if (!strcmp(g->name, name))
			return true;
	list_for_each_entry(b, &bus_devs, node)
		if (!strcmp(b->name, name))
			return true;
	return false;
}

static struct gpio_dev *find_gpio(const char *name)
{
	struct gpio_dev *g;

	list_for_each_entry(g, &gpio_devs, node)
		if (!strcmp(g->name, name))
			return g;
	return NULL;
}

static struct bus_dev *find_bus(unsigned int id)
{
	struct bus_dev *b;

	list_for_each_entry(b, &bus_devs, node)
		if (b->id == id)
			return b;
	return NULL;
}

struct pin_spec {
	const char *chip;	/* gpio chip label */
	u16 offset;		/* line offset within the chip */
};

/* "<offset>" or "<chip_label>:<offset>"; s is modified, chip points into it */
static int parse_pin(char *s, struct pin_spec *p)
{
	char *colon;

	s = strim(s);
	colon = strrchr(s, ':');
	if (colon) {
		*colon++ = '\0';
		p->chip = strim(s);
		s = colon;
	} else {
		p->chip = default_chip;
	}
	if (!p->chip || !*p->chip) {
		pr_warn("gpio_vbus: no gpio chip given and no gpiochip= parameter set\n");
		return -EINVAL;
	}
	if (kstrtou16(strim(s), 10, &p->offset))
		return -EINVAL;
	return 0;
}

/*
 * Acquire @n lines with @flags (GPIOD_IN or GPIOD_OUT_LOW). A temporary lookup table maps (chip label,
 * offset) to the consumer device; it exists only for the duration of this call
 * (callers hold g_lock, so only one table is ever registered at a time).
 */
static int request_pins(const struct pin_spec *spec, unsigned int n,
			struct gpio_desc **descs, const char *label,
			enum gpiod_flags flags)
{
	struct gpiod_lookup_table *t;
	unsigned int i;
	int ret = 0;

	t = kzalloc(struct_size(t, table, n + 1), GFP_KERNEL);	/* +1: terminator */
	if (!t)
		return -ENOMEM;
	t->dev_id = dev_name(&vbus_pdev->dev);
	for (i = 0; i < n; i++) {
		t->table[i].key = spec[i].chip;
		t->table[i].chip_hwnum = spec[i].offset;
		t->table[i].idx = i;
		t->table[i].con_id = "pin";
		t->table[i].flags = GPIO_ACTIVE_HIGH;
	}
	gpiod_add_lookup_table(t);

	for (i = 0; i < n; i++) {
		descs[i] = gpiod_get_index(&vbus_pdev->dev, "pin", i, flags);
		if (IS_ERR(descs[i])) {
			ret = PTR_ERR(descs[i]);
			pr_warn("gpio_vbus: cannot get %s:%u (%d)\n",
				spec[i].chip, spec[i].offset, ret);
			if (ret == -EPROBE_DEFER)	/* chip label not found */
				ret = -ENODEV;
			while (i--)
				gpiod_put(descs[i]);
			break;
		}
		gpiod_set_consumer_name(descs[i], label);
	}

	gpiod_remove_lookup_table(t);
	kfree(t);
	return ret;
}

/* ------------------------------------------------- per-pin device (fops) */

static void gpio_dev_release_mem(struct kref *k)
{
	kfree(container_of(k, struct gpio_dev, ref));
}

static int gpio_fop_open(struct inode *inode, struct file *f)
{
	/* misc_open() put the miscdevice in private_data, under misc_mtx,
	 * so the object cannot have been freed yet. */
	struct gpio_dev *d = container_of(f->private_data, struct gpio_dev, misc);

	kref_get(&d->ref);
	f->private_data = d;
	return 0;
}

static int gpio_fop_release(struct inode *inode, struct file *f)
{
	struct gpio_dev *d = f->private_data;

	kref_put(&d->ref, gpio_dev_release_mem);
	return 0;
}

static ssize_t gpio_fop_read(struct file *f, char __user *ubuf, size_t len,
			     loff_t *ppos)
{
	struct gpio_dev *d = f->private_data;
	char buf[4];
	int v, n;

	if (d->writable)
		return -EPERM;
	if (*ppos)
		return 0;
	mutex_lock(&d->lock);
	if (d->dead) {
		mutex_unlock(&d->lock);
		return -ENODEV;
	}
	v = gpiod_get_value_cansleep(d->desc);
	mutex_unlock(&d->lock);
	if (v < 0)
		return v;
	n = scnprintf(buf, sizeof(buf), "%d\n", !!v);
	return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

static ssize_t gpio_fop_write(struct file *f, const char __user *ubuf,
			      size_t len, loff_t *ppos)
{
	struct gpio_dev *d = f->private_data;
	char buf[CMD_MAX], *s;
	unsigned int v;
	int ret = 0;

	if (!d->writable)
		return -EPERM;
	s = get_cmd(ubuf, len, buf);
	if (IS_ERR(s))
		return PTR_ERR(s);
	if (kstrtouint(s, 10, &v) || v > 1)
		return -EINVAL;

	mutex_lock(&d->lock);
	if (d->dead)
		ret = -ENODEV;
	else
		gpiod_set_value_cansleep(d->desc, v);
	mutex_unlock(&d->lock);
	return ret ? ret : len;
}

static const struct file_operations gpio_fops = {
	.owner = THIS_MODULE,
	.open = gpio_fop_open,
	.release = gpio_fop_release,
	.read = gpio_fop_read,
	.write = gpio_fop_write,
};

/* ------------------------------------------------- virtual bus (fops) */

static void bus_dev_release_mem(struct kref *k)
{
	kfree(container_of(k, struct bus_dev, ref));
}

/* b->lock must NOT be held */
static int bus_read_value(struct bus_dev *b, u64 *out)
{
	u64 val = 0;
	unsigned int i;
	int v, ret = 0;

	mutex_lock(&b->lock);
	if (b->dead) {
		ret = -ENODEV;
		goto out;
	}
	for (i = 0; i < b->npins; i++) {
		v = gpiod_get_value_cansleep(b->pins[i]);
		if (v < 0) {
			ret = v;
			goto out;
		}
		val = (val << 1) | !!v;	/* first pin = MSB */
	}
	*out = val;
out:
	mutex_unlock(&b->lock);
	return ret;
}

static int bus_fop_open(struct inode *inode, struct file *f)
{
	struct bus_dev *b = container_of(f->private_data, struct bus_dev, misc);

	kref_get(&b->ref);
	f->private_data = b;
	return 0;
}

static int bus_fop_release(struct inode *inode, struct file *f)
{
	struct bus_dev *b = f->private_data;

	kref_put(&b->ref, bus_dev_release_mem);
	return 0;
}

static ssize_t bus_fop_read(struct file *f, char __user *ubuf, size_t len,
			    loff_t *ppos)
{
	struct bus_dev *b = f->private_data;
	char buf[32];
	u64 val;
	int ret, n;

	if (b->writable)
		return -EPERM;
	if (*ppos)
		return 0;
	ret = bus_read_value(b, &val);
	if (ret)
		return ret;
	n = scnprintf(buf, sizeof(buf), "%llu\n", val);
	return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

/* Drive the bus pins from <val>; first pin = MSB. b->lock must NOT be held. */
static int bus_write_value(struct bus_dev *b, u64 val)
{
	unsigned int i;
	int ret = 0;

	if (!b->writable)
		return -EPERM;
	mutex_lock(&b->lock);
	if (b->dead) {
		ret = -ENODEV;
		goto out;
	}
	if (b->npins < 64 && (val >> b->npins)) {
		ret = -ERANGE;
		goto out;
	}
	for (i = 0; i < b->npins; i++) {
		int bit = (val >> (b->npins - 1 - i)) & 1;

		gpiod_set_value_cansleep(b->pins[i], bit);
	}
out:
	mutex_unlock(&b->lock);
	return ret;
}

static ssize_t bus_fop_write(struct file *f, const char __user *ubuf,
			     size_t len, loff_t *ppos)
{
	struct bus_dev *b = f->private_data;
	char buf[CMD_MAX], *s;
	u64 val;
	int ret;

	s = get_cmd(ubuf, len, buf);
	if (IS_ERR(s))
		return PTR_ERR(s);
	if (kstrtou64(s, 10, &val))
		return -EINVAL;

	ret = bus_write_value(b, val);
	return ret ? ret : len;
}

static const struct file_operations bus_fops = {
	.owner = THIS_MODULE,
	.open = bus_fop_open,
	.release = bus_fop_release,
	.read = bus_fop_read,
	.write = bus_fop_write,
};

/* ------------------------------------------------- removal (g_lock held) */

static void remove_gpio_dev(struct gpio_dev *d)
{
	list_del(&d->node);
	misc_deregister(&d->misc);
	mutex_lock(&d->lock);
	d->dead = true;
	gpiod_put(d->desc);
	d->desc = NULL;
	mutex_unlock(&d->lock);
	kref_put(&d->ref, gpio_dev_release_mem);
}

static void remove_rule(struct rule *r)
{
	if (r->active) {
		input_report_key(idev, r->code, 0);
		input_sync(idev);
	}
	list_del(&r->node);
	kfree(r);
}

static void remove_ev_rule(struct ev_rule *r)
{
	unsigned long flags;

	spin_lock_irqsave(&ev_lock, flags);
	list_del(&r->node);
	spin_unlock_irqrestore(&ev_lock, flags);
	kfree(r);
}

static void remove_bus_dev(struct bus_dev *b)
{
	struct rule *r, *tmp;
	struct ev_rule *er, *etmp;
	unsigned int i;

	list_for_each_entry_safe(er, etmp, &ev_rules, node)
		if (er->bus_id == b->id)
			remove_ev_rule(er);

	list_for_each_entry_safe(r, tmp, &rules, node)
		if (r->bus_id == b->id)
			remove_rule(r);

	list_del(&b->node);
	misc_deregister(&b->misc);
	mutex_lock(&b->lock);
	b->dead = true;
	for (i = 0; i < b->npins; i++)
		gpiod_put(b->pins[i]);
	mutex_unlock(&b->lock);
	kref_put(&b->ref, bus_dev_release_mem);
}

/* ---------------------------------------------------- control handlers */

/* "<event_key>:<vbus_id>:<value>" (s is modified) */
static int parse_ev(char *s, unsigned int *code, unsigned int *bus, u64 *val)
{
	char *a = strsep(&s, ":"), *b = strsep(&s, ":"), *c = strsep(&s, ":");

	if (!a || !b || !c || s)
		return -EINVAL;
	if (kstrtouint(a, 10, code) || kstrtouint(b, 10, bus) ||
	    kstrtou64(c, 10, val))
		return -EINVAL;
	return 0;
}

/* g_lock must be held (ev_rules is only modified under g_lock + ev_lock) */
static struct ev_rule *find_ev_rule(unsigned int code, unsigned int bus, u64 val)
{
	struct ev_rule *r;

	list_for_each_entry(r, &ev_rules, node)
		if (r->code == code && r->bus_id == bus && r->value == val)
			return r;
	return NULL;
}

/* Strip an optional trailing ":r" / ":w" from s. Default is readable. */
static void split_mode(char *s, bool *writable)
{
	char *c = strrchr(s, ':');
	char *m;

	*writable = false;
	if (!c)
		return;
	m = strim(c + 1);
	if (!strcmp(m, "r") || !strcmp(m, "w")) {
		*writable = (m[0] == 'w');
		*c = '\0';
	}
}

/* "<name>:<pin>[:r|w]" */
static int h_create(char *cmd)
{
	struct gpio_dev *d;
	struct pin_spec spec;
	char *pin;
	bool writable;
	int ret;

	pin = strchr(cmd, ':');
	if (!pin)
		return -EINVAL;
	*pin++ = '\0';
	if (!valid_name(cmd))
		return -EINVAL;
	split_mode(pin, &writable);
	ret = parse_pin(pin, &spec);
	if (ret)
		return ret;

	mutex_lock(&g_lock);
	if (name_in_use(cmd)) {
		ret = -EEXIST;
		goto out;
	}
	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d) {
		ret = -ENOMEM;
		goto out;
	}
	strscpy(d->name, cmd, sizeof(d->name));
	mutex_init(&d->lock);
	kref_init(&d->ref);
	d->writable = writable;

	ret = request_pins(&spec, 1, &d->desc, d->name,
			   writable ? GPIOD_OUT_LOW : GPIOD_IN);
	if (ret)
		goto err_free;

	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = d->name;
	d->misc.fops = &gpio_fops;
	d->misc.mode = 0660;
	ret = misc_register(&d->misc);
	if (ret)
		goto err_gpio;

	list_add_tail(&d->node, &gpio_devs);
	mutex_unlock(&g_lock);
	return 0;

err_gpio:
	gpiod_put(d->desc);
err_free:
	kfree(d);
out:
	mutex_unlock(&g_lock);
	return ret;
}

/* "<id>:<pin>,<pin>,...[:r|w]" */
static int h_bus_create(char *cmd)
{
	struct pin_spec specs[MAX_BUS_PINS];
	struct bus_dev *b;
	char *list, *tok;
	unsigned int id, i, npins = 0;
	bool writable;
	int ret;

	list = strchr(cmd, ':');
	if (!list)
		return -EINVAL;
	*list++ = '\0';
	if (kstrtouint(cmd, 10, &id))
		return -EINVAL;
	split_mode(list, &writable);

	while ((tok = strsep(&list, ",")) != NULL) {
		if (npins >= MAX_BUS_PINS)
			return -EINVAL;
		ret = parse_pin(tok, &specs[npins]);
		if (ret)
			return ret;
		npins++;
	}
	if (!npins)
		return -EINVAL;

	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	mutex_init(&b->lock);
	kref_init(&b->ref);
	b->id = id;
	b->npins = npins;
	b->writable = writable;
	scnprintf(b->name, sizeof(b->name), "gpiobus%u", id);

	mutex_lock(&g_lock);
	if (find_bus(id) || name_in_use(b->name)) {
		ret = -EEXIST;
		goto err_unlock;
	}
	ret = request_pins(specs, npins, b->pins, b->name,
			   writable ? GPIOD_OUT_LOW : GPIOD_IN);
	if (ret)
		goto err_unlock;

	b->misc.minor = MISC_DYNAMIC_MINOR;
	b->misc.name = b->name;
	b->misc.fops = &bus_fops;
	b->misc.mode = 0660;
	ret = misc_register(&b->misc);
	if (ret)
		goto err_pins;

	list_add_tail(&b->node, &bus_devs);
	mutex_unlock(&g_lock);
	return 0;

err_pins:
	for (i = 0; i < npins; i++)
		gpiod_put(b->pins[i]);
err_unlock:
	mutex_unlock(&g_lock);
	kfree(b);
	return ret;
}

static struct input_dev *alloc_idev(void)
{
	struct input_dev *d = input_allocate_device();

	if (!d)
		return NULL;
	d->name = "gpio-vbus-keys";
	d->id.bustype = BUS_VIRTUAL;
	__set_bit(EV_KEY, d->evbit);
	return d;
}

/*
 * Make sure the input device advertises @code. g_lock must be held.
 *
 * Key capabilities are only evaluated when an input device is registered: the
 * kbd (console) handler, udev/libinput and the desktop decide whether a device
 * is interesting at that moment. A key added later with input_set_capability()
 * is therefore invisible to them. So a new key is added by registering a
 * replacement device that already has it, then removing the old one (which
 * releases any keys it still held).
 */
static int idev_add_key(unsigned int code)
{
	struct input_dev *old = idev, *n;
	struct rule *r;
	int ret;

	if (test_bit(code, old->keybit))
		return 0;

	n = alloc_idev();
	if (!n)
		return -ENOMEM;
	memcpy(n->keybit, old->keybit, sizeof(n->keybit));
	__set_bit(code, n->keybit);

	idev = n;		/* before registering, so ev_match() skips it */
	ret = input_register_device(n);
	if (ret) {
		idev = old;
		input_free_device(n);
		return ret;
	}
	input_unregister_device(old);

	/* keys held on the old device are held on the new one too */
	list_for_each_entry(r, &rules, node)
		if (r->active)
			input_report_key(n, r->code, 1);
	input_sync(n);
	vdbg("input device re-registered, now advertises key %u\n", code);
	return 0;
}

/* "<bus>:<value>:<code>" (s is modified) */
static int parse_rule(char *s, unsigned int *bus, u64 *val, unsigned int *code)
{
	char *a = strsep(&s, ":"), *b = strsep(&s, ":"), *c = strsep(&s, ":");

	if (!a || !b || !c || s)
		return -EINVAL;
	if (kstrtouint(a, 10, bus) || kstrtou64(b, 10, val) ||
	    kstrtouint(c, 10, code))
		return -EINVAL;
	return 0;
}

static struct rule *find_rule(unsigned int bus, u64 val, unsigned int code)
{
	struct rule *r;

	list_for_each_entry(r, &rules, node)
		if (r->bus_id == bus && r->value == val && r->code == code)
			return r;
	return NULL;
}

static int h_rule(char *cmd)
{
	struct bus_dev *b;
	struct rule *r;
	unsigned int bus, code;
	u64 val;
	int ret = 0;

	ret = parse_rule(cmd, &bus, &val, &code);
	if (ret)
		return ret;
	if (code == 0 || code > KEY_MAX)
		return -EINVAL;

	mutex_lock(&g_lock);
	b = find_bus(bus);
	if (!b) {
		ret = -ENOENT;
		goto out;
	}
	if (b->writable) {
		ret = -EOPNOTSUPP;	/* source bus must be readable */
		goto out;
	}
	if (b->npins < 64 && (val >> b->npins)) {
		ret = -ERANGE;
		goto out;
	}
	if (find_rule(bus, val, code)) {
		ret = -EEXIST;
		goto out;
	}
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r) {
		ret = -ENOMEM;
		goto out;
	}
	r->bus_id = bus;
	r->value = val;
	r->code = code;

	/* advertise the key capability (re-registers the input device if new) */
	ret = idev_add_key(code);
	if (ret) {
		kfree(r);
		goto out;
	}
	list_add_tail(&r->node, &rules);
	vdbg("rule added: bus %u == %llu -> key %u\n", bus, val, code);
out:
	mutex_unlock(&g_lock);
	return ret;
}

/* "<event_key>:<vbus_id>:<value>" */
static int h_ev_rule(char *cmd)
{
	struct bus_dev *b;
	struct ev_rule *r;
	unsigned int code, bus;
	unsigned long flags;
	u64 val;
	int ret;

	ret = parse_ev(cmd, &code, &bus, &val);
	if (ret)
		return ret;
	if (code == 0 || code > KEY_MAX)
		return -EINVAL;

	mutex_lock(&g_lock);
	b = find_bus(bus);
	if (!b) {
		ret = -ENOENT;
		goto out;
	}
	if (!b->writable) {
		ret = -EOPNOTSUPP;	/* target bus must be writable */
		goto out;
	}
	if (b->npins < 64 && (val >> b->npins)) {
		ret = -ERANGE;
		goto out;
	}
	if (find_ev_rule(code, bus, val)) {
		ret = -EEXIST;
		goto out;
	}
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r) {
		ret = -ENOMEM;
		goto out;
	}
	r->code = code;
	r->bus_id = bus;
	r->value = val;

	spin_lock_irqsave(&ev_lock, flags);
	list_add_tail(&r->node, &ev_rules);
	spin_unlock_irqrestore(&ev_lock, flags);
out:
	mutex_unlock(&g_lock);
	return ret;
}

static int h_delete(char *cmd)
{
	struct gpio_dev *g;
	struct bus_dev *b;
	unsigned int id, code, bus;
	u64 val;
	int ret = 0;

	mutex_lock(&g_lock);
	if (!strncmp(cmd, "evrule:", 7)) {
		struct ev_rule *er;

		ret = parse_ev(cmd + 7, &code, &bus, &val);
		if (!ret) {
			er = find_ev_rule(code, bus, val);
			if (er)
				remove_ev_rule(er);
			else
				ret = -ENOENT;
		}
	} else if (!strncmp(cmd, "rule:", 5)) {
		struct rule *r;

		ret = parse_rule(cmd + 5, &bus, &val, &code);
		if (!ret) {
			r = find_rule(bus, val, code);
			if (r)
				remove_rule(r);
			else
				ret = -ENOENT;
		}
	} else if ((g = find_gpio(cmd)) != NULL) {
		remove_gpio_dev(g);
	} else if (!strncmp(cmd, "gpiobus", 7) &&
		   !kstrtouint(cmd + 7, 10, &id) && (b = find_bus(id))) {
		remove_bus_dev(b);
	} else {
		ret = -ENOENT;
	}
	mutex_unlock(&g_lock);
	return ret;
}

/* ------------------------------------------------------ control devices */

struct ctl_dev {
	struct miscdevice misc;
	int (*handle)(char *cmd);
};

static ssize_t ctl_write(struct file *f, const char __user *ubuf, size_t len,
			 loff_t *ppos)
{
	struct ctl_dev *c = container_of(f->private_data, struct ctl_dev, misc);
	char buf[CMD_MAX], *s;
	int ret;

	s = get_cmd(ubuf, len, buf);
	if (IS_ERR(s))
		return PTR_ERR(s);
	ret = c->handle(s);
	return ret < 0 ? ret : len;
}

static const struct file_operations ctl_fops = {
	.owner = THIS_MODULE,
	.write = ctl_write,
};

#define CTL(n, h) { .misc = { .minor = MISC_DYNAMIC_MINOR, .name = n, \
			      .fops = &ctl_fops, .mode = 0200 }, .handle = h }

static struct ctl_dev ctl_devs[] = {
	CTL(NAME_CREATE, h_create),
	CTL(NAME_DELETE, h_delete),
	CTL(NAME_BUS, h_bus_create),
	CTL(NAME_RULE, h_rule),
	CTL(NAME_EVRULE, h_ev_rule),
};

/* ------------------------------------------------------------- polling */

static void poll_fn(struct work_struct *w)
{
	struct bus_dev *b;
	struct rule *r;
	u64 val;
	unsigned int need = DIV_ROUND_UP(debounce_ms, poll_ms ? poll_ms : 1);

	if (!need)
		need = 1;

	mutex_lock(&g_lock);
	list_for_each_entry(b, &bus_devs, node) {
		if (b->writable || bus_read_value(b, &val))
			continue;

		/* debounce: act only on a value seen on <need> consecutive polls */
		if (b->raw_cnt && val == b->raw) {
			if (b->raw_cnt < need)
				b->raw_cnt++;
		} else {
			b->raw = val;
			b->raw_cnt = 1;
		}
		if (b->raw_cnt < need)
			continue;

		if (!b->have_stable || b->stable != val) {
			vdbg("bus %u stable value %llu\n", b->id, val);
			b->stable = val;
			b->have_stable = true;
		}

		list_for_each_entry(r, &rules, node) {
			bool match;

			if (r->bus_id != b->id)
				continue;
			match = (r->value == val);
			if (match != r->active) {
				r->active = match;
				vdbg("bus %u == %llu: key %u %s\n", b->id, r->value,
				     r->code, match ? "pressed" : "released");
				input_report_key(idev, r->code, match);
				input_sync(idev);
			}
		}
	}
	mutex_unlock(&g_lock);

	schedule_delayed_work(&poll_work, msecs_to_jiffies(poll_ms ? poll_ms : 1));
}

/* ----------------------------------------- input events -> bus writes */

/* Runs in atomic context (dev->event_lock held, IRQs off): only queue. */
static void ev_event(struct input_handle *handle, unsigned int type,
		     unsigned int code, int value)
{
	struct ev_rule *r;
	struct ev_action a;
	unsigned long flags;
	bool queued = false;

	// if (type != EV_KEY || value != 1)	/* key press only, no release/repeat */
	if (type != EV_KEY)
		return;

	spin_lock_irqsave(&ev_lock, flags);
	list_for_each_entry(r, &ev_rules, node) {
		if (r->code != code)
			continue;
		a.bus_id = r->bus_id;
		a.value = value ? r->value : 0;
		if (kfifo_in(&ev_fifo, &a, 1))
			queued = true;
		else
			pr_warn_ratelimited("gpio_vbus: event queue full, action dropped\n");
	}
	spin_unlock_irqrestore(&ev_lock, flags);

	if (queued)
		schedule_work(&ev_work);
}

/* Process context: GPIO access may sleep. Actions run in event order. */
static void ev_work_fn(struct work_struct *w)
{
	struct ev_action a;
	struct bus_dev *b;
	unsigned long flags;
	unsigned int got;

	for (;;) {
		spin_lock_irqsave(&ev_lock, flags);
		got = kfifo_out(&ev_fifo, &a, 1);
		spin_unlock_irqrestore(&ev_lock, flags);
		if (!got)
			break;

		mutex_lock(&g_lock);
		b = find_bus(a.bus_id);	/* bus may have been deleted meanwhile */
		if (b)
			bus_write_value(b, a.value);
		mutex_unlock(&g_lock);
	}
}

static bool ev_match(struct input_handler *handler, struct input_dev *dev)
{
	return dev != idev || ev_from_self;
}

static int ev_connect(struct input_handler *handler, struct input_dev *dev,
		      const struct input_device_id *id)
{
	struct input_handle *handle;
	int err;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "gpio_vbus_ev";

	err = input_register_handle(handle);
	if (err)
		goto err_free;
	err = input_open_device(handle);
	if (err)
		goto err_unreg;
	return 0;

err_unreg:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return err;
}

static void ev_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id ev_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ }
};

static struct input_handler ev_handler = {
	.event = ev_event,
	.match = ev_match,
	.connect = ev_connect,
	.disconnect = ev_disconnect,
	.name = "gpio_vbus_ev",
	.id_table = ev_ids,
};

/* ---------------------------------------------------------- init / exit */

static int __init gpio_vbus_init(void)
{
	int ret, i, done = 0;

	idev = alloc_idev();	/* keys are added as rules are created */
	if (!idev)
		return -ENOMEM;
	ret = input_register_device(idev);
	if (ret) {
		input_free_device(idev);
		return ret;
	}

	/* consumer device that owns all requested GPIO descriptors */
	vbus_pdev = platform_device_register_simple("gpio_vbus", PLATFORM_DEVID_NONE,
						    NULL, 0);
	if (IS_ERR(vbus_pdev)) {
		ret = PTR_ERR(vbus_pdev);
		input_unregister_device(idev);
		return ret;
	}

	INIT_WORK(&ev_work, ev_work_fn);

	for (i = 0; i < ARRAY_SIZE(ctl_devs); i++) {
		ret = misc_register(&ctl_devs[i].misc);
		if (ret)
			goto err;
		done++;
	}

	ret = input_register_handler(&ev_handler);
	if (ret)
		goto err;

	INIT_DELAYED_WORK(&poll_work, poll_fn);
	schedule_delayed_work(&poll_work, msecs_to_jiffies(poll_ms ? poll_ms : 1));
	pr_info("gpio_vbus: loaded\n");
	return 0;

err:
	while (done--)
		misc_deregister(&ctl_devs[done].misc);
	platform_device_unregister(vbus_pdev);
	input_unregister_device(idev);
	return ret;
}

static void __exit gpio_vbus_exit(void)
{
	struct gpio_dev *g, *gt;
	struct bus_dev *b, *bt;
	struct rule *r, *rt;
	struct ev_rule *er, *et;
	int i;

	for (i = 0; i < ARRAY_SIZE(ctl_devs); i++)
		misc_deregister(&ctl_devs[i].misc);
	input_unregister_handler(&ev_handler);
	cancel_work_sync(&ev_work);
	cancel_delayed_work_sync(&poll_work);

	mutex_lock(&g_lock);
	list_for_each_entry_safe(er, et, &ev_rules, node)
		remove_ev_rule(er);
	list_for_each_entry_safe(r, rt, &rules, node)
		remove_rule(r);
	list_for_each_entry_safe(g, gt, &gpio_devs, node)
		remove_gpio_dev(g);
	list_for_each_entry_safe(b, bt, &bus_devs, node)
		remove_bus_dev(b);
	mutex_unlock(&g_lock);

	platform_device_unregister(vbus_pdev);
	input_unregister_device(idev);
}

module_init(gpio_vbus_init);
module_exit(gpio_vbus_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Dynamic GPIO char devices, virtual buses and key rules");
