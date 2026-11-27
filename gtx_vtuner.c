// SPDX-License-Identifier: GPL-2.0-only
/*
 * GTX port of the vtunerc virtual frontend / software-demux interface.
 * Message definitions from Honza Petrous' vtuner (redblue-pkt/vtuner.driver,
 * 536c68a690d027fcb75aa383c77d2f265b5abd31).
 */
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <media/dmxdev.h>
#include <media/dvb_demux.h>
#include <media/dvb_frontend.h>
#include "vtuner.h"

extern struct dvb_adapter *aml_get_dvb_adapter(void);
extern int aml_dvb_put_adapter(struct dvb_adapter *adapter);
/* Buffered 90 kHz presentation clock exported by the GTX media driver. */
extern void gtx_pcr_file_start(int demux);
extern void gtx_pcr_file_stop(int demux);
extern void gtx_pcr_file_update(int demux, u32 pcr, bool discontinuity);

#define MSG_GET_TUNE_SETTINGS 18 /* OE satipclient extension */
#define SLOT_COUNT 4
#define PID_COUNT 30
#define WRITE_CHUNK (188 * 128)

/* OE-Alliance AArch64 control ABI. USB uses only the 64-byte PID message. */
enum {
	GET_MSG = 11, SET_RESPONSE, SET_NAME, SET_TYPE, SET_OUTPUTS,
	SET_INFO, SET_SYSTEMS, SET_USB_SYSTEMS = 32, SET_USB_ADAPTER
};

struct virtual_slot {
	struct miscdevice control;
	char node[16], name[128];
	struct mutex setup, queue, exchange, writer;
	wait_queue_head_t wait;
	struct dvb_demux demux;
	struct dmxdev dmxdev;
	struct dmx_frontend input;
	struct dvb_frontend *fe;
	bool registered, owned, usb, pid_dirty, request_ready, awaiting, answered;
	int frontend_id;
	struct vtuner_message request, answer;
	u16 pids[PID_COUNT], users[PID_COUNT];
	u8 *buffer;
};

static struct virtual_slot slots[SLOT_COUNT];
static unsigned int devices = SLOT_COUNT;
module_param(devices, uint, 0444);
MODULE_PARM_DESC(devices, "Number of USB or network tuner inputs (1 to 4)");

static ssize_t route_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct miscdevice *misc = dev_get_drvdata(dev);
	struct virtual_slot *s = container_of(misc, struct virtual_slot, control);
	int dmx, fe;

	mutex_lock(&s->setup);
	dmx = s->registered ? s->dmxdev.dvbdev->id : -1;
	fe = s->frontend_id;
	mutex_unlock(&s->setup);
	return sysfs_emit(buf, "%d %d\n", dmx, fe);
}
static DEVICE_ATTR_RO(route);
static struct attribute *vtuner_attrs[] = { &dev_attr_route.attr, NULL };
ATTRIBUTE_GROUPS(vtuner);

/* Coalesce PID changes. Multiple filters may subscribe to the same PID. */
static int update_feed(struct dvb_demux_feed *feed, bool add)
{
	struct virtual_slot *s = feed->demux->priv;
	unsigned int i, free_index = PID_COUNT;
	int ret = 0;

	mutex_lock(&s->queue);
	for (i = 0; i < PID_COUNT; i++) {
		if (!s->users[i]) {
			if (free_index == PID_COUNT)
				free_index = i;
		} else if (s->pids[i] == feed->pid) {
			if (add)
				s->users[i]++;
			else if (!--s->users[i]) {
				s->pids[i] = 0xffff;
				s->pid_dirty = true;
			}
			goto out;
		}
	}
	if (add) {
		if (free_index == PID_COUNT) {
			ret = -ENOSPC;
			goto out;
		}
		s->pids[free_index] = feed->pid;
		s->users[free_index] = 1;
		s->pid_dirty = true;
	}
out:
	mutex_unlock(&s->queue);
	wake_up_interruptible(&s->wait);
	return ret;
}

static bool primary_pcr(const struct dvb_demux_feed *feed)
{
	return feed->type == DMX_TYPE_TS && feed->pes_type == DMX_PES_PCR0 &&
	       (feed->ts_type & TS_DECODER);
}

static int start_feed(struct dvb_demux_feed *feed)
{
	struct virtual_slot *s = feed->demux->priv;
	int ret = update_feed(feed, true);

	if (!ret && primary_pcr(feed))
		gtx_pcr_file_start(s->dmxdev.dvbdev->id);
	return ret;
}

static int stop_feed(struct dvb_demux_feed *feed)
{
	struct virtual_slot *s = feed->demux->priv;

	if (primary_pcr(feed))
		gtx_pcr_file_stop(s->dmxdev.dvbdev->id);
	return update_feed(feed, false);
}

static int decoder_packet(struct dvb_demux_feed *feed, const u8 *ts, size_t len)
{
	struct virtual_slot *s = feed->demux->priv;
	u32 pcr;

	if (!primary_pcr(feed) || len != 188 || ts[0] != 0x47 || (ts[1] & 0x80) ||
	    !(ts[3] & 0x20) || ts[4] < 7 || ts[4] > ((ts[3] & 0x10) ? 182 : 183) ||
	    !(ts[5] & 0x10))
		return 0;
	/* tsync consumes the low 32 bits of the 90 kHz PCR base. */
	pcr = ((u32)ts[6] << 25) | ((u32)ts[7] << 17) | ((u32)ts[8] << 9) |
	      ((u32)ts[9] << 1) | (ts[10] >> 7);
	gtx_pcr_file_update(s->dmxdev.dvbdev->id, pcr, ts[5] & 0x80);
	return 0;
}

static int select_source(struct dmxdev *dmx, unsigned int source)
{
	struct virtual_slot *s = container_of(dmx, struct virtual_slot, dmxdev);
	return READ_ONCE(s->frontend_id) == (int)source ? 0 : -EINVAL;
}

static int init_demux(struct virtual_slot *s, struct dvb_adapter *adapter)
{
	struct dmx_demux *dmx = &s->demux.dmx;
	int ret;

	s->demux.priv = s;
	s->demux.filternum = s->demux.feednum = 64;
	s->demux.start_feed = start_feed;
	s->demux.stop_feed = stop_feed;
	dmx->capabilities = DMX_TS_FILTERING | DMX_SECTION_FILTERING;
	ret = dvb_dmx_init(&s->demux);
	if (ret)
		return ret;
	s->demux.write_to_decoder = decoder_packet;
	s->input.source = DMX_FRONTEND_0;
	ret = dmx->add_frontend(dmx, &s->input);
	if (ret)
		goto release_demux;
	ret = dmx->connect_frontend(dmx, &s->input);
	if (ret)
		goto remove_input;
	s->dmxdev.demux = dmx;
	s->dmxdev.filternum = s->demux.filternum;
	ret = dvb_dmxdev_init(&s->dmxdev, adapter);
	if (ret)
		goto disconnect;
	s->dmxdev.set_legacy_source = select_source;
	s->registered = true;
	return 0;
disconnect:
	dmx->disconnect_frontend(dmx);
remove_input:
	dmx->remove_frontend(dmx, &s->input);
release_demux:
	dvb_dmx_release(&s->demux);
	return ret;
}

/* One synchronous frontend command at a time; PID notifications need no reply. */
static int exchange(struct dvb_frontend *fe, struct vtuner_message *msg)
{
	struct virtual_slot *s = fe->demodulator_priv;
	long waited;
	int ret;

	if (mutex_lock_interruptible(&s->exchange))
		return -ERESTARTSYS;
	mutex_lock(&s->queue);
	if (!s->owned || s->fe != fe || s->usb) {
		ret = -ENODEV;
		goto unlock;
	}
	if (s->awaiting) {
		ret = -EAGAIN;
		goto unlock;
	}
	s->request = *msg;
	s->request_ready = true;
	s->answered = false;
	mutex_unlock(&s->queue);
	wake_up_interruptible(&s->wait);
	waited = wait_event_interruptible_timeout(s->wait,
		READ_ONCE(s->answered) || READ_ONCE(s->fe) != fe, HZ);
	mutex_lock(&s->queue);
	if (s->fe != fe)
		ret = -ENODEV;
	else if (waited <= 0)
		ret = waited ? waited : -ETIMEDOUT;
	else {
		*msg = s->answer;
		ret = 0;
	}
	/* A timed-out request already read by the client stays outstanding
	 * until its late response arrives or the controlling file closes.
	 */
	s->request_ready = false;
unlock:
	mutex_unlock(&s->queue);
	mutex_unlock(&s->exchange);
	return ret;
}

static int frontend_status(struct dvb_frontend *fe, enum fe_status *status)
{
	struct vtuner_message msg = { .type = MSG_READ_STATUS };
	int ret = exchange(fe, &msg);
	*status = ret ? 0 : msg.body.status;
	return ret;
}

static int frontend_property(struct dvb_frontend *fe, u32 cmd, u32 value)
{
	struct vtuner_message msg = { .type = MSG_SET_PROPERTY };
	msg.body.prop.cmd = cmd;
	msg.body.prop.u.data = value;
	return exchange(fe, &msg);
}

static int frontend_tune(struct dvb_frontend *fe)
{
	const struct dtv_frontend_properties *c = &fe->dtv_property_cache;
	const u32 props[][2] = {
		{ DTV_CLEAR, 0 }, { DTV_DELIVERY_SYSTEM, c->delivery_system },
		{ DTV_FREQUENCY, c->frequency }, { DTV_MODULATION, c->modulation },
		{ DTV_INVERSION, c->inversion }, { DTV_HIERARCHY, c->hierarchy },
		{ DTV_SYMBOL_RATE, c->symbol_rate }, { DTV_INNER_FEC, c->fec_inner },
		{ DTV_ROLLOFF, c->rolloff }, { DTV_PILOT, c->pilot },
		{ DTV_BANDWIDTH_HZ, c->bandwidth_hz }, { DTV_STREAM_ID, c->stream_id },
		{ DTV_CODE_RATE_HP, c->code_rate_HP }, { DTV_CODE_RATE_LP, c->code_rate_LP },
		{ DTV_GUARD_INTERVAL, c->guard_interval }, { DTV_TRANSMISSION_MODE, c->transmission_mode },
		{ DTV_SCRAMBLING_SEQUENCE_INDEX, c->scrambling_sequence_index }, { DTV_TUNE, 0 }
	};
	struct virtual_slot *s = fe->demodulator_priv;
	struct vtuner_message settings = { .type = MSG_GET_TUNE_SETTINGS };
	unsigned int i;
	int ret;

	ret = exchange(fe, &settings);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(props); i++) {
		ret = frontend_property(fe, props[i][0], props[i][1]);
		if (ret)
			return ret;
	}
	/* DTV_CLEAR clears the network client's filters during a retune. */
	mutex_lock(&s->queue);
	s->pid_dirty = true;
	mutex_unlock(&s->queue);
	wake_up_interruptible(&s->wait);
	return 0;
}

static enum dvbfe_algo proxy_algo(struct dvb_frontend *fe)
{
	return DVBFE_ALGO_HW;
}

static int proxy_tune(struct dvb_frontend *fe, bool retune, unsigned int flags,
		      unsigned int *delay, enum fe_status *status)
{
	int ret = 0;

	*delay = max_t(unsigned int, 1, HZ / 4);
	*status = 0;
	if (retune)
		ret = frontend_tune(fe);
	return ret ? ret : frontend_status(fe, status);
}

static int frontend_voltage(struct dvb_frontend *fe, enum fe_sec_voltage v)
{
	struct vtuner_message m = { .type = MSG_SET_VOLTAGE, .body.voltage = v };
	return exchange(fe, &m);
}

static int frontend_tone(struct dvb_frontend *fe, enum fe_sec_tone_mode tone)
{
	struct vtuner_message m = { .type = MSG_SET_TONE, .body.tone = tone };
	return exchange(fe, &m);
}

static int frontend_diseqc(struct dvb_frontend *fe, struct dvb_diseqc_master_cmd *cmd)
{
	struct vtuner_message m = { .type = MSG_SEND_DISEQC_MSG };
	memcpy(&m.body.diseqc_master_cmd, cmd, sizeof(*cmd));
	return exchange(fe, &m);
}

static int frontend_burst(struct dvb_frontend *fe, enum fe_sec_mini_cmd burst)
{
	struct vtuner_message m = { .type = MSG_SEND_DISEQC_BURST, .body.burst = burst };
	return exchange(fe, &m);
}

static void frontend_free(struct dvb_frontend *fe)
{
	kfree(fe);
	/* With MEDIA_ATTACH the DVB core drops this ref after calling release. */
	if (!IS_ENABLED(CONFIG_MEDIA_ATTACH))
		module_put(THIS_MODULE);
}
static const struct dvb_frontend_ops proxy_ops = {
	.info = { .caps = FE_CAN_INVERSION_AUTO | FE_CAN_FEC_AUTO },
	.get_frontend_algo = proxy_algo,
	.tune = proxy_tune,
	.read_status = frontend_status,
	.set_voltage = frontend_voltage,
	.set_tone = frontend_tone,
	.diseqc_send_master_cmd = frontend_diseqc,
	.diseqc_send_burst = frontend_burst,
	.release = frontend_free,
};

static int prepare_frontend(struct virtual_slot *s, const char __user *arg)
{
	struct dvb_frontend *fe;
	char type[12];
	long len = strncpy_from_user(type, arg, sizeof(type));
	bool sat;

	if (len < 0)
		return len;
	if (len == sizeof(type) || s->fe)
		return -EINVAL;
	fe = kzalloc(sizeof(*fe), GFP_KERNEL);
	if (!fe)
		return -ENOMEM;
	fe->id = -1;
	fe->ops = proxy_ops;
	fe->demodulator_priv = s;
	strscpy(fe->ops.info.name, s->name, sizeof(fe->ops.info.name));
	sat = !strcmp(type, "DVB-S2") || !strcmp(type, "DVB-S");
	if (sat) {
		fe->ops.delsys[0] = SYS_DVBS;
		if (!strcmp(type, "DVB-S2"))
			fe->ops.delsys[1] = SYS_DVBS2;
	} else if (!strcmp(type, "DVB-T") || !strcmp(type, "DVB-T2")) {
		fe->ops.delsys[0] = SYS_DVBT;
		if (!strcmp(type, "DVB-T2"))
			fe->ops.delsys[1] = SYS_DVBT2;
	} else if (!strcmp(type, "DVB-C")) {
		fe->ops.delsys[0] = SYS_DVBC_ANNEX_A;
	} else if (!strcmp(type, "ATSC")) {
		fe->ops.delsys[0] = SYS_ATSC;
	} else {
		kfree(fe);
		return -EINVAL;
	}
	fe->ops.info.frequency_min_hz = sat ? 925000000 : 42000000;
	fe->ops.info.frequency_max_hz = sat ? 2175000000U : 1002000000;
	fe->ops.info.symbol_rate_max = 45000000;
	s->fe = fe;
	return 0;
}

static int publish_frontend(struct virtual_slot *s)
{
	struct dvb_adapter *adapter;
	int ret;

	if (!s->fe)
		return -ENODEV;
	if (s->frontend_id >= 0)
		return 0;
	if (!s->registered) {
		adapter = aml_get_dvb_adapter();
		if (!adapter)
			return -ENODEV;
		if (adapter->num || !adapter->device ||
		    !READ_ONCE(adapter->legacy_frontend_ts[0]) ||
		    !READ_ONCE(adapter->legacy_frontend_ts[1])) {
			aml_dvb_put_adapter(adapter);
			return -EAGAIN;
		}
		ret = init_demux(s, adapter);
		if (ret) {
			aml_dvb_put_adapter(adapter);
			return ret;
		}
	}
	adapter = s->dmxdev.dvbdev->adapter;
	__module_get(THIS_MODULE);
	ret = dvb_register_frontend(adapter, s->fe);
	if (ret) {
		struct dvb_frontend *failed = s->fe;

		s->fe = NULL;
		dvb_frontend_detach(failed);
		return ret;
	}
	WRITE_ONCE(s->frontend_id, s->fe->id);
	return 0;
}

static int setup_ioctl(struct virtual_slot *s, unsigned int cmd, void __user *arg)
{
	struct dvb_frontend *fe = s->fe;
	struct dvb_frontend_info info;
	u8 delsys[MAX_DELSYS];
	long len;
	unsigned int i;

	switch (cmd) {
	case SET_NAME:
		if (fe)
			return -EBUSY;
		len = strncpy_from_user(s->name, arg, sizeof(s->name));
		if (len < 0)
			return len;
		if (len >= sizeof(s->name))
			return -ENAMETOOLONG;
		return 0;
	case SET_TYPE:
		return prepare_frontend(s, arg);
	case SET_INFO:
		if (!fe || s->frontend_id >= 0)
			return -EINVAL;
		if (copy_from_user(&info, arg, sizeof(info)))
			return -EFAULT;
		fe->ops.info.caps = info.caps;
		fe->ops.info.symbol_rate_min = info.symbol_rate_min;
		fe->ops.info.symbol_rate_max = info.symbol_rate_max;
		if (info.frequency_max && info.frequency_min <= info.frequency_max) {
			u32 scale = info.type == FE_QPSK ? 1000 : 1;
			if (info.frequency_max <= U32_MAX / scale) {
				fe->ops.info.frequency_min_hz = info.frequency_min * scale;
				fe->ops.info.frequency_max_hz = info.frequency_max * scale;
			}
		}
		return 0;
	case SET_SYSTEMS:
	case SET_USB_SYSTEMS:
		if (!fe || s->frontend_id >= 0)
			return -EINVAL;
		if (copy_from_user(delsys, arg, sizeof(delsys)))
			return -EFAULT;
		for (i = 0; i < ARRAY_SIZE(delsys) && delsys[i]; i++)
			if (delsys[i] > SYS_DVBC_ANNEX_C)
				return -EINVAL;
		if (!i)
			return -EINVAL;
		memset(fe->ops.delsys, 0, sizeof(fe->ops.delsys));
		memcpy(fe->ops.delsys, delsys, i);
		return 0;
	case SET_OUTPUTS:
		return publish_frontend(s);
	case SET_USB_ADAPTER:
		if (!fe)
			return -ENODEV;
		WRITE_ONCE(s->usb, true);
		return 0;
	default:
		return -ENOTTY;
	}
}

struct usb_pid_message {
	s32 type;
	u16 pids[PID_COUNT];
};

static long control_ioctl(struct file *file, unsigned int cmd, unsigned long value)
{
	struct virtual_slot *s = file->private_data;
	void __user *arg = (void __user *)value;
	int ret = 0;

	if (cmd != GET_MSG && cmd != SET_RESPONSE) {
		mutex_lock(&s->setup);
		ret = setup_ioctl(s, cmd, arg);
		mutex_unlock(&s->setup);
		return ret;
	}
	mutex_lock(&s->queue);
	if (cmd == SET_RESPONSE) {
		if (!s->awaiting)
			ret = -EINVAL;
		else if (copy_from_user(&s->answer, arg, sizeof(s->answer)))
			ret = -EFAULT;
		else {
			s->awaiting = false;
			s->answered = true;
		}
	} else if (s->request_ready) {
		if (copy_to_user(arg, &s->request, sizeof(s->request)))
			ret = -EFAULT;
		else {
			s->request_ready = false;
			s->awaiting = true;
		}
	} else if (s->pid_dirty) {
		struct usb_pid_message pidmsg = { .type = MSG_PIDLIST };

		memcpy(pidmsg.pids, s->pids, sizeof(pidmsg.pids));
		/* SAT>IP keeps PAT between tunes. A USB bridge must start its
		 * first hardware feed after the physical tuner has woken up.
		 */
		if (!s->usb && !memchr_inv(s->users, 0, sizeof(s->users)))
			pidmsg.pids[0] = 0;
		if (copy_to_user(arg, &pidmsg, sizeof(pidmsg)))
			ret = -EFAULT;
		else
			s->pid_dirty = false;
	} else {
		ret = -EAGAIN;
	}
	mutex_unlock(&s->queue);
	wake_up_interruptible(&s->wait);
	return ret;
}

static __poll_t control_poll(struct file *file, poll_table *wait)
{
	struct virtual_slot *s = file->private_data;

	poll_wait(file, &s->wait, wait);
	return READ_ONCE(s->request_ready) || READ_ONCE(s->pid_dirty) ? EPOLLPRI : 0;
}

static ssize_t control_write(struct file *file, const char __user *data,
			     size_t count, loff_t *offset)
{
	struct virtual_slot *s = file->private_data;
	size_t done = 0, len;
	int ret;

	if (READ_ONCE(s->frontend_id) < 0)
		return -ENODEV;
	if (mutex_lock_interruptible(&s->writer))
		return -ERESTARTSYS;
	while (done < count) {
		len = min_t(size_t, WRITE_CHUNK, count - done);
		if (copy_from_user(s->buffer, data + done, len)) {
			ret = -EFAULT;
			goto out;
		}
		dvb_dmx_swfilter(&s->demux, s->buffer, len);
		done += len;
		cond_resched();
	}
	ret = 0;
out:
	mutex_unlock(&s->writer);
	return done ? (ssize_t)done : ret;
}

static int control_open(struct inode *inode, struct file *file)
{
	struct virtual_slot *s = container_of(file->private_data, struct virtual_slot, control);
	int ret = 0;

	mutex_lock(&s->setup);
	if (s->owned) {
		ret = -EBUSY;
	} else {
		s->owned = true;
		s->usb = false;
		s->name[0] = '\0';
		WRITE_ONCE(s->pid_dirty, true);
		file->private_data = s;
	}
	mutex_unlock(&s->setup);
	return ret;
}

static int control_close(struct inode *inode, struct file *file)
{
	struct virtual_slot *s = file->private_data;
	struct dvb_frontend *fe;
	bool published;

	mutex_lock(&s->setup);
	mutex_lock(&s->queue);
	fe = s->fe;
	s->fe = NULL;
	published = s->frontend_id >= 0;
	s->frontend_id = -1;
	s->request_ready = s->awaiting = s->answered = false;
	s->pid_dirty = true; /* Replay subscriptions for a reconnect. */
	mutex_unlock(&s->queue);
	wake_up_interruptible(&s->wait);
	if (published) {
		dvb_unregister_frontend(fe);
		dvb_frontend_detach(fe);
	} else {
		kfree(fe);
	}
	if (s->registered)
		s->demux.tsbufp = 0;
	s->owned = false;
	mutex_unlock(&s->setup);
	return 0;
}

static const struct file_operations control_ops = {
	.owner = THIS_MODULE, .open = control_open, .release = control_close,
	.poll = control_poll, .write = control_write, .unlocked_ioctl = control_ioctl,
	.llseek = no_llseek,
};

static void cleanup_slot(struct virtual_slot *s)
{
	struct dmx_demux *dmx = &s->demux.dmx;

	misc_deregister(&s->control);
	if (s->registered) {
		struct dvb_adapter *adapter = s->dmxdev.dvbdev->adapter;

		dvb_dmxdev_release(&s->dmxdev);
		dmx->disconnect_frontend(dmx);
		dmx->remove_frontend(dmx, &s->input);
		dvb_dmx_release(&s->demux);
		aml_dvb_put_adapter(adapter);
	}
	kfree(s->buffer);
}

static int __init vtuner_init(void)
{
	unsigned int i;
	int ret;

	BUILD_BUG_ON(offsetof(struct vtuner_message, body.pidlist) != sizeof(s32));
	if (!devices || devices > SLOT_COUNT)
		return -EINVAL;
	for (i = 0; i < devices; i++) {
		struct virtual_slot *s = &slots[i];

		mutex_init(&s->setup);
		mutex_init(&s->queue);
		mutex_init(&s->exchange);
		mutex_init(&s->writer);
		init_waitqueue_head(&s->wait);
		memset(s->pids, 0xff, sizeof(s->pids));
		s->frontend_id = -1;
		s->buffer = kmalloc(WRITE_CHUNK, GFP_KERNEL);
		if (!s->buffer) {
			ret = -ENOMEM;
			goto unwind;
		}
		snprintf(s->node, sizeof(s->node), "vtuner%u", i);
		s->control.minor = MISC_DYNAMIC_MINOR;
		s->control.name = s->node;
		s->control.fops = &control_ops;
		s->control.groups = vtuner_groups;
		ret = misc_register(&s->control);
		if (ret) {
			kfree(s->buffer);
			goto unwind;
		}
	}
	return 0;
unwind:
	while (i)
		cleanup_slot(&slots[--i]);
	return ret;
}

static void __exit vtuner_exit(void)
{
	unsigned int i = devices;

	while (i)
		cleanup_slot(&slots[--i]);
}
module_init(vtuner_init);
module_exit(vtuner_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("GTX virtual DVB input for Enigma2 USB tuners and SAT>IP");
