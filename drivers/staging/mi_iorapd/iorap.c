// SPDX-License-Identifier: GPL-2.0
/*
 * mi_iorapd - minimal reimplementation of the Xiaomi launch-boost driver.
 *
 * The ROM's /system_ext/bin/iorapd talks to a vendor driver this kernel does
 * not ship.  Without it iorapd exits immediately, init treats the failed pid
 * write as fatal and the device soft-reboots.
 *
 * ABI recovered from the reconstructed vendor source (lb.h, lb_main.c,
 * lb_cold.c) and corroborated against strings in the shipped lb.ko:
 *
 *   ioctl, all shaped as _IOWR('L', nr, 0x108), base 0xc1084c01:
 *     0xc1084c01  LB_COLLECT_START        arg: struct lb_owner
 *     0xc1084c03  LB_CLEAR                arg: struct lb_owner
 *     0xc1084c05  LB_LAUNCH_FINISH        arg: struct lb_owner
 *     0xc1084c06  LB_LAUNCH_ABORT         arg: struct lb_owner
 *     0xc1084c07  LB_GET_PREREAD_SIZE     arg: struct lb_app_preread_info_size
 *     0xc1084c08  LB_GET_PREREAD_INFO     arg: struct lb_app_preread_info
 *     0xc1084c10  LB_PTE_SNAPSHOT         arg: struct lb_owner
 *     0xc1084c11  LB_PTE_PREREAD          arg: struct lb_owner
 *     0xc1084c13  LB_PTE_INTERRUPT        arg: struct lb_owner
 *     0x80044c14  LB_GET_VERSION          arg: u32
 *
 *   /dev/iorap_dev                read/write, ioctl interface above
 *   /proc/iorap_node/collect      read-only status
 *   /proc/iorap_node/hot_collect  read-only status
 *
 * Collection: the vendor driver hooks the page-cache tracepoints to record
 * which pages of a file were actually touched, then stores a per-file
 * bitmap.  Those hooks are not available here, so instead the page cache
 * itself is sampled: on LAUNCH_FINISH (and on LB_PTE_SNAPSHOT) every file of
 * the app has its address_space radix tree walked and the resident pages are
 * recorded.  Preread then advises only those pages, in runs that bridge gaps
 * of up to 4 pages and split at 128 pages, matching the vendor defaults
 * g_max_gap_range and g_max_merge_range.
 *
 * Bookkeeping is bounded like the vendor does it: page bitmaps share a hard
 * budget (5 MB, scaled to 1/2048 of RAM and clamped to 2..5 MB) and a file
 * whose bitmap would not fit is simply skipped, so a 8 GB unit cannot end up
 * holding the same metadata as a 12 GB one.  Reuse equal-sized bitmaps on a new
 * snapshot and free them on file replacement, eviction or module exit.
 */

#define pr_fmt(fmt) "mi_iorapd: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/fs.h>
#include <linux/file.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/mm.h>
#include <linux/version.h>
#include <linux/stat.h>
#include <linux/namei.h>
#include <linux/dcache.h>
#include <linux/timekeeping.h>
#include <linux/seq_file.h>
#include <linux/proc_fs.h>
#include <linux/mutex.h>
#include <linux/list.h>
#include <linux/string.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/jiffies.h>
#include <linux/radix-tree.h>
#include <linux/bitmap.h>
#include <linux/moduleparam.h>

/* ------------------------------------------------------------------ */
/* ABI                                                                 */
/* ------------------------------------------------------------------ */

#define LB_IOCTL_BASE		0xc1084c01UL
#define LB_COLLECT_START	(LB_IOCTL_BASE + 0)
#define LB_CLEAR		(LB_IOCTL_BASE + 2)
#define LB_LAUNCH_FINISH	(LB_IOCTL_BASE + 4)
#define LB_LAUNCH_ABORT		(LB_IOCTL_BASE + 5)
#define LB_GET_PREREAD_SIZE	(LB_IOCTL_BASE + 6)
#define LB_GET_PREREAD_INFO	(LB_IOCTL_BASE + 7)
#define LB_PTE_SNAPSHOT		(LB_IOCTL_BASE + 15)
#define LB_PTE_PREREAD		(LB_IOCTL_BASE + 16)
#define LB_PTE_INTERRUPT	(LB_IOCTL_BASE + 18)
#define LB_GET_VERSION		0x80044c14UL
#define LB_VERSION		0x30000

#define LB_PKG_MAX		256
#define LB_PATH_MAX		256
#define LB_MAX_FILES		96
#define LB_MAX_BUF		(8U * 1024U * 1024U)
#define LB_MAX_DIR_DEPTH	3
#define LB_PATHBUF		512

struct lb_owner {
	u32 uid;
	int pid;
	char package_name[LB_PKG_MAX];
};

struct lb_cmd_app_info {
	bool is_real_timing;
	struct lb_owner owner;
} __attribute__((aligned(8)));

struct lb_app_preread_info_size {
	struct lb_cmd_app_info app_info;
	size_t info_size;
} __attribute__((aligned(8)));

struct lb_file_seq_info {
	struct timespec64 mtime;
	unsigned long ino;
	loff_t nr_pages;
	char path[LB_PATH_MAX];
	unsigned int bitmap_longs;
	unsigned long bitmaps[];
};

struct lb_real_timing_preread {
	unsigned int file_nums;
	unsigned int paths_buffer_size;
	unsigned int i_mtimes_buffer_size;
	unsigned int range_nums;
	unsigned int ranges_buffer_size;
};

struct lb_app_preread_info {
	struct lb_cmd_app_info app_info;
	size_t preread_info_buf_size;
	union {
		struct { unsigned int file_num; } file_sequential;
		struct lb_real_timing_preread real_timing;
	} __attribute__((aligned(8)));
};

/* iorapd reads the buffer size straight off the argument */
#define LB_BUF_SIZE_OFF	offsetof(struct lb_app_preread_info, preread_info_buf_size)

/* ------------------------------------------------------------------ */
/* state                                                               */
/* ------------------------------------------------------------------ */

struct lb_file {
	struct list_head list;
	struct timespec64 mtime;
	unsigned long ino;
	loff_t nr_pages;
	unsigned int bitmap_longs;
	unsigned long *bitmap;	/* nr_pages bits, NULL = never snapshotted */
	bool seen;
	char path[LB_PATH_MAX];
};

#define LB_MAX_APPS		50

struct lb_app {
	struct list_head node;
	struct list_head files;
	char pkg[LB_PKG_MAX];
	u32 uid;
	int pid;
	unsigned int nr_files;
	unsigned long last_preread;
	char cached_dir[LB_PATH_MAX];
	bool found_apk;
};

static DEFINE_MUTEX(lb_lock);
static LIST_HEAD(lb_apps);
static unsigned int lb_nr_apps;

/* diagnostics, surfaced through /proc/iorap_node/collect */
static atomic_t lb_size_calls = ATOMIC_INIT(0);
static atomic_t lb_info_calls = ATOMIC_INIT(0);
static atomic_t lb_entries_sent = ATOMIC_INIT(0);
static atomic_t lb_collect_calls = ATOMIC_INIT(0);
static atomic_t lb_dir_hits = ATOMIC_INIT(0);
static atomic_t lb_dir_walks = ATOMIC_INIT(0);
static atomic_t lb_size_miss = ATOMIC_INIT(0);
static atomic_t lb_info_miss = ATOMIC_INIT(0);
static atomic_t lb_ioctl_calls = ATOMIC_INIT(0);
static atomic_t lb_pte_calls = ATOMIC_INIT(0);
static atomic_t lb_pte_snapshot = ATOMIC_INIT(0);
static atomic_t lb_pte_preread = ATOMIC_INIT(0);
static atomic_t lb_pte_interrupt = ATOMIC_INIT(0);
static atomic_t lb_preread_files = ATOMIC_INIT(0);
static atomic_t lb_preread_bytes = ATOMIC_INIT(0);
static atomic_t lb_preread_skipped = ATOMIC_INIT(0);
static atomic_long_t lb_bitmap_bytes = ATOMIC_INIT(0);
static atomic_t lb_snapshot_calls = ATOMIC_INIT(0);
static atomic_t lb_snapshot_pages = ATOMIC_INIT(0);

struct lb_preread_acc {
	unsigned int files;
	unsigned long pages;
};
static unsigned long lb_bitmap_cap = 5UL * 1024 * 1024;
static atomic_t lb_unknown_calls = ATOMIC_INIT(0);
static u32 lb_last_cmd;

/* ------------------------------------------------------------------ */
/* directory walking                                                   */
/* ------------------------------------------------------------------ */

enum lb_kind {
	LB_K_ANY,	/* every regular file */
	LB_K_APK,	/* *.apk */
	LB_K_SO,	/* *.so */
};

struct lb_dir_ctx {
	int (*actor)(struct lb_dir_ctx *c, const char *name, unsigned int type);
	char dir[LB_PATHBUF];
	enum lb_kind kind;
	struct lb_app *app;
};

struct lb_iter {
	struct dir_context ctx;
	struct lb_dir_ctx *dc;
};

static int lb_add_file(struct lb_app *app, const char *path);
static void lb_bitmap_free(struct lb_file *f);

static int lb_actor(struct dir_context *ctx, const char *name, int namelen,
		    loff_t off, u64 ino, unsigned int d_type)
{
	struct lb_iter *it = container_of(ctx, struct lb_iter, ctx);
	char entry[NAME_MAX + 1];

	/* Filesystem actors supply a length, not necessarily a trailing NUL. */
	if (namelen <= 0 || namelen > NAME_MAX ||
	    (name[0] == '.' && (namelen == 1 ||
				(namelen == 2 && name[1] == '.'))))
		return 0;
	memcpy(entry, name, namelen);
	entry[namelen] = '\0';
	return it->dc->actor(it->dc, entry, d_type);
}

static int lb_list_dir(struct lb_dir_ctx *dc)
{
	struct lb_iter it;
	struct file *f;
	int ret;

	f = filp_open(dc->dir, O_RDONLY | O_DIRECTORY, 0);
	if (IS_ERR(f))
		return PTR_ERR(f);

	it.dc = dc;
	it.ctx.actor = lb_actor;
	it.ctx.pos = 0;

	ret = iterate_dir(f, &it.ctx);
	fput(f);
	return ret;
}

static bool lb_suffix(const char *n, const char *s)
{
	size_t ln = strlen(n), ls = strlen(s);

	return ln > ls && !strcmp(n + ln - ls, s);
}

static bool lb_wanted(enum lb_kind kind, const char *name)
{
	switch (kind) {
	case LB_K_APK:
		return lb_suffix(name, ".apk");
	case LB_K_SO:
		return lb_suffix(name, ".so");
	default:
		return true;
	}
}

static int lb_actor_add(struct lb_dir_ctx *c, const char *name, unsigned int type)
{
	char path[LB_PATHBUF];

	if (!(type == DT_REG || type == DT_UNKNOWN))
		return 0;
	if (!lb_wanted(c->kind, name))
		return 0;
	if (snprintf(path, sizeof(path), "%s/%s", c->dir, name) >= sizeof(path))
		return 0;
	if (lb_add_file(c->app, path) > 0 && c->kind == LB_K_APK)
		c->app->found_apk = true;
	return 0;
}

/* <pkg>/<sub>/arm64 */
static void lb_scan_arch(struct lb_app *app, const char *parent,
			 const char *sub)
{
	struct lb_dir_ctx dc;

	if (snprintf(dc.dir, sizeof(dc.dir), "%s/%s/arm64", parent, sub) >=
	    sizeof(dc.dir))
		return;
	dc.actor = lb_actor_add;
	dc.kind = LB_K_ANY;
	dc.app = app;
	lb_list_dir(&dc);
}

/* Recheck the APK and both ABI subdirectories on every cache hit. */
static bool lb_scan_dir(struct lb_app *app, const char *dir)
{
	struct lb_dir_ctx dc;

	app->found_apk = false;
	dc.actor = lb_actor_add;
	dc.kind = LB_K_APK;
	dc.app = app;
	strscpy(dc.dir, dir, sizeof(dc.dir));
	lb_list_dir(&dc);
	if (!app->found_apk)
		return false;
	lb_scan_arch(app, dir, "oat");
	lb_scan_arch(app, dir, "lib");
	return true;
}

static int lb_actor_pkg(struct lb_dir_ctx *c, const char *name, unsigned int type)
{
	char dir[LB_PATHBUF];
	const char *dash;
	size_t plen;

	if (!(type == DT_DIR || type == DT_UNKNOWN))
		return 0;
	dash = strchr(name, '-');
	if (!dash)
		return 0;
	plen = dash - name;
	if (!c->app)
		return 0;
	if (plen != strlen(c->app->pkg) || strncmp(name, c->app->pkg, plen))
		return 0;

	if (snprintf(dir, sizeof(dir), "%s/%s", c->dir, name) >= sizeof(dir))
		return 0;
	if (!lb_scan_dir(c->app, dir))
		return 0;
	strscpy(c->app->cached_dir, dir, sizeof(c->app->cached_dir));
	return -EALREADY; /* stop this directory walk */
}

/* /data/app/~~<hash>==/ */
static int lb_actor_hash(struct lb_dir_ctx *c, const char *name, unsigned int type)
{
	struct lb_dir_ctx dc;

	if (!(type == DT_DIR || type == DT_UNKNOWN))
		return 0;

	dc.actor = lb_actor_pkg;
	dc.app = c->app;
	if (snprintf(dc.dir, sizeof(dc.dir), "%s/%s", c->dir, name) >=
	    sizeof(dc.dir))
		return 0;
	lb_list_dir(&dc);
	return c->app->found_apk ? -EALREADY : 0;
}

static int lb_add_file(struct lb_app *app, const char *path)
{
	struct lb_file *e;
	struct kstat st;
	struct path p;
	loff_t pages;
	int ret;

	if (!app)
		return 0;
	if (strlen(path) >= LB_PATH_MAX)
		return 0;

	ret = kern_path(path, LOOKUP_FOLLOW, &p);
	if (ret)
		return 0;
	ret = vfs_getattr(&p, &st, STATX_SIZE | STATX_INO | STATX_MTIME, 0);
	path_put(&p);
	if (ret || !S_ISREG(st.mode))
		return 0;

	pages = DIV_ROUND_UP_ULL((u64)st.size, PAGE_SIZE);
	if (pages <= 0)
		return 0;

	/* keep the entry (and its bitmap) when the file is unchanged, so the
	 * pages recorded on the previous launch survive until the next
	 * snapshot replaces them.
	 */
	list_for_each_entry(e, &app->files, list) {
		if (strcmp(e->path, path))
			continue;
		e->seen = true;
		if (e->nr_pages != pages || e->ino != st.ino ||
		    !timespec64_equal(&e->mtime, &st.mtime)) {
			lb_bitmap_free(e);
			e->mtime = st.mtime;
			e->ino = st.ino;
			e->nr_pages = pages;
		}
		return 1;
	}

	if (app->nr_files >= LB_MAX_FILES)
		return 0;
	e = kzalloc(sizeof(*e), GFP_KERNEL);
	if (!e)
		return -ENOMEM;

	e->mtime = st.mtime;
	e->ino = st.ino;
	e->nr_pages = pages;
	e->seen = true;
	strscpy(e->path, path, LB_PATH_MAX);

	list_add_tail(&e->list, &app->files);
	app->nr_files++;
	return 1;
}

static void lb_bitmap_free(struct lb_file *f)
{
	if (!f->bitmap)
		return;
	atomic_long_sub((long)f->bitmap_longs * sizeof(unsigned long),
			&lb_bitmap_bytes);
	kfree(f->bitmap);
	f->bitmap = NULL;
	f->bitmap_longs = 0;
}

static void lb_app_free_files(struct lb_app *app)
{
	struct lb_file *f, *tmp;

	list_for_each_entry_safe(f, tmp, &app->files, list) {
		lb_bitmap_free(f);
		list_del(&f->list);
		kfree(f);
	}
	app->nr_files = 0;
}

static void lb_app_remove(struct lb_app *app)
{
	lb_app_free_files(app);
	list_del(&app->node);
	lb_nr_apps--;
	kfree(app);
}

static void lb_apps_free_all(void)
{
	struct lb_app *a, *tmp;

	list_for_each_entry_safe(a, tmp, &lb_apps, node)
		lb_app_remove(a);
}

/* look the app up, moving it to the front so the oldest entry is evicted */
static struct lb_app *lb_app_find(const char *pkg)
{
	struct lb_app *a;

	list_for_each_entry(a, &lb_apps, node) {
		if (!strcmp(a->pkg, pkg)) {
			list_move(&a->node, &lb_apps);
			return a;
		}
	}
	return NULL;
}

static bool lb_valid_package_name(const char *pkg)
{
	const unsigned char *p = (const unsigned char *)pkg;

	if (!pkg || !*pkg || pkg[0] == '.' || pkg[strlen(pkg) - 1] == '.')
		return false;

	for (; *p; p++) {
		if (!((*p >= 'a' && *p <= 'z') ||
		      (*p >= 'A' && *p <= 'Z') ||
		      (*p >= '0' && *p <= '9') || *p == '_' || *p == '.'))
			return false;
		if (*p == '.' && p[1] == '.')
			return false;
	}

	return true;
}

static struct lb_app *lb_app_get_or_add(const char *pkg, u32 uid, int pid)
{
	struct lb_app *a;

	a = lb_app_find(pkg);
	if (a) {
		a->uid = uid;
		a->pid = pid;
		return a;
	}

	if (lb_nr_apps >= LB_MAX_APPS) {
		struct lb_app *last = list_last_entry(&lb_apps, struct lb_app, node);

		lb_app_remove(last);
	}

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return NULL;

	strscpy(a->pkg, pkg, LB_PKG_MAX);
	a->uid = uid;
	a->pid = pid;
	INIT_LIST_HEAD(&a->files);
	list_add(&a->node, &lb_apps);
	lb_nr_apps++;
	return a;
}

static void lb_scan_package(struct lb_app *app)
{
	static const char *roots[] = { "/data/app", "/data/app-private" };
	struct lb_dir_ctx dc;
	int i;

	struct lb_file *f, *tmp;

	if (!app)
		return;

	list_for_each_entry(f, &app->files, list)
		f->seen = false;

	/* Reuse only a validated path, never a pinned file or directory. */
	if (app->cached_dir[0]) {
		if (lb_scan_dir(app, app->cached_dir)) {
			atomic_inc(&lb_dir_hits);
			goto prune;
		}
		/* Package removed or relocated, including a full 96-file list. */
		app->cached_dir[0] = '\0';
		lb_app_free_files(app);
	}
	app->found_apk = false;
	atomic_inc(&lb_dir_walks);
	for (i = 0; i < (int)ARRAY_SIZE(roots); i++) {
		dc.actor = lb_actor_hash;
		dc.app = app;
		strscpy(dc.dir, roots[i], LB_PATHBUF);
		lb_list_dir(&dc);
		if (app->found_apk)
			break;
	}
prune:
	/* drop entries whose file disappeared, keeping the rest's bitmaps */
	list_for_each_entry_safe(f, tmp, &app->files, list) {
		if (f->seen)
			continue;
		lb_bitmap_free(f);
		list_del(&f->list);
		kfree(f);
		app->nr_files--;
	}
}

/* ------------------------------------------------------------------ */
/* report                                                              */
/* ------------------------------------------------------------------ */

static size_t lb_entry_size(const struct lb_file *f)
{
	return sizeof(struct lb_file_seq_info) +
	       (size_t)f->bitmap_longs * sizeof(unsigned long);
}

static size_t lb_total_size(struct lb_app *app)
{
	struct lb_file *f;
	size_t sz = sizeof(struct lb_app_preread_info);

	list_for_each_entry(f, &app->files, list)
		sz += lb_entry_size(f);
	return sz;
}

static void lb_fill_info(struct lb_app *app, struct lb_app_preread_info *info)
{
	struct lb_file *f;
	struct lb_file_seq_info *pf;
	size_t off = sizeof(*info);
	size_t bytes;

	info->file_sequential.file_num = 0;

	list_for_each_entry(f, &app->files, list) {
		bytes = lb_entry_size(f);
		if (off + bytes > info->preread_info_buf_size)
			break;

		pf = (struct lb_file_seq_info *)((char *)info + off);
		memset(pf, 0, sizeof(*pf));
		pf->mtime = f->mtime;
		pf->ino = f->ino;
		pf->nr_pages = f->nr_pages;
		strscpy(pf->path, f->path, LB_PATH_MAX);
		pf->bitmap_longs = f->bitmap_longs;
		if (f->bitmap_longs)
			bitmap_copy_clear_tail(pf->bitmaps, f->bitmap, f->nr_pages);

		info->file_sequential.file_num++;
		off += bytes;
	}
}

/* ------------------------------------------------------------------ */
/* preread                                                             */
/* ------------------------------------------------------------------ */

/*
 * POSIX_FADV_WILLNEED, from uapi/linux/fadvise.h.  Spelled out because the
 * kernel does not expose that header to modules.
 */
#define LB_FADV_WILLNEED	3

/* Repeated launch hints for the same app share a cooldown. */
static unsigned int lb_min_interval_ms = 3000;
static unsigned int lb_bitmap_cap_kb;	/* 0 = derive from total RAM */

module_param_named(min_interval_ms, lb_min_interval_ms, uint, 0644);
module_param_named(bitmap_cap_kb, lb_bitmap_cap_kb, uint, 0644);

/* snapshot the pages of one file that currently sit in the page cache */
static void lb_snapshot_file(struct lb_file *f)
{
	struct file *fp;
	struct address_space *mapping;
	struct radix_tree_iter iter;
	void **slot;
	unsigned long *bm;
	unsigned int longs;
	size_t bytes;

	if (f->nr_pages <= 0 || f->nr_pages > UINT_MAX)
		return;

	longs = DIV_ROUND_UP(f->nr_pages, BITS_PER_LONG);
	bytes = (size_t)longs * sizeof(unsigned long);
	if (bytes > lb_bitmap_cap)
		return;

	fp = filp_open(f->path, O_RDONLY, 0);
	if (IS_ERR(fp))
		return;

	if (file_inode(fp)->i_ino != f->ino ||
	    !timespec64_equal(&file_inode(fp)->i_mtime, &f->mtime)) {
		lb_bitmap_free(f);
		goto out;
	}

	/* lb_lock serializes snapshots, readers and bitmap replacement. */
	if (f->bitmap && f->bitmap_longs == longs) {
		bm = f->bitmap;
		memset(bm, 0, bytes);
	} else {
		lb_bitmap_free(f);
		if (atomic_long_read(&lb_bitmap_bytes) + bytes > lb_bitmap_cap)
			goto out;
		bm = kzalloc(bytes, GFP_KERNEL);
		if (!bm)
			goto out;
		f->bitmap = bm;
		f->bitmap_longs = longs;
		atomic_long_add((long)bytes, &lb_bitmap_bytes);
	}

	mapping = fp->f_mapping;
	rcu_read_lock();
	radix_tree_for_each_slot(slot, &mapping->i_pages, &iter, 0) {
		void *entry;

		if (iter.index >= f->nr_pages)
			break;
		entry = radix_tree_deref_slot(slot);
		if (!entry)
			continue;
		if (radix_tree_exception(entry)) {
			if (radix_tree_deref_retry(entry))
				slot = radix_tree_iter_retry(&iter);
			continue;
		}
		__set_bit(iter.index, bm);
	}
	rcu_read_unlock();

out:
	fput(fp);
}

static void lb_snapshot_app(struct lb_app *app)
{
	struct lb_file *f;
	unsigned int files = 0, bitmaps = 0;
	unsigned long pages = 0;

	list_for_each_entry(f, &app->files, list) {
		files++;
		lb_snapshot_file(f);
		if (f->bitmap) {
			bitmaps++;
			pages += bitmap_weight(f->bitmap,
					       (unsigned int)f->nr_pages);
		}
	}

	atomic_inc(&lb_snapshot_calls);
	atomic_add((int)pages, &lb_snapshot_pages);
	pr_debug("snapshot: pkg=%s files=%u bitmaps=%u pages=%lu mem=%ldKB\n",
		 app->pkg, files, bitmaps, pages,
		 atomic_long_read(&lb_bitmap_bytes) >> 10);
}

/*
 * Advise only the pages that were resident when the snapshot was taken.
 * Gaps of up to LB_RANGE_GAP pages are bridged and a run is split at
 * LB_RANGE_MAX pages, mirroring the vendor defaults g_max_gap_range = 4
 * and g_max_merge_range = 128.
 */
#define LB_RANGE_GAP	4
#define LB_RANGE_MAX	128

/* Keep speculative I/O bounded even for a fully cached large APK. */
#define LB_PREREAD_MAX_PAGES ((16UL * 1024 * 1024) / PAGE_SIZE)

static unsigned long lb_range_end(const unsigned long *bm, unsigned long nr,
				  unsigned long start)
{
	unsigned long end, next;
	unsigned long limit = min(nr, start + LB_RANGE_MAX);

	for (;;) {
		end = find_next_zero_bit(bm, limit, start);
		if (end == limit)
			return end;
		next = find_next_bit(bm, limit, end);
		if (next == limit || next - end > LB_RANGE_GAP)
			return end;
		start = next;
	}
}

static void lb_preread_file(struct lb_file *f, struct lb_preread_acc *acc)
{
	unsigned long nr = f->nr_pages, start, end, budget;
	struct file *fp;

	if (!f->bitmap || acc->pages >= LB_PREREAD_MAX_PAGES)
		return;
	start = find_first_bit(f->bitmap, nr);
	if (start >= nr)
		return;
	fp = filp_open(f->path, O_RDONLY, 0);
	if (IS_ERR(fp))
		return;
	if (file_inode(fp)->i_ino != f->ino ||
	    !timespec64_equal(&file_inode(fp)->i_mtime, &f->mtime))
		goto out;

	/* Reserve room for other code and libraries after a large APK. */
	budget = min(LB_PREREAD_MAX_PAGES - acc->pages,
		     LB_PREREAD_MAX_PAGES / 4);
	while (start < nr && budget) {
		end = min(lb_range_end(f->bitmap, nr, start), start + budget);
		budget -= end - start;
		if (vfs_fadvise(fp, (loff_t)start * PAGE_SIZE,
				(loff_t)(end - start) * PAGE_SIZE, LB_FADV_WILLNEED))
			break;
		acc->pages += end - start;
		start = find_next_bit(f->bitmap, nr, end);
		cond_resched();
	}
	acc->files++;
out:
	fput(fp);
}

static void lb_preread_app(struct lb_app *app)
{
	struct lb_file *f;
	struct lb_preread_acc acc = { 0, 0 };

	if (app->last_preread && lb_min_interval_ms &&
	    time_before(jiffies, app->last_preread +
				msecs_to_jiffies(lb_min_interval_ms))) {
		atomic_inc(&lb_preread_skipped);
		return;
	}
	app->last_preread = jiffies;

	list_for_each_entry(f, &app->files, list)
		lb_preread_file(f, &acc);

	atomic_add(acc.files, &lb_preread_files);
	atomic_add((int)acc.pages, &lb_preread_bytes);
	pr_debug("preread: pkg=%s files=%u pages=%lu\n",
		 app->pkg, acc.files, acc.pages);
}

/* ------------------------------------------------------------------ */
/* ioctl                                                               */
/* ------------------------------------------------------------------ */

static long lb_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	struct lb_owner owner;
	struct lb_app_preread_info_size sz;
	struct lb_app_preread_info *info;
	size_t buf_size, need;
	u32 version;
	int ret = 0;

	atomic_inc(&lb_ioctl_calls);
	WRITE_ONCE(lb_last_cmd, cmd);

	switch (cmd) {
	case LB_COLLECT_START:
		if (copy_from_user(&owner, argp, sizeof(owner)))
			return -EFAULT;
		owner.package_name[LB_PKG_MAX - 1] = '\0';
		if (!lb_valid_package_name(owner.package_name))
			return -EINVAL;

		mutex_lock(&lb_lock);
		{
			struct lb_app *app = lb_app_get_or_add(owner.package_name,
							       owner.uid, owner.pid);

			if (!app) {
				mutex_unlock(&lb_lock);
				return -ENOMEM;
			}
			lb_scan_package(app);
			atomic_inc(&lb_collect_calls);
			pr_debug("collect: uid=%u pid=%d pkg=%s files=%u\n",
				 owner.uid, owner.pid, app->pkg, app->nr_files);
		}
		mutex_unlock(&lb_lock);
		return 0;

	case LB_CLEAR:
		if (copy_from_user(&owner, argp, sizeof(owner)))
			return -EFAULT;
		owner.package_name[LB_PKG_MAX - 1] = '\0';
		if (!lb_valid_package_name(owner.package_name))
			return -EINVAL;
		mutex_lock(&lb_lock);
		{
			struct lb_app *app = lb_app_find(owner.package_name);

			if (app)
				lb_app_remove(app);
		}
		mutex_unlock(&lb_lock);
		return 0;

	case LB_LAUNCH_FINISH:
		if (copy_from_user(&owner, argp, sizeof(owner)))
			return -EFAULT;
		owner.package_name[LB_PKG_MAX - 1] = '\0';
		if (!lb_valid_package_name(owner.package_name))
			return -EINVAL;
		mutex_lock(&lb_lock);
		{
			struct lb_app *app = lb_app_find(owner.package_name);

			if (app)
				lb_snapshot_app(app);
		}
		mutex_unlock(&lb_lock);
		return 0;

	case LB_LAUNCH_ABORT:
		return 0;

	case LB_GET_PREREAD_SIZE:
		if (copy_from_user(&sz, argp, sizeof(sz)))
			return -EFAULT;
		sz.app_info.owner.package_name[LB_PKG_MAX - 1] = '\0';
		if (!lb_valid_package_name(sz.app_info.owner.package_name))
			return -EINVAL;

		mutex_lock(&lb_lock);
		{
			struct lb_app *app =
				lb_app_find(sz.app_info.owner.package_name);

			/* vendor semantics: -1 unknown app, -2 known but no files */
			if (!app) {
				atomic_inc(&lb_size_miss);
				mutex_unlock(&lb_lock);
				return -1;
			}
			need = lb_total_size(app);
			if (!need || list_empty(&app->files)) {
				mutex_unlock(&lb_lock);
				return -2;
			}
			if (need > LB_MAX_BUF) {
				mutex_unlock(&lb_lock);
				return -ENOMEM;
			}
			sz.info_size = need;
			atomic_inc(&lb_size_calls);
			if (atomic_read(&lb_size_calls) <= 5)
				pr_debug("size: pkg=%s need=%zu\n", app->pkg, need);
		}
		mutex_unlock(&lb_lock);

		if (copy_to_user(argp, &sz, sizeof(sz)))
			return -EFAULT;
		return 0;

	case LB_GET_PREREAD_INFO:
		if (get_user(buf_size,
			     (unsigned long __user *)(arg + LB_BUF_SIZE_OFF)))
			return -EFAULT;
		if (buf_size < sizeof(*info) || buf_size > LB_MAX_BUF)
			return -EINVAL;

		info = vzalloc(buf_size);
		if (!info)
			return -ENOMEM;

		if (copy_from_user(info, argp, sizeof(*info))) {
			vfree(info);
			return -EFAULT;
		}
		info->app_info.owner.package_name[LB_PKG_MAX - 1] = '\0';
		if (!lb_valid_package_name(info->app_info.owner.package_name)) {
			vfree(info);
			return -EINVAL;
		}
		info->preread_info_buf_size = buf_size;

		mutex_lock(&lb_lock);
		{
			struct lb_app *app =
				lb_app_find(info->app_info.owner.package_name);

			if (!app) {
				atomic_inc(&lb_info_miss);
				mutex_unlock(&lb_lock);
				vfree(info);
				return -1;
			}
			lb_fill_info(app, info);
			atomic_inc(&lb_info_calls);
			atomic_add(info->file_sequential.file_num,
				   &lb_entries_sent);
			if (atomic_read(&lb_info_calls) <= 5)
				pr_debug("info: pkg=%s files=%u\n", app->pkg,
					 info->file_sequential.file_num);
			need = lb_total_size(app);
		}
		mutex_unlock(&lb_lock);

		if (need > buf_size)
			need = buf_size;
		if (copy_to_user(argp, info, need))
			ret = -EFAULT;
		vfree(info);
		return ret;

	case LB_GET_VERSION:
		version = LB_VERSION;
		if (copy_to_user(argp, &version, sizeof(version)))
			return -EFAULT;
		return 0;

	case LB_PTE_SNAPSHOT:
		atomic_inc(&lb_pte_calls);
		atomic_inc(&lb_pte_snapshot);
		if (copy_from_user(&owner, argp, sizeof(owner)))
			return -EFAULT;
		owner.package_name[LB_PKG_MAX - 1] = '\0';
		if (!lb_valid_package_name(owner.package_name))
			return -EINVAL;
		mutex_lock(&lb_lock);
		{
			struct lb_app *app = lb_app_find(owner.package_name);

			if (app)
				lb_snapshot_app(app);
		}
		mutex_unlock(&lb_lock);
		return 0;

	case LB_PTE_PREREAD:
		atomic_inc(&lb_pte_calls);
		atomic_inc(&lb_pte_preread);
		if (copy_from_user(&owner, argp, sizeof(owner)))
			return -EFAULT;
		owner.package_name[LB_PKG_MAX - 1] = '\0';
		if (!lb_valid_package_name(owner.package_name))
			return -EINVAL;
		mutex_lock(&lb_lock);
		{
			struct lb_app *app = lb_app_find(owner.package_name);

			if (app)
				lb_preread_app(app);
		}
		mutex_unlock(&lb_lock);
		return 0;

	case LB_PTE_INTERRUPT:
		atomic_inc(&lb_pte_calls);
		atomic_inc(&lb_pte_interrupt);
		return 0;

	default:
		atomic_inc(&lb_unknown_calls);
		return -ENOIOCTLCMD;
	}
}

static const struct file_operations lb_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= lb_ioctl,
	.compat_ioctl	= lb_ioctl,
	.llseek		= noop_llseek,
};

static struct miscdevice lb_miscdev = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "iorap_dev",
	.fops	= &lb_fops,
	.mode	= 0666,
};

/* ------------------------------------------------------------------ */
/* proc status nodes                                                   */
/* ------------------------------------------------------------------ */

static int lb_collect_show(struct seq_file *m, void *v)
{
	struct lb_app *a;

	mutex_lock(&lb_lock);
	seq_printf(m, "iorap version: %u.%u.%u\n", 3, 0, 0);
	seq_printf(m, "mi_iorapd: file_sequential mode, apps: %u\n", lb_nr_apps);
	seq_printf(m, "calls: collect=%d size=%d(info) info=%d(info), miss=%d/%d\n",
		   atomic_read(&lb_collect_calls), atomic_read(&lb_size_calls),
		   atomic_read(&lb_info_calls), atomic_read(&lb_size_miss),
		   atomic_read(&lb_info_miss));
	seq_printf(m, "entries_sent=%d\n", atomic_read(&lb_entries_sent));
	seq_printf(m, "ioctl: total=%d last=0x%08x pte=%d unknown=%d\n",
		   atomic_read(&lb_ioctl_calls), READ_ONCE(lb_last_cmd),
		   atomic_read(&lb_pte_calls), atomic_read(&lb_unknown_calls));
	seq_printf(m, "pte: snapshot=%d preread=%d interrupt=%d\n",
		   atomic_read(&lb_pte_snapshot), atomic_read(&lb_pte_preread),
		   atomic_read(&lb_pte_interrupt));
	seq_printf(m, "preread: files=%d pages=%d skipped=%d\n",
		   atomic_read(&lb_preread_files), atomic_read(&lb_preread_bytes),
		   atomic_read(&lb_preread_skipped));
	seq_printf(m, "snapshot: calls=%d pages=%d bitmap_mem=%ldKB cap=%luKB\n",
		   atomic_read(&lb_snapshot_calls),
		   atomic_read(&lb_snapshot_pages),
		   atomic_long_read(&lb_bitmap_bytes) >> 10, lb_bitmap_cap >> 10);
	seq_printf(m, "caps: interval=%ums\n", lb_min_interval_ms);
	seq_printf(m, "package_dirs: hits=%d walks=%d\n",
		   atomic_read(&lb_dir_hits), atomic_read(&lb_dir_walks));
	if (list_empty(&lb_apps)) {
		seq_puts(m, "file sequential collect app is empty\n");
	} else {
		list_for_each_entry(a, &lb_apps, node) {
			struct lb_file *f;
			unsigned int i = 0;

			seq_printf(m, "app:%s, uid:%u, files:%u\n",
				   a->pkg, a->uid, a->nr_files);
			list_for_each_entry(f, &a->files, list)
				seq_printf(m, "  [%u] %s pages:%lld\n", i++,
					   f->path, (long long)f->nr_pages);
		}
	}
	mutex_unlock(&lb_lock);
	return 0;
}

static int lb_collect_open(struct inode *inode, struct file *file)
{
	return single_open(file, lb_collect_show, NULL);
}

static const struct file_operations lb_collect_fops = {
	.owner		= THIS_MODULE,
	.open		= lb_collect_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int lb_hot_collect_show(struct seq_file *m, void *v)
{
	seq_puts(m, "mi_iorapd: hot collect not implemented\n");
	return 0;
}

static int lb_hot_collect_open(struct inode *inode, struct file *file)
{
	return single_open(file, lb_hot_collect_show, NULL);
}

static const struct file_operations lb_hot_collect_fops = {
	.owner		= THIS_MODULE,
	.open		= lb_hot_collect_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static struct proc_dir_entry *lb_proc_dir;

/* ------------------------------------------------------------------ */
/* init                                                                */
/* ------------------------------------------------------------------ */

static int __init lb_init(void)
{
	int ret;

	ret = misc_register(&lb_miscdev);
	if (ret) {
		pr_err("misc_register failed: %d\n", ret);
		return ret;
	}

	lb_proc_dir = proc_mkdir("iorap_node", NULL);
	if (!lb_proc_dir) {
		pr_err("proc_mkdir iorap_node failed\n");
		goto err_misc;
	}
	if (!proc_create("collect", 0444, lb_proc_dir, &lb_collect_fops)) {
		pr_err("proc_create collect failed\n");
		goto err_dir;
	}
	if (!proc_create("hot_collect", 0444, lb_proc_dir,
			 &lb_hot_collect_fops)) {
		pr_err("proc_create hot_collect failed\n");
		remove_proc_entry("collect", lb_proc_dir);
		goto err_dir;
	}

	{
		unsigned long total_mb = ((unsigned long)totalram_pages << PAGE_SHIFT) >> 20;
		unsigned int kb;

		if (!total_mb)
			total_mb = 4096;

		/* 1/2048 of RAM for page bitmaps, clamped to 2..5 MB: the
		 * vendor caps its collected metadata at 0x500000 as well.
		 */
		kb = (unsigned int)(total_mb / 2);
		if (kb < 2048)
			kb = 2048;
		if (kb > 5120)
			kb = 5120;
		if (lb_bitmap_cap_kb)
			kb = lb_bitmap_cap_kb;

		lb_bitmap_cap = (unsigned long)kb * 1024;
		pr_info("ram %luMB -> bitmap cap %uKB, interval %ums\n",
			total_mb, kb, lb_min_interval_ms);
	}

	pr_info("registered /dev/%s minor %d, /proc/iorap_node, version 3.0.0\n",
		lb_miscdev.name, lb_miscdev.minor);
	return 0;

err_dir:
	remove_proc_entry("iorap_node", NULL);
err_misc:
	misc_deregister(&lb_miscdev);
	return -ENOMEM;
}

static void __exit lb_exit(void)
{
	remove_proc_entry("hot_collect", lb_proc_dir);
	remove_proc_entry("collect", lb_proc_dir);
	remove_proc_entry("iorap_node", NULL);
	misc_deregister(&lb_miscdev);
	mutex_lock(&lb_lock);
	lb_apps_free_all();
	mutex_unlock(&lb_lock);
}

module_init(lb_init);
module_exit(lb_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Xiaomi launch-boost (iorap) compatibility driver");