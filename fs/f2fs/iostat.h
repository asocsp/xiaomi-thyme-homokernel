/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright 2021 Google LLC
 * Author: Daeho Jeong <daehojeong@google.com>
 */
#ifndef __F2FS_IOSTAT_H__
#define __F2FS_IOSTAT_H__

#ifdef CONFIG_F2FS_IOSTAT

#define DEFAULT_IOSTAT_PERIOD_MS	3000
#define MIN_IOSTAT_PERIOD_MS		100
/* maximum period of iostat tracing is 1 day */
#define MAX_IOSTAT_PERIOD_MS		8640000

enum {
	READ_IO,
	WRITE_SYNC_IO,
	WRITE_ASYNC_IO,
	MAX_IO_TYPE,
};

struct iostat_lat_info {
	unsigned long sum_lat[MAX_IO_TYPE][NR_PAGE_TYPE];	/* sum of io latencies */
	unsigned long peak_lat[MAX_IO_TYPE][NR_PAGE_TYPE];	/* peak io latency */
	unsigned int bio_cnt[MAX_IO_TYPE][NR_PAGE_TYPE];	/* bio count */
};

extern int __maybe_unused iostat_info_seq_show(struct seq_file *seq,
			void *offset);
extern void f2fs_reset_iostat(struct f2fs_sb_info *sbi);
extern void f2fs_update_iostat(struct f2fs_sb_info *sbi,
			enum iostat_type type, unsigned long long io_bytes);

/* All buffered I/O uses f2fs_bioset. Keep the inline vectors after bio. */
struct bio_iostat_ctx {
	struct f2fs_sb_info *sbi;
	unsigned long submit_ts;
	enum page_type type;
	struct bio bio;
};

#define F2FS_IOSTAT_PAD offsetof(struct bio_iostat_ctx, bio)

static inline void iostat_update_submit_ctx(struct f2fs_sb_info *sbi,
					    struct bio *bio, enum page_type type)
{
	struct bio_iostat_ctx *ctx = container_of(bio, struct bio_iostat_ctx, bio);

	/* Initialize even on pool reuse. Never take over bi_private. */
	ctx->sbi = READ_ONCE(sbi->iostat_enable) ? sbi : NULL;
	if (ctx->sbi) {
		ctx->submit_ts = jiffies;
		ctx->type = type;
	}
}

void f2fs_iostat_complete(struct bio *bio, int rw);
extern int f2fs_init_iostat(struct f2fs_sb_info *sbi);
extern void f2fs_destroy_iostat(struct f2fs_sb_info *sbi);
#else
static inline void f2fs_update_iostat(struct f2fs_sb_info *sbi,
		enum iostat_type type, unsigned long long io_bytes) {}
#define F2FS_IOSTAT_PAD 0
static inline void f2fs_iostat_complete(struct bio *bio, int rw) {}
static inline void iostat_update_submit_ctx(struct f2fs_sb_info *sbi,
					    struct bio *bio, enum page_type type) {}
static inline int f2fs_init_iostat(struct f2fs_sb_info *sbi) { return 0; }
static inline void f2fs_destroy_iostat(struct f2fs_sb_info *sbi) {}
#endif
#endif /* __F2FS_IOSTAT_H__ */
