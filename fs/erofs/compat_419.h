#ifndef __EROFS_COMPAT_419_H
#define __EROFS_COMPAT_419_H

#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/bio.h>
#include <linux/radix-tree.h>

#ifndef EROFS_SUPER_MAGIC_V1
#define EROFS_SUPER_MAGIC_V1 0xE0F5E1E2
#endif

#ifndef FT_UNKNOWN
enum {
	FT_UNKNOWN,
	FT_REG_FILE,
	FT_DIR,
	FT_CHRDEV,
	FT_BLKDEV,
	FT_FIFO,
	FT_SOCK,
	FT_SYMLINK,
	FT_MAX
};

static inline unsigned char fs_ftype_to_dtype(unsigned int filetype)
{
	static const unsigned char dtype_by_ftype[FT_MAX] = {
		[FT_UNKNOWN]	= DT_UNKNOWN,
		[FT_REG_FILE]	= DT_REG,
		[FT_DIR]	= DT_DIR,
		[FT_CHRDEV]	= DT_CHR,
		[FT_BLKDEV]	= DT_BLK,
		[FT_FIFO]	= DT_FIFO,
		[FT_SOCK]	= DT_SOCK,
		[FT_SYMLINK]	= DT_LNK,
	};
	if (filetype >= FT_MAX)
		return DT_UNKNOWN;
	return dtype_by_ftype[filetype];
}
#endif

#ifndef lru_to_page
#define lru_to_page(head) (list_entry((head)->prev, struct page, lru))
#endif

#define xa_pointer_tag(entry)		((unsigned long)(entry) & RADIX_TREE_EXCEPTIONAL_ENTRY)
#define xa_tag_pointer(p, tag)		((void *)((unsigned long)(p) | (tag)))
#define xa_untag_pointer(entry)		((void *)((unsigned long)(entry) & ~RADIX_TREE_EXCEPTIONAL_ENTRY))

#endif
