// Minimal io_uring: O_DIRECT block read via READ_FIXED + registered buffer.
// Demonstrates the fast path: pin-once, DMA straight into our page.
//
// Build:  cc -O2 -o uring_fixed_read uring_fixed_read.c
// Run:    sudo ./uring_fixed_read /dev/nvme0n1   (or any block device)

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <linux/io_uring.h>
#include <stdatomic.h>

#define QD      4
#define BS      4096

static int io_uring_setup(unsigned entries, struct io_uring_params *p)
{ return syscall(__NR_io_uring_setup, entries, p); }

static int io_uring_enter(int fd, unsigned to_submit, unsigned min_complete,
                          unsigned flags)
{ return syscall(__NR_io_uring_enter, fd, to_submit, min_complete, flags, NULL, 0); }

static int io_uring_register(int fd, unsigned op, void *arg, unsigned nr)
{ return syscall(__NR_io_uring_register, fd, op, arg, nr); }

int main(int argc, char **argv)
{
    if (argc != 2) { fprintf(stderr, "usage: %s <blockdev>\n", argv[0]); return 1; }

    // O_DIRECT → bio pages = our buffer's pages (block/fops.c:358 path).
    // Buffered would hit page cache instead and copy out via filemap.c:2799.
    int bfd = open(argv[1], O_RDONLY | O_DIRECT);
    if (bfd < 0) { perror("open"); return 1; }

    // ---- ring setup ------------------------------------------------------
    struct io_uring_params p = {0};
    int ring_fd = io_uring_setup(QD, &p);
    if (ring_fd < 0) { perror("io_uring_setup"); return 1; }

    // SQ ring head/tail/array and CQ ring are mmap'd — this is the
    // "control-plane zero-copy": kernel and user share these pages directly.
    size_t sq_sz = p.sq_off.array + p.sq_entries * sizeof(unsigned);
    size_t cq_sz = p.cq_off.cqes  + p.cq_entries * sizeof(struct io_uring_cqe);

    void *sq_ptr = mmap(0, sq_sz, PROT_READ|PROT_WRITE,
                        MAP_SHARED|MAP_POPULATE, ring_fd, IORING_OFF_SQ_RING);
    void *cq_ptr = mmap(0, cq_sz, PROT_READ|PROT_WRITE,
                        MAP_SHARED|MAP_POPULATE, ring_fd, IORING_OFF_CQ_RING);
    struct io_uring_sqe *sqes = mmap(0, p.sq_entries * sizeof(struct io_uring_sqe),
                                     PROT_READ|PROT_WRITE, MAP_SHARED|MAP_POPULATE,
                                     ring_fd, IORING_OFF_SQES);
    if (sq_ptr == MAP_FAILED || cq_ptr == MAP_FAILED || sqes == MAP_FAILED)
    { perror("mmap"); return 1; }

    unsigned *sq_tail  = sq_ptr + p.sq_off.tail;
    unsigned *sq_mask  = sq_ptr + p.sq_off.ring_mask;
    unsigned *sq_array = sq_ptr + p.sq_off.array;
    unsigned *cq_head  = cq_ptr + p.cq_off.head;
    unsigned *cq_tail  = cq_ptr + p.cq_off.tail;
    unsigned *cq_mask  = cq_ptr + p.cq_off.ring_mask;
    struct io_uring_cqe *cqes = cq_ptr + p.cq_off.cqes;

    // ---- register buffer -------------------------------------------------
    // Anonymous page, 4K-aligned — satisfies O_DIRECT alignment (fops.c:42
    // checks pos|len against logical_block_size; buffer alignment is checked
    // deeper in bio_iov_iter_get_pages against queue dma_alignment).
    void *buf = mmap(0, BS, PROT_READ|PROT_WRITE,
                     MAP_PRIVATE|MAP_ANONYMOUS, -1, 0);
    memset(buf, 0, BS);  // fault it in

    // IORING_REGISTER_BUFFERS → io_pin_pages (rsrc.c:799) → pin_user_pages.
    // Our page is now pinned; kernel caches its struct page* in imu->bvec[]
    // (rsrc.c:846). is_kbuf=false — this is OUR buffer, not a kernel bio's.
    struct iovec iov = { .iov_base = buf, .iov_len = BS };
    if (io_uring_register(ring_fd, IORING_REGISTER_BUFFERS, &iov, 1) < 0)
    { perror("register_buffers"); return 1; }

    // ---- submit READ_FIXED -----------------------------------------------
    unsigned tail = *sq_tail;
    unsigned idx  = tail & *sq_mask;
    struct io_uring_sqe *sqe = &sqes[idx];
    memset(sqe, 0, sizeof(*sqe));

    sqe->opcode    = IORING_OP_READ_FIXED;
    sqe->fd        = bfd;
    sqe->off       = 0;                 // LBA 0
    sqe->addr      = (unsigned long)buf;// validated against imu->ubuf (rsrc.c:1079)
    sqe->len       = BS;
    sqe->buf_index = 0;                 // → ctx->buf_table.nodes[0]
    sqe->user_data = 0x1234;

    sq_array[idx] = idx;
    // Publish the tail to the kernel. release pairs with kernel's acquire
    // on sq_tail when it pulls the SQE.
    atomic_store_explicit((atomic_uint *)sq_tail, tail + 1, memory_order_release);

    // One syscall. Inside: io_import_fixed (rsrc.c:1069) wraps our pinned
    // page in an ITER_BVEC — no get_user_pages, no page-table walk. That iter
    // flows to __blkdev_direct_IO_async, which hits the iov_iter_is_bvec
    // fast branch (fops.c:349) → bio_iov_bvec_set. NVMe DMAs straight into buf.
    int ret = io_uring_enter(ring_fd, 1, 1, IORING_ENTER_GETEVENTS);
    if (ret < 0) { perror("io_uring_enter"); return 1; }

    // ---- reap CQE --------------------------------------------------------
    // Kernel bumped cq_tail after bio_endio → io_complete_rw.
    // acquire pairs with kernel's release store to cq_tail.
    unsigned ctail = atomic_load_explicit((atomic_uint *)cq_tail, memory_order_acquire);
    unsigned chead = *cq_head;
    if (chead == ctail) { fprintf(stderr, "no cqe?\n"); return 1; }

    struct io_uring_cqe *cqe = &cqes[chead & *cq_mask];
    printf("user_data=%llx res=%d\n", (unsigned long long)cqe->user_data, cqe->res);
    if (cqe->res == BS) {
        // buf is already full — DMA wrote it before the CQE was posted.
        // No copy_to_user happened anywhere in this path.
        unsigned char *p = buf;
        printf("first 16 bytes: ");
        for (int i = 0; i < 16; i++) printf("%02x ", p[i]);
        printf("\n");
    }

    // Consume the CQE: bump head so kernel can reuse the slot.
    atomic_store_explicit((atomic_uint *)cq_head, chead + 1, memory_order_release);

    close(ring_fd);
    close(bfd);
    return 0;
}
