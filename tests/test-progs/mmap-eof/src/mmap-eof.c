/*
 * Copyright (c) 2026 The Regents of the University of California
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDER AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <unistd.h>

#define MAP_COUNT 160
#define FD_COUNT 256

#define CHECK(condition)                                                      \
    do {                                                                      \
        if (!(condition)) {                                                   \
            fprintf(stderr, "FAIL line %d: %s (errno=%d: %s)\n", __LINE__,    \
                    #condition, errno, strerror(errno));                      \
            return 1;                                                         \
        }                                                                     \
    } while (0)

int
main(int argc, char **argv)
{
    const long page_size = sysconf(_SC_PAGESIZE);
    CHECK(page_size > 0);

    const char *file_name = "mmap-eof-file";
    int fd = open(file_name, O_RDWR | O_CREAT | O_TRUNC, 0600);
    CHECK(fd >= 0);
    CHECK(write(fd, "f", 1) == 1);

    char *mapping =
        mmap(NULL, 2 * page_size, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, 0);
    CHECK(mapping != MAP_FAILED);

    int empty_fd = open("mmap-eof-empty", O_RDWR | O_CREAT | O_TRUNC, 0600);
    CHECK(empty_fd >= 0);
    const size_t span = 64 * page_size;
    char *fresh = mmap(NULL, span, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    CHECK(fresh != MAP_FAILED);
    CHECK(read(empty_fd, fresh, span) == 0);
    CHECK(munmap(fresh, span) == 0);

    int pipe_fds[2];
    CHECK(pipe(pipe_fds) == 0);
    CHECK(write(pipe_fds[1], "p", 1) == 1);
    errno = 0;
    CHECK(read(pipe_fds[0], mapping + page_size, 1) == -1 && errno == EFAULT);
    char byte = 0;
    CHECK(read(pipe_fds[0], &byte, 1) == 1 && byte == 'p');
    CHECK(close(pipe_fds[0]) == 0);
    CHECK(close(pipe_fds[1]) == 0);

    errno = 0;
    CHECK(pread(fd, mapping + page_size, 1, 0) == -1 && errno == EFAULT);

    CHECK(pipe(pipe_fds) == 0);
    CHECK(write(pipe_fds[1], "s", 1) == 1);
    CHECK(close(pipe_fds[1]) == 0);
    CHECK(read(pipe_fds[0], mapping + page_size - 1, 2) == 1);
    CHECK(mapping[page_size - 1] == 's');
    CHECK(close(pipe_fds[0]) == 0);

    CHECK(pipe(pipe_fds) == 0);
    CHECK(write(pipe_fds[1], "ab", 2) == 2);
    CHECK(close(pipe_fds[1]) == 0);
    errno = 0;
    CHECK(read(pipe_fds[0], mapping + page_size - 1, 2) == -1 &&
          errno == EFAULT);
    char pair[2];
    CHECK(read(pipe_fds[0], pair, 2) == 2 && !memcmp(pair, "ab", 2));
    CHECK(close(pipe_fds[0]) == 0);

    // The first complete pipe buffer must be consumed, but not
    // the byte whose destination is on the page beyond EOF.
    char payload[page_size + 1];
    memset(payload, 'x', page_size);
    payload[page_size] = 'y';
    CHECK(pipe(pipe_fds) == 0);
    CHECK(write(pipe_fds[1], payload, page_size + 1) == page_size + 1);
    CHECK(close(pipe_fds[1]) == 0);
    CHECK(read(pipe_fds[0], mapping, page_size + 1) == page_size);
    CHECK(!memcmp(mapping, payload, page_size));
    CHECK(read(pipe_fds[0], &byte, 1) == 1 && byte == 'y');
    CHECK(read(pipe_fds[0], &byte, 1) == 0);
    CHECK(close(pipe_fds[0]) == 0);

    CHECK(write(fd, "g", 1) == 1);
    CHECK(lseek(fd, 0, SEEK_SET) == 0);
    CHECK(read(fd, mapping + page_size - 1, 2) == 1);
    CHECK(mapping[page_size - 1] == 'f');
    CHECK(lseek(fd, 0, SEEK_CUR) == 1);
    CHECK(pread(fd, mapping + page_size - 1, 2, 0) == 1);
    CHECK(lseek(fd, 0, SEEK_CUR) == 1);
    CHECK(read(fd, &byte, 1) == 1 && byte == 'g');
    CHECK(read(fd, mapping + page_size, 1) == 0);

    errno = 0;
    CHECK(syscall(SYS_getrandom, mapping + page_size, 1, 0) == -1 &&
          errno == EFAULT);
    errno = 0;
    CHECK(syscall(SYS_getcwd, mapping + page_size, page_size) == -1 &&
          errno == EFAULT);
    memset(mapping, 0x55, page_size);
    long len = syscall(SYS_getcwd, mapping, page_size);
    CHECK(len > 0 && len < page_size && mapping[len] == 0x55);

    int zero_fd = open("/dev/zero", O_RDONLY);
    CHECK(zero_fd >= 0);
    char *zero_mapping =
        mmap(NULL, page_size, PROT_READ, MAP_PRIVATE, zero_fd, 0);
    CHECK(zero_mapping != MAP_FAILED);
    CHECK(zero_mapping[0] == 0 && zero_mapping[page_size - 1] == 0);
    CHECK(close(zero_fd) == 0);

    char *empty_mapping = mmap(NULL, page_size, PROT_READ | PROT_WRITE,
                               MAP_PRIVATE, empty_fd, 0);
    CHECK(empty_mapping != MAP_FAILED);
    CHECK(read(empty_fd, empty_mapping, 1) == 0);
    CHECK(pread(empty_fd, empty_mapping, 1, 0) == 0);
    errno = 0;
    CHECK(pread(fd, empty_mapping, 1, 0) == -1 && errno == EFAULT);
    CHECK(close(empty_fd) == 0);
    CHECK(unlink("mmap-eof-empty") == 0);

    char *mappings[MAP_COUNT];
    int duplicate_fd = dup(fd);
    CHECK(duplicate_fd >= 0);
    for (int i = 0; i < MAP_COUNT; ++i) {
        const int mapping_fd = (i & 1) ? fd : duplicate_fd;
        mappings[i] =
            mmap(NULL, page_size, PROT_READ, MAP_PRIVATE, mapping_fd, 0);
        CHECK(mappings[i] != MAP_FAILED);
    }

    char *last = mapping + page_size - 1;
    *last = 'w';
    struct iovec iov[2];
    iov[0].iov_base = last;
    iov[0].iov_len = 1;
    iov[1].iov_base = last + 1;
    iov[1].iov_len = 1;
    CHECK(lseek(fd, 0, SEEK_END) == 2);
    CHECK(write(fd, last, 2) == 1);
    CHECK(pwrite(fd, last, 2, 4) == 1);
    CHECK(lseek(fd, 0, SEEK_CUR) == 3);
    CHECK(writev(fd, iov, 2) == 1);
    CHECK(lseek(fd, 0, SEEK_CUR) == 4);
    char written[3];
    CHECK(pread(fd, written, 3, 2) == 3 && !memcmp(written, "www", 3));
    struct iovec partial_iov[2];
    partial_iov[0].iov_base = last;
    partial_iov[0].iov_len = 2;
    partial_iov[1].iov_base = last;
    partial_iov[1].iov_len = 1;
    CHECK(lseek(fd, 0, SEEK_END) == 5);
    CHECK(writev(fd, partial_iov, 2) == 1);
    CHECK(pread(fd, &byte, 1, 5) == 1 && byte == 'w');
    errno = 0;
    CHECK(write(fd, last + 1, 1) == -1 && errno == EFAULT);
    errno = 0;
    CHECK(pwrite(fd, last + 1, 1, 0) == -1 && errno == EFAULT);
    struct iovec bad_iov[2];
    bad_iov[0].iov_base = last + 1;
    bad_iov[0].iov_len = 1;
    bad_iov[1].iov_base = last;
    bad_iov[1].iov_len = 1;
    errno = 0;
    CHECK(writev(fd, bad_iov, 2) == -1 && errno == EFAULT);

    CHECK(close(fd) == 0);
    CHECK(close(duplicate_fd) == 0);
    CHECK(unlink(file_name) == 0);
    for (int i = 0; i < MAP_COUNT; ++i) {
        CHECK(mappings[i][0] == 'f');
    }

    // Only gem5 needs a host descriptor to retain a file mapping.
    if (argc == 2 && !strcmp(argv[1], "--gem5-backing-fd")) {
        char *fixed_mapping = mmap(NULL, page_size, PROT_READ | PROT_WRITE,
                                   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        CHECK(fixed_mapping != MAP_FAILED);
        fixed_mapping[0] = 'x';

        int fixed_fd =
            open("mmap-eof-fixed", O_RDWR | O_CREAT | O_TRUNC, 0600);
        CHECK(fixed_fd >= 0);
        CHECK(write(fixed_fd, "y", 1) == 1);

        int open_fds[FD_COUNT];
        int open_count = 0;
        errno = 0;
        while (open_count < FD_COUNT) {
            int filler = open("/dev/null", O_RDONLY);
            if (filler < 0) {
                break;
            }
            open_fds[open_count++] = filler;
        }
        CHECK(errno == EMFILE);

        errno = 0;
        CHECK(mmap(fixed_mapping, page_size, PROT_READ,
                   MAP_PRIVATE | MAP_FIXED, fixed_fd, 0) == MAP_FAILED &&
              errno == EMFILE);
        CHECK(fixed_mapping[0] == 'x');

        for (int i = 0; i < open_count; ++i) {
            CHECK(close(open_fds[i]) == 0);
        }
        CHECK(close(fixed_fd) == 0);
        CHECK(unlink("mmap-eof-fixed") == 0);
        CHECK(munmap(fixed_mapping, page_size) == 0);
    }

    CHECK(munmap(zero_mapping, page_size) == 0);
    CHECK(munmap(empty_mapping, page_size) == 0);
    for (int i = 0; i < MAP_COUNT; ++i) {
        CHECK(munmap(mappings[i], page_size) == 0);
    }

    puts("PASS mmap EOF syscall checks");
    CHECK(fflush(stdout) == 0);
    if (argc == 2 && !strcmp(argv[1], "--gem5-backing-fd")) {
        (void)((volatile char *)mapping)[page_size];
        return 1;
    }
    CHECK(munmap(mapping, 2 * page_size) == 0);
    return 0;
}
