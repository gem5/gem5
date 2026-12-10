/*
 * Copyright (c) 2026 ARM Limited
 * All rights reserved.
 *
 * The license below extends only to copyright in the software and shall
 * not be construed as granting a license to any other intellectual
 * property including but not limited to intellectual property relating
 * to a hardware implementation of the functionality of the software
 * licensed hereunder.  You may use the software subject to the license
 * terms below provided that you ensure that this notice is replicated
 * unmodified and in its entirety in all distributions of the software,
 * modified or unmodified, in source code or in binary form.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met: redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer;
 * redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution;
 * neither the name of the copyright holders nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Guest half of the VirtIO 9P checkpoint test; it runs as init on a 9P
 * root (see ../configs/lock_across_checkpoint.py).
 *
 * The parent asks for a write lock on /locktest/lock, which a host
 * process holds, so its Tlock blocks at the server. A child takes a
 * checkpoint while that request is outstanding and then creates
 * /locktest/checkpointed. The host process waits for that file, creates
 * /locktest/released and drops the lock.
 *
 * The parent succeeds if its F_SETLKW returns 0 and the release marker
 * exists when it does: the request survived the drain without an error
 * reaching the guest, and the lock was not granted early. The same
 * program covers a restore, since the restored child resumes after its
 * checkpoint instruction and the restored parent is still waiting.
 *
 * The result leaves gem5 through m5_exit (success) or m5_fail (failure,
 * with the reason on the console).
 */

#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include <gem5/m5ops.h>

static void
say(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    printf("lock_init: ");
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
    fflush(stdout);
}

static void
fail(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    printf("lock_init: FAIL: ");
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
    fflush(stdout);
    m5_fail(0, 1);
    for (;;)
        pause();
}

static void
child(void)
{
    int fd;

    /* A simulated second is ample for the parent's Tlock to reach the
     * device; the host checks the checkpoint for the held request. */
    sleep(1);
    say("taking checkpoint");
    m5_checkpoint(0, 0);
    say("running after checkpoint");
    fd = open("/locktest/checkpointed", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        fail("create /locktest/checkpointed: %s", strerror(errno));
    close(fd);
    _exit(0);
}

int
main(void)
{
    struct flock fl;
    int fd, status;
    pid_t pid;

    /* A write lock on the whole file: l_start and l_len stay 0 */
    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;

    say("start");
    fd = open("/locktest/lock", O_RDWR);
    if (fd < 0)
        fail("open /locktest/lock: %s", strerror(errno));

    pid = fork();
    if (pid < 0)
        fail("fork: %s", strerror(errno));
    if (pid == 0)
        child();

    say("waiting for the lock");
    if (fcntl(fd, F_SETLKW, &fl) < 0)
        fail("F_SETLKW: %s", strerror(errno));
    if (access("/locktest/released", F_OK) < 0)
        fail("lock granted before the host released it");
    say("lock acquired after the host released it");

    if (waitpid(pid, &status, 0) < 0)
        fail("waitpid: %s", strerror(errno));
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
        fail("child failed, status 0x%x", status);

    say("PASS");
    m5_exit(0);
    for (;;)
        pause();
}
