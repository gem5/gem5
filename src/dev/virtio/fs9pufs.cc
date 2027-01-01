/*
 * Copyright (c) 2014-2025 ARM Limited
 * All rights reserved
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

#include "dev/virtio/fs9pufs.hh"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>

#include "base/logging.hh"
#include "base/trace.hh"
#include "debug/VIO9P.hh"
#include "debug/VIO9PUfs.hh"
#include "params/VirtIO9PUfs.hh"

namespace gem5
{

VirtIO9PUfs::VirtIO9PUfs(const Params &params)
    : VirtIO9PProxy(params),
      fd_to_ufs(-1),
      fd_from_ufs(-1),
      srv(nullptr),
      conn(nullptr)
{}

VirtIO9PUfs::~VirtIO9PUfs()
{}

void
VirtIO9PUfs::startup()
{
    DPRINTF(VIO9P, "VirtIO9PUfs: startup\n");
    start();
    dataEvent.reset(new UfsDataEvent(*this, fd_from_ufs, POLLIN));
    pollQueue.schedule(dataEvent.get());
}

void
VirtIO9PUfs::start()
{
    const Params &p = dynamic_cast<const Params &>(params());

    if (srv != nullptr) {
        DPRINTF(VIO9P, "VirtIO9PUfs: already started\n");
        return;
    }

    // After the root come the npfs debug level, the number of worker
    // threads, whether to serve every request as gem5's own user instead
    // of switching to the user the guest attaches as (switching needs
    // privilege that gem5 normally lacks), the maximum message size (0
    // keeps the npfs default, which the guest then negotiates down), and
    // whether to confine the server to the root. A confined server that
    // cannot chroot to root does not start; there is deliberately no
    // unconfined fallback.
    srv = ufs_start(const_cast<char *>(p.root.c_str()),
                    debug::VIO9PUfs ? 1 : 0, 2, 1, 0, p.confine);
    // fatal_if fetches its logger before it evaluates the message
    // arguments, and that can overwrite errno, so keep the cause first.
    const int start_errno = errno;
    fatal_if(srv == nullptr, "%s: failed to start the 9P server for %s%s: %s",
             name(), p.root, p.confine ? " (confined)" : "",
             std::strerror(start_errno));

    // A server can carry several connections; this device uses one, and
    // it is that connection, not the server, that holds the 9P state.
    conn = ufs_connect(srv, &fd_from_ufs, &fd_to_ufs);
    panic_if(conn == nullptr, "Failed to connect to the 9P server");

    // A drain must stop waiting for the server to take its flushes at
    // drainTimeout, and a blocking write could not. Only gem5's end of
    // the pipe becomes nonblocking; npfs's end stays blocking.
    const int flags(fcntl(fd_to_ufs, F_GETFL));
    const bool nonblocking(flags >= 0 &&
                           fcntl(fd_to_ufs, F_SETFL, flags | O_NONBLOCK) == 0);
    const int fcntl_errno = errno;
    panic_if(!nonblocking, "%s: cannot make the request pipe nonblocking: %s",
             name(), std::strerror(fcntl_errno));
}

ssize_t
VirtIO9PUfs::read(uint8_t *data, size_t len)
{
    gem5_assert(fd_from_ufs >= 0,
                "%s: cannot read %d bytes from UFS: invalid pipe fd %d",
                name(), len, fd_from_ufs);
    const int ret(::read(fd_from_ufs, static_cast<void *>(data), len));
    return ret < 0 ? -errno : ret;
}

ssize_t
VirtIO9PUfs::write(const uint8_t *data, size_t len)
{
    gem5_assert(fd_to_ufs >= 0,
                "%s: cannot write %d bytes to UFS: invalid pipe fd %d", name(),
                len, fd_to_ufs);
    const int ret(::write(fd_to_ufs, static_cast<const void *>(data), len));
    return ret < 0 ? -errno : ret;
}

void
VirtIO9PUfs::UfsDataEvent::process(int revent)
{
    parent.serverDataReady(pfd.fd);
}

void
VirtIO9PUfs::serialize(CheckpointOut &cp) const
{
    int datalen;
    char *data;

    datalen = ufs_checkpoint(conn, reinterpret_cast<void **>(&data));
    panic_if(datalen < 0, "VirtIO9PUfs: serialize failed");

    SERIALIZE_SCALAR(datalen);
    SERIALIZE_ARRAY(data, datalen);
    free(data);
    VirtIO9PBase::serialize(cp);
}

void
VirtIO9PUfs::unserialize(CheckpointIn &cp)
{
    int datalen;
    char *data;
    char err[256];

    start();
    UNSERIALIZE_SCALAR(datalen);
    data = static_cast<char *>(malloc(datalen));
    UNSERIALIZE_ARRAY(data, datalen);
    fatal_if(ufs_restore(conn, data, datalen, err, sizeof(err)) < 0,
             "%s: failed to restore UFS connection: %s", name(), err);
    free(data);

    VirtIO9PBase::unserialize(cp);
}

} // namespace gem5
