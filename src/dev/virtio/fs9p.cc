/*
 * Copyright (c) 2014-2017 ARM Limited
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

#include "dev/virtio/fs9p.hh"

#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <fstream>
#include <limits>
#include <optional>
#include <set>
#include <vector>

#include "base/callback.hh"
#include "base/output.hh"
#include "debug/VIO9P.hh"
#include "debug/VIO9PData.hh"
#include "params/VirtIO9PBase.hh"
#include "params/VirtIO9PDiod.hh"
#include "params/VirtIO9PProxy.hh"
#include "params/VirtIO9PSocket.hh"
#include "sim/core.hh"
#include "sim/system.hh"

namespace gem5
{

struct P9MsgInfo
{
    P9MsgInfo(P9MsgType _type, std::string _name)
        : type(_type), name(_name) {}

    P9MsgType type;
    std::string name;
};

typedef std::map<P9MsgType, P9MsgInfo> P9MsgInfoMap;

#define P9MSG(type, name)                               \
    { (type), P9MsgInfo((type), "T" # name ) },         \
    { (type + 1), P9MsgInfo((type + 1), "R" # name ) }

static const P9MsgInfoMap p9_msg_info {
    P9MSG(6, LERROR),
    P9MSG(8, STATFS),
    P9MSG(12, LOPEN),
    P9MSG(14, LCREATE),
    P9MSG(16, SYMLINK),
    P9MSG(18, MKNOD),
    P9MSG(20, RENAME),
    P9MSG(22, READLINK),
    P9MSG(24, GETATTR),
    P9MSG(26, SETATTR),
    P9MSG(30, XATTRWALK),
    P9MSG(32, XATTRCREATE),
    P9MSG(40, READDIR),
    P9MSG(50, FSYNC),
    P9MSG(52, LOCK),
    P9MSG(54, GETLOCK),
    P9MSG(70, LINK),
    P9MSG(72, MKDIR),
    P9MSG(74, RENAMEAT),
    P9MSG(76, UNLINKAT),
    P9MSG(100, VERSION),
    P9MSG(102, AUTH),
    P9MSG(104, ATTACH),
    P9MSG(106, ERROR),
    P9MSG(108, FLUSH),
    P9MSG(110, WALK),
    P9MSG(112, OPEN),
    P9MSG(114, CREATE),
    P9MSG(116, READ),
    P9MSG(118, WRITE),
    P9MSG(120, CLUNK),
    P9MSG(122, REMOVE),
    P9MSG(124, STAT),
    P9MSG(126, WSTAT),
};

#undef P9MSG

namespace
{

/** The 9p message types the device inspects or sends itself */
constexpr P9MsgType P9_RLERROR = 7;
constexpr P9MsgType P9_TFLUSH = 108;
constexpr P9MsgType P9_RFLUSH = 109;
constexpr P9MsgType P9_TCLUNK = 120;

/** The tag only Tversion may carry */
constexpr P9Tag P9_NOTAG = 0xffff;

/** 9P2000.L carries Linux errno values, whatever the host's */
constexpr uint32_t P9_EINTR = 4;

/** The header of the request in the chain starting at desc */
P9MsgHeader
requestHeader(const VirtDescriptor *desc)
{
    P9MsgHeader header;
    desc->chainRead(0, (uint8_t *)&header, sizeof(header));
    return p9toh(header);
}

/** The tag a Tflush in the chain starting at desc flushes */
P9Tag
flushedTag(const VirtDescriptor *desc)
{
    P9Tag oldtag;
    desc->chainRead(sizeof(P9MsgHeader), (uint8_t *)&oldtag, sizeof(oldtag));
    return p9toh(oldtag);
}

} // anonymous namespace

VirtIO9PBase::VirtIO9PBase(const Params &params)
    : VirtIODeviceBase(params, ID_9P, sizeof(Config) + params.tag.size(),
                       F_MOUNT_TAG),
      queue(params.system->physProxy, byteOrder, params.queueSize, *this),
      drainTimeout(params.drainTimeout)
{
    config.reset((Config *)
                 operator new(configSize));
    config->len = htog(params.tag.size(), byteOrder);
    memcpy(config->tag, params.tag.c_str(), params.tag.size());

    registerQueue(queue);
}


VirtIO9PBase::~VirtIO9PBase()
{
}

void
VirtIO9PBase::readConfig(PacketPtr pkt, Addr cfgOffset)
{
    readConfigBlob(pkt, cfgOffset, (uint8_t *)config.get());
}

void
VirtIO9PBase::FSQueue::onNotify()
{
    // While a drain is under way the device must not take requests, so
    // that the set it has to finish stays fixed; drainResume() takes
    // whatever the guest posted meanwhile.
    if (parent.drainState() == DrainState::Running) {
        VirtQueue::onNotify();
    }
}

void
VirtIO9PBase::FSQueue::onNotifyDescriptor(VirtDescriptor *desc)
{
    DPRINTF(VIO9P, "Got input data descriptor (len: %i)\n", desc->size());
    parent.forwardRequest(desc);
}

void
VirtIO9PBase::forwardRequest(VirtDescriptor *desc)
{
    DPRINTF(VIO9P, "\tPending transactions: %i\n", pendingTransactions.size());

    const P9MsgHeader header(requestHeader(desc));

    const size_t data_size = header.len - sizeof(header);
    auto data = std::make_unique<uint8_t[]>(data_size);
    desc->chainRead(sizeof(header), data.get(), data_size);

    // Keep track of pending transactions
    pendingTransactions[header.tag] = desc;

    DPRINTF(VIO9P, "recvTMsg\n");
    dumpMsg(header, data.get(), data_size);

    // Notify device of message
    recvTMsg(header, data.get(), data_size, std::nullopt);
}

void
VirtIO9PBase::sendRMsg(const P9MsgHeader &header, const uint8_t *data, size_t size)
{
    DPRINTF(VIO9P, "Sending RMsg\n");
    dumpMsg(header, data, size);
    DPRINTF(VIO9P, "\tPending transactions: %i\n", pendingTransactions.size());
    assert(header.len >= sizeof(header));

    const auto flush(drainFlushes.find(header.tag));
    if (flush != drainFlushes.end()) {
        // The answer to one of the device's own flushes. The server
        // answers a request before the Rflush that ends it, so a
        // request still pending here never ran: hold it.
        const P9Tag oldtag(flush->second);
        drainFlushes.erase(flush);
        holdRequest(oldtag);
        return;
    }

    const auto pending(pendingTransactions.find(header.tag));
    panic_if(pending == pendingTransactions.end(),
             "%s: reply for tag %d, which has no pending request", name(),
             header.tag);
    VirtDescriptor *desc(pending->second);

    // A flush makes a blocked request fail with EINTR and no effect, so
    // the guest need not see the failure: hold the request instead.
    // Clunk is the exception, since it drops the fid even when the
    // close underneath it is interrupted.
    if (header.type == P9_RLERROR && size >= sizeof(uint32_t) &&
        isDrainFlushed(header.tag) && requestHeader(desc).type != P9_TCLUNK) {
        uint32_t ecode;
        memcpy(&ecode, data, sizeof(ecode));
        if (p9toh(ecode) == P9_EINTR) {
            holdRequest(header.tag);
            return;
        }
    }

    // An Rflush answers a guest's Tflush. Read the tag it flushed now,
    // because the guest may reuse the chain once it has the reply.
    std::optional<P9Tag> abandoned;
    if (header.type == P9_RFLUSH) {
        abandoned = flushedTag(desc);
    }

    pendingTransactions.erase(pending);
    deliverReply(desc, header, data, size);

    if (abandoned) {
        releaseAbandoned(*abandoned);
    }
}

void
VirtIO9PBase::deliverReply(VirtDescriptor *desc, const P9MsgHeader &header,
                           const uint8_t *data, size_t size)
{
    // Find the first output descriptor
    VirtDescriptor *out_desc(desc);
    while (out_desc && !out_desc->isOutgoing())
        out_desc = out_desc->next();
    if (!out_desc)
        panic("sendRMsg: Framing error, no output descriptor.\n");

    P9MsgHeader header_out(htop9(header));
    header_out.len = htop9(sizeof(P9MsgHeader) + size);

    out_desc->chainWrite(0, (uint8_t *)&header_out, sizeof(header_out));
    out_desc->chainWrite(sizeof(header_out), data, size);

    queue.produceDescriptor(desc, sizeof(P9MsgHeader) + size);
    kick();
}

void
VirtIO9PBase::releaseAbandoned(P9Tag tag)
{
    // The server answers a request before the Rflush that ends it, so a
    // request still pending after its flush will never be answered.
    // Return its chain empty: a zero used length tells the guest that
    // no reply was written, and the guest has already given it up.
    const auto pending(pendingTransactions.find(tag));
    if (pending == pendingTransactions.end()) {
        return;
    }

    DPRINTF(VIO9P, "Releasing request %d, flushed by the guest\n", tag);
    queue.produceDescriptor(pending->second, 0);
    pendingTransactions.erase(pending);
    kick();
}

DrainState
VirtIO9PBase::drain()
{
    if (!flushOnDrain()) {
        return DrainState::Drained;
    }

    // One deadline bounds the whole drain: a server that has not taken
    // the flushes and answered everything within drainTimeout is
    // stuck, and gem5 exits.
    const Deadline deadline(std::chrono::steady_clock::now() + drainTimeout);
    flushRequests(deadline);

    DPRINTF(VIO9P,
            "Drain: %d requests and %d flushes at the server, "
            "%d requests held\n",
            pendingTransactions.size(), drainFlushes.size(),
            heldRequests.size());

    // Wait here instead of reporting Draining. The answers come from
    // the host, not from simulated events, and once the rest of the
    // system has drained no event may be left to keep simulated time
    // from running ahead of them, to MaxTick if the queue empties. The
    // server answers each flush promptly, so the wait is short, and
    // the drain takes no simulated time.
    while (!pendingTransactions.empty() || !drainFlushes.empty()) {
        awaitReply(deadline);
    }

    DPRINTF(VIO9P, "Drain: done, %d requests held\n", heldRequests.size());
    return DrainState::Drained;
}

void
VirtIO9PBase::flushRequests(Deadline deadline)
{
    // A request the guest is flushing itself is left to that flush: the
    // guest may already have given it up, so it must never be sent
    // again. The guest's Tflush ends when the request does.
    std::set<P9Tag> guest_flushed;
    for (const auto &[tag, desc] : pendingTransactions) {
        if (requestHeader(desc).type == P9_TFLUSH) {
            guest_flushed.insert(flushedTag(desc));
        }
    }

    // Collect first: a backend may answer from within recvTMsg().
    std::vector<P9Tag> to_flush;
    for (const auto &[tag, desc] : pendingTransactions) {
        if (requestHeader(desc).type != P9_TFLUSH &&
            !guest_flushed.count(tag) && !isDrainFlushed(tag)) {
            to_flush.push_back(tag);
        }
    }

    for (const P9Tag tag : to_flush) {
        sendFlush(tag, deadline);
    }
}

void
VirtIO9PBase::sendFlush(P9Tag oldtag, Deadline deadline)
{
    P9MsgHeader header;
    header.len = sizeof(header) + sizeof(oldtag);
    header.type = P9_TFLUSH;
    header.tag = freeTag();
    drainFlushes[header.tag] = oldtag;

    DPRINTF(VIO9P, "Drain: flushing request %d with tag %d\n", oldtag,
            header.tag);

    const P9Tag oldtag_p9(htop9(oldtag));
    recvTMsg(header, (const uint8_t *)&oldtag_p9, sizeof(oldtag_p9), deadline);
}

void
VirtIO9PBase::serverFailed(const std::string &why) const
{
    std::string outstanding;
    for (const auto &[tag, desc] : pendingTransactions) {
        outstanding += csprintf(", request %d", tag);
    }
    for (const auto &[tag, oldtag] : drainFlushes) {
        outstanding += csprintf(", flush %d of request %d", tag, oldtag);
    }
    fatal("%s: %s%s. Outstanding at the server: %s", name(),
          drainState() == DrainState::Draining ? "cannot drain: " : "", why,
          outstanding.empty() ? "none" : outstanding.substr(2));
}

bool
VirtIO9PBase::isDrainFlushed(P9Tag tag) const
{
    return std::any_of(
        drainFlushes.begin(), drainFlushes.end(),
        [tag](const auto &flush) { return flush.second == tag; });
}

P9Tag
VirtIO9PBase::freeTag() const
{
    // A tag the guest has posted but the device has not taken may
    // collide with this one. That is harmless: the drain ends only once
    // every flush is answered, before the device takes the guest's
    // request.
    for (int tag = P9_NOTAG - 1; tag >= 0; --tag) {
        if (!pendingTransactions.count(tag) && !heldRequests.count(tag) &&
            !drainFlushes.count(tag)) {
            return tag;
        }
    }
    panic("%s: no free 9p tag for a flush", name());
}

void
VirtIO9PBase::holdRequest(P9Tag tag)
{
    const auto pending(pendingTransactions.find(tag));
    if (pending == pendingTransactions.end()) {
        return;
    }

    DPRINTF(VIO9P, "Drain: holding request %d\n", tag);
    heldRequests[tag] = pending->second->index();
    pendingTransactions.erase(pending);
}

void
VirtIO9PBase::drainResume()
{
    // Send the held requests again before taking new ones. After a
    // restore their chains have not been read yet, so read each from
    // guest memory first.
    const auto held(std::move(heldRequests));
    heldRequests.clear();
    for (const auto &[tag, index] : held) {
        VirtDescriptor *desc(queue.getDescriptor(index));
        desc->updateChain();
        DPRINTF(VIO9P, "Resending request %d\n", tag);
        forwardRequest(desc);
    }

    // Take what the guest posted while the drain held the ring. The
    // guest will not notify again for it. A queue the guest has not set
    // up has no ring to read.
    if (queue.getAddress() != 0) {
        queue.onNotify();
    }
}

void
VirtIO9PBase::serialize(CheckpointOut &cp) const
{
    if (flushOnDrain()) {
        panic_if(!pendingTransactions.empty() || !drainFlushes.empty(),
                 "%s: serialized with requests at the server", name());

        std::vector<P9Tag> held_tags;
        std::vector<VirtDescriptor::Index> held_descs;
        for (const auto &[tag, index] : heldRequests) {
            held_tags.push_back(tag);
            held_descs.push_back(index);
        }
        SERIALIZE_CONTAINER(held_tags);
        SERIALIZE_CONTAINER(held_descs);
    }

    VirtIODeviceBase::serialize(cp);
}

void
VirtIO9PBase::unserialize(CheckpointIn &cp)
{
    if (flushOnDrain()) {
        std::vector<P9Tag> held_tags;
        std::vector<VirtDescriptor::Index> held_descs;
        UNSERIALIZE_CONTAINER(held_tags);
        UNSERIALIZE_CONTAINER(held_descs);
        fatal_if(held_tags.size() != held_descs.size(),
                 "%s: checkpoint holds %d request tags but %d descriptors",
                 name(), held_tags.size(), held_descs.size());

        heldRequests.clear();
        for (size_t i = 0; i < held_tags.size(); ++i) {
            fatal_if(held_descs[i] >= queue.getSize(),
                     "%s: checkpoint holds request %d at descriptor %d, "
                     "past the queue's %d",
                     name(), held_tags[i], held_descs[i], queue.getSize());
            heldRequests[held_tags[i]] = held_descs[i];
        }
    }

    VirtIODeviceBase::unserialize(cp);
}

void
VirtIO9PBase::dumpMsg(const P9MsgHeader &header, const uint8_t *data, size_t size)
{
#ifndef NDEBUG
    if (!debug::VIO9P)
        return;

    const P9MsgInfoMap::const_iterator it_msg(p9_msg_info.find(header.type));
    if (it_msg != p9_msg_info.cend()) {
        const P9MsgInfo &info(it_msg->second);
        DPRINTF(VIO9P, "P9Msg[len = %i, type = %s (%i), tag = %i]\n",
                header.len, info.name, header.type, header.tag);
    } else {
        DPRINTF(VIO9P, "P9Msg[len = %i, type = Unknown (%i), tag = %i]\n",
                header.len, header.type, header.tag);
    }
    DDUMP(VIO9PData, data, size);
#endif
}


VirtIO9PProxy::VirtIO9PProxy(const Params &params)
  : VirtIO9PBase(params), deviceUsed(false)
{
}

VirtIO9PProxy::~VirtIO9PProxy()
{
}


void
VirtIO9PProxy::serialize(CheckpointOut &cp) const
{
    if (deviceUsed) {
        warn("Serializing VirtIO9Base device after device has been used. It is "
             "likely that state will be lost, and that the device will cease "
             "to work!");
    }
    SERIALIZE_SCALAR(deviceUsed);

    VirtIO9PBase::serialize(cp);
}

void
VirtIO9PProxy::unserialize(CheckpointIn &cp)
{
    UNSERIALIZE_SCALAR(deviceUsed);

    if (deviceUsed) {
        warn("Unserializing VirtIO9Base device after device has been used. It is "
             "likely that state has been lost, and that the device will cease "
             "to work!");
    }
    VirtIO9PBase::unserialize(cp);
}

void
VirtIO9PProxy::recvTMsg(const P9MsgHeader &header, const uint8_t *data,
                        size_t size, std::optional<Deadline> deadline)
{
    deviceUsed = true;
    const size_t buf_size = sizeof(header) + size;
    panic_if(buf_size != header.len,
            "header.len (%d) != header size (%d) + payload size (%d)!\n",
                buf_size, sizeof(header), size);
    // While technically not needed, we send the packet as one
    // contiguous segment to make some packet dissectors happy.
    auto buf = static_cast<uint8_t*>(malloc(buf_size));
    P9MsgHeader header_out(htop9(header));
    memcpy(buf, &header_out, sizeof(header_out));
    memcpy(buf + sizeof(header_out), data, size);
    writeAll(buf, buf_size, deadline);
    free(buf);
}

void
VirtIO9PProxy::serverDataReady(int fd)
{
    pollfd pfd{fd, POLLIN, 0};
    do {
        readReply(std::nullopt);
    } while (poll(&pfd, 1, 0) > 0 && (pfd.revents & POLLIN));
}

void
VirtIO9PProxy::awaitReply(Deadline deadline)
{
    readReply(deadline);
}

void
VirtIO9PProxy::readReply(std::optional<Deadline> deadline)
{
    P9MsgHeader header;
    readAll((uint8_t *)&header, sizeof(header), deadline);
    header = p9toh(header);

    const ssize_t payload_len = header.len - sizeof(header);
    if (payload_len < 0)
        panic("Payload length is negative!\n");
    auto data = std::make_unique<uint8_t[]>(payload_len);
    readAll(data.get(), payload_len, deadline);

    sendRMsg(header, data.get(), payload_len);
}

bool
VirtIO9PProxy::waitFor(int fd, short events, std::optional<Deadline> deadline)
{
    // A signal can end the poll early, so poll again for the time left.
    using std::chrono::milliseconds;
    pollfd pfd{fd, events, 0};
    while (true) {
        int timeout_ms(-1);
        if (deadline) {
            const milliseconds left(std::chrono::ceil<milliseconds>(
                *deadline - std::chrono::steady_clock::now()));
            timeout_ms = std::clamp<milliseconds::rep>(
                left.count(), 0, std::numeric_limits<int>::max());
        }
        const int ready(poll(&pfd, 1, timeout_ms));
        const int poll_errno(errno);
        if (ready > 0) {
            return true;
        }
        if (ready < 0 && poll_errno != EINTR) {
            serverFailed(csprintf("polling the server failed: %s",
                                  std::strerror(poll_errno)));
        }
        if (ready == 0 && deadline &&
            std::chrono::steady_clock::now() >= *deadline) {
            return false;
        }
    }
}

void
VirtIO9PProxy::readAll(uint8_t *data, size_t len,
                       std::optional<Deadline> deadline)
{
    while (len) {
        // Wait in poll(), not in read(): a server that stops partway
        // through a reply would block a read forever.
        if (deadline && !waitFor(replyFd(), POLLIN, deadline)) {
            serverFailed(csprintf("the server did not answer within "
                                  "drainTimeout (%d s)",
                                  drainTimeout.count()));
        }
        const ssize_t ret(read(data, len));
        if (ret == -EAGAIN || ret == -EINTR) {
            continue;
        }
        if (ret == 0) {
            serverFailed("the server closed the connection");
        }
        if (ret < 0) {
            serverFailed(csprintf("reading from the server failed: %s",
                                  std::strerror(-ret)));
        }

        len -= ret;
        data += ret;
    }
}

void
VirtIO9PProxy::writeAll(const uint8_t *data, size_t len,
                        std::optional<Deadline> deadline)
{
    while (len) {
        const ssize_t ret(write(data, len));
        if (ret == -EAGAIN) {
            if (!waitFor(requestFd(), POLLOUT, deadline)) {
                serverFailed(csprintf("the server did not take a request "
                                      "within drainTimeout (%d s)",
                                      drainTimeout.count()));
            }
            continue;
        }
        if (ret == -EINTR) {
            continue;
        }
        if (ret < 0) {
            serverFailed(csprintf("writing to the server failed: %s",
                                  std::strerror(-ret)));
        }

        len -= ret;
        data += ret;
    }
}



VirtIO9PDiod::VirtIO9PDiod(const Params &params)
    : VirtIO9PProxy(params),
      fd_to_diod(-1), fd_from_diod(-1), diod_pid(-1)
{
    // Register an exit callback so we can kill the diod process
    registerExitCallback([this]() { terminateDiod(); });
}

VirtIO9PDiod::~VirtIO9PDiod()
{
}

void
VirtIO9PDiod::startup()
{
    startDiod();
    dataEvent.reset(new DiodDataEvent(*this, fd_from_diod, POLLIN));
    pollQueue.schedule(dataEvent.get());
}

void
VirtIO9PDiod::startDiod()
{
    const Params &p = dynamic_cast<const Params &>(params());
    int pipe_rfd[2];
    int pipe_wfd[2];

    DPRINTF(VIO9P, "Using diod at %s.\n", p.diod);

    panic_if(pipe(pipe_rfd) == -1, "Failed to create DIOD read pipe: %s",
            strerror(errno));
    panic_if(pipe(pipe_wfd) == -1, "Failed to create DIOD write pipe: %s",
            strerror(errno));

    fd_to_diod = pipe_rfd[1];
    fd_from_diod = pipe_wfd[0];

    // Create Unix domain socket
    int socket_id = socket(AF_UNIX, SOCK_STREAM, 0);
    panic_if(socket_id == -1, "Socket creation failed %i", errno);

    // Bind the socket to a path which will not be read
    struct sockaddr_un socket_address;
    memset(&socket_address, 0, sizeof(socket_address));
    socket_address.sun_family = AF_UNIX;

    const std::string socket_path = simout.resolve(p.socketPath);
    fatal_if(!OutputDirectory::isAbsolute(socket_path), "Please make the"
             " output directory an absolute path, else diod will fail!");

    // Prevent overflow in strcpy
    fatal_if(sizeof(socket_address.sun_path) <= socket_path.length(),
             "Incorrect length of socket path");
    strncpy(socket_address.sun_path, socket_path.c_str(),
            sizeof(socket_address.sun_path) - 1);
    panic_if(bind(socket_id, (struct sockaddr*)&socket_address,
                sizeof(socket_address)) == -1,
            "Socket binding to %i failed - most likely the output dir "
            "and hence unused socket already exists.", socket_id);

    diod_pid = fork();
    panic_if(diod_pid == -1, "Fork failed: %s", strerror(errno));

    if (diod_pid == 0) {
        // Create the socket which will later by used by the diod process
        close(STDIN_FILENO);
        close(pipe_rfd[1]);
        close(pipe_wfd[0]);

        auto diod_rfd_s = std::to_string(pipe_rfd[0]);
        auto diod_wfd_s = std::to_string(pipe_wfd[1]);

        // Start diod
        execlp(p.diod.c_str(), p.diod.c_str(),
               "-d", debug::VIO9P ? "1" : "0", // show debug output
               "-f", // start in foreground
               "-r", diod_rfd_s.c_str(), // setup read FD
               "-w", diod_wfd_s.c_str(), // setup write FD
               "-e", p.root.c_str(), // path to export
               "-n", // disable security
               "-S", // squash all users
               "-l", socket_path.c_str(), // pass the socket
               nullptr);
        panic("Failed to execute diod to %s: %s", socket_path,
                strerror(errno));
    } else {
        close(pipe_rfd[0]);
        close(pipe_wfd[1]);
        inform("Started diod with PID %u, you might need to manually kill "
                "diod if gem5 crashes", diod_pid);
    }
}

ssize_t
VirtIO9PDiod::read(uint8_t *data, size_t len)
{
    assert(fd_from_diod != -1);
    const int ret(::read(fd_from_diod, (void *)data, len));
    return ret < 0 ? -errno : ret;
}

ssize_t
VirtIO9PDiod::write(const uint8_t *data, size_t len)
{
    assert(fd_to_diod != -1);
    const int ret(::write(fd_to_diod, (const void *)data, len));
    return ret < 0 ? -errno : ret;
}

void
VirtIO9PDiod::DiodDataEvent::process(int revent)
{
    parent.serverDataReady(pfd.fd);
}

void
VirtIO9PDiod::terminateDiod()
{
    assert(diod_pid != -1);

    DPRINTF(VIO9P, "Trying to kill diod at pid %u \n", diod_pid);

    if (kill(diod_pid, SIGTERM) != 0) {
        perror("Killing diod process");
        warn("Failed to kill diod using SIGTERM");
        return;
    }

    // Check if kill worked
    for (unsigned i = 0; i < 5; i++) {
        int wait_return = waitpid(diod_pid, NULL, WNOHANG);
        if (wait_return == diod_pid) {
            // Managed to kill diod
            return;
        } else if (wait_return == 0) {
            // Diod is not killed so sleep and try again
            usleep(500);
        } else {
            // Failed in waitpid
            perror("Waitpid");
            warn("Failed in waitpid");
        }
    }

    // Try again to kill diod with sigkill
    inform("Trying to kill diod with SIGKILL as SIGTERM failed \n");
    if (kill(diod_pid, SIGKILL) != 0) {
        perror("Killing diod process");
        warn("Failed to kill diod using SIGKILL");
    } else {
        // Managed to kill diod
        return;
    }
}


VirtIO9PSocket::VirtIO9PSocket(const Params &params)
    : VirtIO9PProxy(params), fdSocket(-1)
{
}

VirtIO9PSocket::~VirtIO9PSocket()
{
}

void
VirtIO9PSocket::startup()
{
    connectSocket();
    dataEvent.reset(new SocketDataEvent(*this, fdSocket, POLLIN));
    pollQueue.schedule(dataEvent.get());
}

void
VirtIO9PSocket::connectSocket()
{
    const Params &p = dynamic_cast<const Params &>(params());

    int ret;
    struct addrinfo hints, *result;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = 0;
    hints.ai_protocol = 0;

    if ((ret = getaddrinfo(p.server.c_str(), p.port.c_str(),
                           &hints, &result)) != 0)
        panic("getaddrinfo: %s\n", gai_strerror(ret));

    DPRINTF(VIO9P, "Connecting to 9p server '%s'.\n", p.server);
    for (struct addrinfo *rp = result; rp; rp = rp->ai_next) {
        fdSocket = socket(rp->ai_family, rp->ai_socktype,
                     rp->ai_protocol);
        if (fdSocket == -1) {
            continue;
        } else if (connect(fdSocket, rp->ai_addr, rp->ai_addrlen) != -1) {
            break;
        } else {
            close(fdSocket);
            fdSocket = -1;
        }
    }

    freeaddrinfo(result);

    if (fdSocket == -1)
        panic("Failed to connect to 9p server (%s:%s)", p.server, p.port);
}

void
VirtIO9PSocket::socketDisconnect()
{
    panic("9P Socket disconnected!\n");
}

ssize_t
VirtIO9PSocket::read(uint8_t *data, size_t len)
{
    assert(fdSocket != -1);
    int ret;

    ret = ::recv(fdSocket, (void *)data, len, 0);
    if (ret == 0)
        socketDisconnect();

    return ret < 0 ? -errno : ret;
}

ssize_t
VirtIO9PSocket::write(const uint8_t *data, size_t len)
{
    assert(fdSocket != -1);
    int ret(::send(fdSocket, (const void *)data, len, 0));
    return ret < 0 ? -errno : ret;
}

void
VirtIO9PSocket::SocketDataEvent::process(int revent)
{
    parent.serverDataReady(pfd.fd);
}

} // namespace gem5
