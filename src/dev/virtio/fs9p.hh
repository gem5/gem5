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

#ifndef __DEV_VIRTIO_FS9P_HH__
#define __DEV_VIRTIO_FS9P_HH__

#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "base/compiler.hh"
#include "base/pollevent.hh"
#include "dev/virtio/base.hh"

namespace gem5
{

struct VirtIO9PBaseParams;

typedef uint8_t P9MsgType;
typedef uint16_t P9Tag;

struct GEM5_PACKED P9MsgHeader
{
    /** Length including header */
    uint32_t len;
    /** Message type */
    P9MsgType type;
    /** Message tag */
    P9Tag tag;
};

/** Convert p9 byte order (LE) to host byte order */
template <typename T> inline T
p9toh(T v) { return letoh(v); }

/** Convert host byte order to p9 byte order (LE) */
template <typename T> inline T
htop9(T v) { return htole(v); }

template <> inline P9MsgHeader
p9toh(P9MsgHeader v)
{
    v.len = p9toh(v.len);
    v.type = p9toh(v.type);
    v.tag = p9toh(v.tag);
    return v;
}

template <> inline P9MsgHeader
htop9(P9MsgHeader v)
{
    v.len = htop9(v.len);
    v.type = htop9(v.type);
    v.tag = htop9(v.tag);
    return v;
}

/**
 * This class implements a VirtIO transport layer for the 9p network
 * file system.
 *
 * The 9p VirtIO transport uses the following queues:
 *  -# 9p requests and replies
 *
 * Each 9p request and response is sent in its own descriptor
 * chain. The guest initiates a transaction by packing a T message
 * (see the 9p spec) into the first part of a descriptor chain. After
 * the T message, the guest reserves space for the reply (R message)
 * by including one or more writable descriptors. The server replies
 * by writing an R message into the writable descriptors and putting
 * the chain in the used ring (VirtQueue::produceDescriptor()).
 *
 * @see https://github.com/rustyrussell/virtio-spec
 * @see https://github.com/ericvh/9p-rfc
 * @see https://code.google.com/p/diod/wiki/protocol
 */
class VirtIO9PBase : public VirtIODeviceBase
{
  public:
    typedef VirtIO9PBaseParams Params;
    VirtIO9PBase(const Params &params);
    virtual ~VirtIO9PBase();

    void readConfig(PacketPtr pkt, Addr cfgOffset) override;

    /** @{
     * @name Draining and checkpointing
     *
     * A drain stops taking requests from the ring. If the backend can
     * flush (flushOnDrain()), it also sends the server a Tflush for
     * every request still there and waits, inside drain(), until each
     * flush is answered. A request the server finished is answered to
     * the guest as usual. A request that never ran, or that
     * the flush interrupted before it had any effect, is held instead:
     * drainResume() sends it again, after a restore if need be, so the
     * guest never sees the drain. Without a flushing backend a drain
     * completes at once, and requests at the server do not survive a
     * checkpoint.
     */
    DrainState drain() override;
    void drainResume() override;
    void serialize(CheckpointOut &cp) const override;
    void unserialize(CheckpointIn &cp) override;
    /** @} */

  protected:
    /**
     * VirtIO 9p configuration structure
     *
     * @note The fields in this structure depend on the features
     * exposed to the guest.
     */
    struct GEM5_PACKED Config
    {
        uint16_t len;
        char tag[];
    };

    /** Currently active configuration (host byte order) */
    std::unique_ptr<Config, void(*)(void *p)> config =
        {nullptr, [](void *p){ operator delete(p); }};

    /** VirtIO device ID */
    static const DeviceId ID_9P = 0x09;

    /** @{
     * @name Feature bits
     */
    /** Device provides a name of the resource in its configuration */
    static const FeatureBits F_MOUNT_TAG = 0x01;
    /** @} */

  protected:
    /**
     * Virtqueue for 9p requests
     */
    class FSQueue : public VirtQueue
    {
      public:
        FSQueue(PortProxy &proxy, ByteOrder bo,
                uint16_t size, VirtIO9PBase &_parent)
            : VirtQueue(proxy, bo, size), parent(_parent) {}
        virtual ~FSQueue() {}

        /** Take new requests, unless a drain holds them in the ring */
        void onNotify() override;
        void onNotifyDescriptor(VirtDescriptor *desc) override;

        std::string name() const { return parent.name() + ".queue"; }

      protected:
        VirtIO9PBase &parent;
    };

    FSQueue queue;

  protected:
    /** A host-time limit on waiting for the server */
    using Deadline = std::chrono::steady_clock::time_point;

    /**
     * Handle incoming 9p RPC message.
     *
     * The backend passes the message to its server, waiting for the
     * server to take it no later than deadline, if one is given;
     * drain() gives one for its flushes. If the deadline passes first,
     * or the connection fails, the backend exits through serverFailed().
     *
     * @param header 9p message header.
     * @param data Pointer to data in message.
     * @param size Size of data (excluding header)
     * @param deadline When to stop waiting for the server, if ever.
     */
    virtual void recvTMsg(const P9MsgHeader &header, const uint8_t *data,
                          size_t size, std::optional<Deadline> deadline) = 0;
    /**
     * Handle a 9p RPC message reply from the backend.
     *
     * A reply to a guest request goes to the guest, unless a drain
     * flush interrupted the request before it had any effect; then the
     * request is held for drainResume(). A reply to the device's own
     * Tflush is consumed here.
     *
     * @param header 9p message header.
     * @param data Pointer to data in message.
     * @param size Size of data (excluding header)
     */
    void sendRMsg(const P9MsgHeader &header, const uint8_t *data, size_t size);

    /**
     * Whether drain() may flush the requests the server has not yet
     * answered.
     *
     * A backend may only say yes if its server answers a flushed
     * request before the Rflush that ends it, answers a queued request
     * it drops with the Rflush alone, and interrupts a blocked request
     * so that it fails with EINTR and no effect. The device relies on
     * all three to tell which flushed requests it may send again, and
     * on the third also to keep the wait in drain() short.
     */
    virtual bool
    flushOnDrain() const
    {
        return false;
    }

    /**
     * Pass the server's next reply to sendRMsg(), waiting for it no
     * later than deadline. drain() calls it, when flushOnDrain() is
     * true, until nothing is left at the server. If the deadline passes
     * first, or the connection fails, it exits through serverFailed().
     */
    virtual void awaitReply(Deadline deadline) = 0;

    /**
     * Exit because the connection to the server failed; why says how.
     * The message names the requests and flushes still at the server,
     * and says whether a drain was under way. The device cannot learn
     * whether those requests took effect, so it can neither answer the
     * guest nor send them again after a checkpoint.
     */
    [[noreturn]] void serverFailed(const std::string &why) const;

    /** How long drain() waits on the server, in host time */
    const std::chrono::seconds drainTimeout;

    /**
     * Dump a 9p RPC message on the debug output
     *
     * @param header 9p message header.
     * @param data Pointer to data in message.
     * @param size Size of data (excluding header)
     */
    void dumpMsg(const P9MsgHeader &header, const uint8_t *data, size_t size);

  private:
    /** Read the request in desc and pass it to the backend */
    void forwardRequest(VirtDescriptor *desc);
    /** Write a reply into the request's chain and return it to the guest */
    void deliverReply(VirtDescriptor *desc, const P9MsgHeader &header,
                      const uint8_t *data, size_t size);
    /** Return a request the guest flushed, which gets no reply */
    void releaseAbandoned(P9Tag tag);

    /**
     * Send the server a Tflush for each request a drain may abandon,
     * waiting for the server to take them no later than deadline.
     */
    void flushRequests(Deadline deadline);
    /** Send the server a Tflush for the request oldtag, by deadline */
    void sendFlush(P9Tag oldtag, Deadline deadline);
    /** Whether a drain flush is outstanding for the request tag */
    bool isDrainFlushed(P9Tag tag) const;
    /** A tag no request, held request or flush is using */
    P9Tag freeTag() const;
    /** Move a pending request, if still pending, to the held set */
    void holdRequest(P9Tag tag);

    /**
     * Map between 9p transaction tags and descriptors where they
     * appeared.
     *
     * When handling asynchronous requests, we need to ensure that
     * replies are posted in the same descriptor as queries. The 9p
     * RPC protocol uses the tag field in the header to match requests
     * and replies, which we use here to find the relevant descriptor.
     */
    std::map<P9Tag, VirtDescriptor *> pendingTransactions;

    /** The device's outstanding drain flushes: flush tag to flushed tag */
    std::map<P9Tag, P9Tag> drainFlushes;

    /**
     * Requests taken from the ring that a drain left without effect at
     * the server: tag to the index of the chain's first descriptor.
     * drainResume() sends them again.
     */
    std::map<P9Tag, VirtDescriptor::Index> heldRequests;
};

struct VirtIO9PProxyParams;

/**
 * VirtIO 9p proxy base class.
 *
 * This base class provides basic functionality shared by different 9p
 * proxy implementations.
 */
class VirtIO9PProxy : public VirtIO9PBase
{
  public:
    typedef VirtIO9PProxyParams Params;
    VirtIO9PProxy(const Params &params);
    virtual ~VirtIO9PProxy();

    void serialize(CheckpointOut &cp) const override;
    void unserialize(CheckpointIn &cp) override;

  protected:
    void recvTMsg(const P9MsgHeader &header, const uint8_t *data, size_t size,
                  std::optional<Deadline> deadline) override;

    /**
     * Notification of pending data from the server on fd.
     *
     * Reads every reply already queued on fd: SIGIO is not queued, so a
     * single poll event can stand for several replies, and one left
     * unread would wait for the server's next message.
     *
     * @param fd Descriptor the server's replies arrive on.
     */
    void serverDataReady(int fd);

    /** Read the server's next reply, waiting until deadline at most */
    void awaitReply(Deadline deadline) override;

    /** The descriptor the server's replies arrive on */
    virtual int replyFd() const = 0;
    /**
     * The descriptor requests go to the server on. writeAll() can stop
     * waiting at a deadline only if it is nonblocking, so a backend
     * that flushes on drain must make it so.
     */
    virtual int requestFd() const = 0;

    /**
     * Read data from the server behind the proxy.
     *
     * @note This method may return read fewer than len bytes.
     *
     * @param data Memory location to store results in.
     * @param len Maximum length to read.
     * @return Number of bytes read, -errno on failure.
     */
    virtual ssize_t read(uint8_t *data, size_t len) = 0;
    /**
     * Write data to the server behind the proxy.
     *
     * @note This method may return write fewer than len bytes.
     *
     * @param data Pointer to data to write.
     * @param len Maximum length to write.
     * @return Number of bytes written, -errno on failure.
     */
    virtual ssize_t write(const uint8_t *data, size_t len) = 0;

    /**
     * Convenience function that reads exactly len bytes.
     *
     * This method calls read until exactly len number of bytes has
     * been read. A read() call is retried if the underlying syscall
     * was interrupted. With a deadline, it waits for each part of the
     * data only until then. It exits through serverFailed() if the
     * deadline passes, the server closes the connection, or a read
     * fails.
     *
     * @param data Memory location to store results in.
     * @param len Number of bytes to read.
     * @param deadline When to stop waiting, if ever.
     */
    void readAll(uint8_t *data, size_t len, std::optional<Deadline> deadline);
    /**
     * Convenience function that writes exactly len bytes.
     *
     * This method calls write until exactly len number of bytes has
     * been written. A write() call is retried if the underlying
     * syscall was interrupted. While the server can take no more, it
     * waits, until deadline at most if one is given. It exits through
     * serverFailed() if the deadline passes or a write fails.
     *
     * @param data Data to write.
     * @param len Number of bytes to write.
     * @param deadline When to stop waiting, if ever.
     */
    void writeAll(const uint8_t *data, size_t len,
                  std::optional<Deadline> deadline);

    /**
     * Bool to track if the device has been used or not.
     *
     * We need to keep track of if the device has been used as we are
     * unable to checkpoint the device in the event that the device
     * has been mounted in the guest system. This is due to the fact
     * that we do not, and cannot, track the complete state across
     * host and guest.
     */
    bool deviceUsed;

  private:
    /**
     * Read one reply from the server and hand it to sendRMsg(),
     * waiting until deadline at most, if one is given.
     */
    void readReply(std::optional<Deadline> deadline);

    /**
     * Wait until fd is ready for events, or reports an error or a
     * hangup, and return true; return false if deadline, when given,
     * passes first. It exits through serverFailed() if poll() fails.
     */
    bool waitFor(int fd, short events, std::optional<Deadline> deadline);
};

struct VirtIO9PDiodParams;

/**
 * VirtIO 9p proxy that communicates with the diod 9p server using
 * pipes.
 */
class VirtIO9PDiod : public VirtIO9PProxy
{
  public:
    typedef VirtIO9PDiodParams Params;
    VirtIO9PDiod(const Params &params);
    virtual ~VirtIO9PDiod();

    void startup() override;

  protected:
    /**
     * Start diod and setup the communication pipes.
     */
    void startDiod();

    ssize_t read(uint8_t *data, size_t len) override;
    ssize_t write(const uint8_t *data, size_t len) override;

    int
    replyFd() const override
    {
        return fd_from_diod;
    }

    int
    requestFd() const override
    {
        return fd_to_diod;
    }

    /** Kill the diod child process at the end of the simulation */
    void terminateDiod();

  private:
    class DiodDataEvent : public PollEvent
    {
      public:
        DiodDataEvent(VirtIO9PDiod &_parent, int fd, int event)
            : PollEvent(fd, event), parent(_parent) {}

        virtual ~DiodDataEvent() {};

        void process(int revent);

      private:
        VirtIO9PDiod &parent;
    };

    /** fd for data pipe going to diod (write end) */
    int fd_to_diod;
    /** fd for data pipe coming from diod (read end) */
    int fd_from_diod;

    std::unique_ptr<DiodDataEvent> dataEvent;

    /** PID of diod process */
    int diod_pid;
};

struct VirtIO9PSocketParams;

/**
 * VirtIO 9p proxy that communicates with a 9p server over tcp
 * sockets.
 */
class VirtIO9PSocket : public VirtIO9PProxy
{
  public:
    typedef VirtIO9PSocketParams Params;
    VirtIO9PSocket(const Params &params);
    virtual ~VirtIO9PSocket();

    void startup() override;

  protected:
    /**
     * Try to resolve the server name and connect to the 9p server.
     */
    void connectSocket();

    /** 9p server disconnect notification */
    void socketDisconnect();

    ssize_t read(uint8_t *data, size_t len) override;
    ssize_t write(const uint8_t *data, size_t len) override;

    int
    replyFd() const override
    {
        return fdSocket;
    }

    int
    requestFd() const override
    {
        return fdSocket;
    }

  private:
    class SocketDataEvent : public PollEvent
    {
      public:
        SocketDataEvent(VirtIO9PSocket &_parent, int fd, int event)
            : PollEvent(fd, event), parent(_parent) {}

        virtual ~SocketDataEvent() {};

        void process(int revent);

      private:
        VirtIO9PSocket &parent;
    };

    /** Socket connected to the 9p server */
    int fdSocket;

    std::unique_ptr<SocketDataEvent> dataEvent;
};

} // namespace gem5

#endif // __DEV_VIRTIO_FS9P_HH__
