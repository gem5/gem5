/*
 * Copyright (c) 2026 The Regents of the University of California
 * All rights reserved.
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

#include "dev/dma_device.hh"

namespace gem5
{

// The BAR fixture only accesses the PCI configuration registers over PIO.
// Construct an unconnected DMA port without registering a System requestor.
DmaPort::DmaPort(ClockedObject *dev, System *s, std::optional<uint32_t> sid,
                 std::optional<uint32_t> ssid)
    : RequestPort(dev->name() + ".dma"),
      device(dev),
      sys(s),
      requestorId(Request::invldRequestorId),
      sendEvent([] { panic("Unexpected DMA send in BAR test"); }, dev->name()),
      defaultSid(sid),
      defaultSSid(ssid),
      cacheLineSize(64)
{}

bool
DmaPort::recvTimingResp(PacketPtr)
{
    panic("Unexpected DMA response in BAR test");
}

void
DmaPort::recvReqRetry()
{
    panic("Unexpected DMA retry in BAR test");
}

DrainState
DmaPort::drain()
{
    panic("Unexpected DMA drain in BAR test");
}

DmaDevice::DmaDevice(const Params &p)
    : PioDevice(p), dmaPort(this, sys, p.sid, p.ssid)
{}

void
DmaDevice::init()
{
    panic("Unexpected DMA initialization in BAR test");
}

Port &
DmaDevice::getPort(const std::string &name, PortID idx)
{
    return PioDevice::getPort(name, idx);
}

} // namespace gem5
