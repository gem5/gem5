/*
 * Copyright (c) 2021,2026 Arm Limited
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
 * Copyright (c) 2020 Inria
 * Copyright (c) 1999-2008 Mark D. Hill and David A. Wood
 * Copyright (c) 2025 Google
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

/*
 * The actual modelled switch. It use the perfect switch and a
 * Throttle object to control and bandwidth and timing *only for the
 * output port*. So here we have un-realistic modelling, since the
 * order of PerfectSwitch and Throttle objects get woke up affect the
 * message timing. A more accurate model would be having two set of
 * system states, one for this cycle, one for next cycle. And on the
 * cycle boundary swap the two set of states.
 */

#ifndef __MEM_RUBY_NETWORK_SIMPLE_SWITCH_HH__
#define __MEM_RUBY_NETWORK_SIMPLE_SWITCH_HH__

#include <iostream>
#include <list>
#include <vector>

#include "mem/packet.hh"
#include "mem/ruby/common/TypeDefines.hh"
#include "mem/ruby/network/BasicRouter.hh"
#include "mem/ruby/network/simple/PerfectSwitch.hh"
#include "mem/ruby/network/simple/Throttle.hh"
#include "mem/ruby/network/simple/routing/BaseRoutingUnit.hh"
#include "mem/ruby/protocol/MessageSizeType.hh"
#include "params/Switch.hh"

namespace gem5
{

namespace ruby
{

class MessageBuffer;
class NetDest;
class SimpleNetwork;
class SimpleExtLink;
class SimpleIntLink;

class Switch : public BasicRouter
{
  public:

    // Makes sure throttle sends messages to the links after the switch is
    // done forwarding the messages in the same cycle
    static constexpr Event::Priority PERFECTSWITCH_EV_PRI = Event::Default_Pri;
    static constexpr Event::Priority THROTTLE_EV_PRI = Event::Default_Pri + 1;

    typedef SwitchParams Params;
    Switch(const Params &p);
    ~Switch() = default;
    void init();

    typedef std::vector<MessageBuffer *> VNetBuffers;

    void addIntInPort(SimpleIntLink *link, PortDirection dst_inport = "");
    void addExtInPort(SimpleExtLink *link,
                      const std::vector<MessageBuffer *> &ext_buffers,
                      PortDirection dst_inport = "");
    void addIntOutPort(SimpleIntLink *link, const NetDest &routing_table_entry,
                       PortDirection dst_inport = "",
                       PortDirection src_outport = "");
    void addExtOutPort(SimpleExtLink *link,
                       const std::vector<MessageBuffer *> &ext_buffers,
                       const NetDest &routing_table_entry,
                       PortDirection dst_inport = "",
                       PortDirection src_outport = "");

    void addOutPort(std::string link_name,
                    const std::vector<MessageBuffer *> &flat_out_buffers,
                    const std::vector<MessageBuffer *> &flat_port_buffers,
                    const NetDest &routing_table_entry, Cycles link_latency,
                    int link_weight, int link_bandwidth_multiplier,
                    const std::vector<int> &physical_vnets_channels,
                    const std::vector<int> &physical_vnets_bandwidth,
                    bool shared_channel, bool is_external,
                    PortDirection dst_inport, PortDirection src_outport);

    const statistics::Formula & getMsgCount(unsigned int type) const
    { return *(switchStats.m_msg_counts[type]); }

    void print(std::ostream& out) const;
    void init_net_ptr(SimpleNetwork* net_ptr) { m_network_ptr = net_ptr; }
    SimpleNetwork* getNetPtr() const { return m_network_ptr; }

    BaseRoutingUnit& getRoutingUnit() { return m_routing_unit; }

  private:
    // Private copy constructor and assignment operator
    Switch(const Switch& obj);
    Switch& operator=(const Switch& obj);

    PerfectSwitch perfectSwitch;
    SimpleNetwork* m_network_ptr;
    std::list<Throttle> throttles;

    const Cycles m_int_routing_latency;
    const Cycles m_ext_routing_latency;

    BaseRoutingUnit &m_routing_unit;

  public:
    struct SwitchStats : public statistics::Group
    {
      private:
        Switch *parent;

      public:
        SwitchStats(Switch *parent);
        void regStats() override; // Need to override as throttles creates late

        // Statistical variables
        statistics::Formula percent_links_utilized;
        std::vector<statistics::Formula *> m_msg_counts;
        std::vector<statistics::Formula *> m_msg_bytes;
    } switchStats;

    void profFrontEndRdy(Message *msg, MessageBuffer *src_link, int vnet);
    void profFrontEndRdyClone(Message *msg, MessageBuffer *src_link, int vnet,
                              Message *clone_from_msg);
    void profFrontEndFwd(Message *msg, int vnet);
    void profBackEndRdy(Message *msg, int vnet);
    void profBackEndFwd(Message *msg, MessageBuffer *dest_link, int vnet);
    void profBackEndFwdExt(Message *msg, MessageBuffer *dest_link, int vnet);
};

inline std::ostream&
operator<<(std::ostream& out, const Switch& obj)
{
    obj.print(out);
    out << std::flush;
    return out;
}

} // namespace ruby
} // namespace gem5

#endif // __MEM_RUBY_NETWORK_SIMPLE_SWITCH_HH__
