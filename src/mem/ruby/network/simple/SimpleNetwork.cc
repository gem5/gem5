/*
 * Copyright (c) 2020 Advanced Micro Devices, Inc.
 * Copyright (c) 2019,2021,2026 Arm Limited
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

#include "mem/ruby/network/simple/SimpleNetwork.hh"

#include <cassert>
#include <numeric>

#include "base/cast.hh"
#include "debug/RubyNetwork.hh"
#include "mem/ruby/common/NetDest.hh"
#include "mem/ruby/network/MessageBuffer.hh"
#include "mem/ruby/network/simple/SimpleLink.hh"
#include "mem/ruby/network/simple/Switch.hh"
#include "mem/ruby/network/simple/Throttle.hh"
#include "mem/ruby/profiler/Profiler.hh"

namespace gem5
{

namespace ruby
{

SimpleNetwork::SimpleNetwork(const Params &p)
    : Network(p), m_buffer_size(p.buffer_size),
      m_endpoint_bandwidth(p.endpoint_bandwidth),
      networkStats(this)
{
    // record the routers
    for (std::vector<BasicRouter*>::const_iterator i = p.routers.begin();
         i != p.routers.end(); ++i) {
        auto* s = safe_cast<Switch*>(*i);
        s->init_net_ptr(this);
        auto id = static_cast<size_t>(s->params().router_id);
        m_switches[id] = s;
    }

    const auto &int_channels = p.physical_vnets_int_channels;
    const auto &ext_channels = p.physical_vnets_ext_channels;
    const auto &bandwidth = p.physical_vnets_bandwidth;

    const bool physical_int = !int_channels.empty();
    const bool physical_ext = !ext_channels.empty();
    const int vnets = p.number_of_virtual_networks;

    fatal_if(physical_int && int_channels.size() != vnets,
             "physical_vnets_int_channels must provide a channel count for "
             "all vnets");

    fatal_if(physical_ext && ext_channels.size() != vnets,
             "physical_vnets_ext_channels must provide a channel count for "
             "all vnets");

    fatal_if(
        !bandwidth.empty() && !physical_int && !physical_ext,
        "physical_vnets_bandwidth requires physical_vnets_int_channels or "
        "physical_vnets_ext_channels");

    fatal_if(!bandwidth.empty() && bandwidth.size() != vnets,
             "physical_vnets_bandwidth must provide bandwidth for all vnets");

    if (p.trace_routes) {
        routeProfiler.enable();
        // Register a callback to write the file with all routes
        registerExitCallback([this]() { dumpRoutes(); });
    }
}

void
SimpleNetwork::init()
{
    Network::init();

    // The topology pointer should have already been initialized in
    // the parent class network constructor.
    assert(m_topology_ptr != NULL);
    m_topology_ptr->createLinks(this);
}

namespace
{

std::string
_genRoutingString(const std::vector<NetDest> &routing_table_entry)
{
    std::stringstream ss;
    ss << "{";
    for (unsigned i = 0; i < routing_table_entry.size(); ++i) {
        ss << i << ":" << routing_table_entry[i] << ",";
    }
    ss << "}";
    return ss.str();
}

} // anonymous namespace

// From a switch to an endpoint node
void
SimpleNetwork::makeExtOutLink(SwitchID src, NodeID global_dest,
                              BasicLink* link,
                              std::vector<NetDest>& routing_table_entry)
{
    NodeID local_dest = getLocalNodeID(global_dest);
    assert(local_dest < m_nodes);
    assert(m_switches[src] != NULL);

    SimpleExtLink *simple_link = safe_cast<SimpleExtLink*>(link);

    DPRINTF(RubyNetwork, "makeExtOutLink switch[%d] -> %d:%d rte=%s\n", src,
            global_dest, local_dest, _genRoutingString(routing_table_entry));

    // some destinations don't use all vnets, but Switch requires the size
    // output buffer list to match the number of vnets
    int num_vnets = params().number_of_virtual_networks;
    gem5_assert(num_vnets >= m_fromNetQueues[local_dest].size(),
                "SimpleNetwork::makeExtOutLink");
    m_fromNetQueues[local_dest].resize(num_vnets, nullptr);

    m_switches[src]->addExtOutPort(simple_link, m_fromNetQueues[local_dest],
                                   routing_table_entry[0]);

    // Maitain a global list of buffers (used for functional accesses only)
    m_link_buffers.insert(m_link_buffers.end(),
                          simple_link->m_port_buffers.begin(),
                          simple_link->m_port_buffers.end());
}

// From an endpoint node to a switch
void
SimpleNetwork::makeExtInLink(NodeID global_src, SwitchID dest, BasicLink* link,
                          std::vector<NetDest>& routing_table_entry)
{
    NodeID local_src = getLocalNodeID(global_src);
    assert(local_src < m_nodes);

    SimpleExtLink *simple_link = safe_cast<SimpleExtLink *>(link);

    DPRINTF(RubyNetwork, "makeExtInLink %d:%d -> switch[%d] rte=%s\n",
            global_src, local_src, dest,
            _genRoutingString(routing_table_entry));

    // some destinations don't use all vnets, but Switch requires the size
    // output buffer list to match the number of vnets
    while (m_toNetQueues[local_src].size() <
           params().number_of_virtual_networks) {
        m_toNetQueues[local_src].push_back(nullptr);
    }

    m_switches[dest]->addExtInPort(simple_link, m_toNetQueues[local_src]);

    // Maitain a global list of buffers (used for functional accesses only)
    m_link_buffers.insert(m_link_buffers.end(),
                          simple_link->m_port_buffers.begin(),
                          simple_link->m_port_buffers.end());
}

// From a switch to a switch
void
SimpleNetwork::makeInternalLink(SwitchID src, SwitchID dest, BasicLink* link,
                                std::vector<NetDest>& routing_table_entry,
                                PortDirection src_outport,
                                PortDirection dst_inport)
{
    // Connect it to the two switches
    SimpleIntLink *simple_link = safe_cast<SimpleIntLink*>(link);

    DPRINTF(RubyNetwork,
            "makeInternalLink switch[%d]:%s -> switch[%d]:%s rte=%s\n", src,
            src_outport, dest, dst_inport,
            _genRoutingString(routing_table_entry));

    m_switches[dest]->addIntInPort(simple_link, dst_inport);
    m_switches[src]->addIntOutPort(simple_link, routing_table_entry[0],
                                   dst_inport, src_outport);

    for (auto buffer : simple_link->m_link_buffers) {
        buffer->setIntLink(simple_link);
    }

    // Maitain a global list of buffers (used for functional accesses only)
    m_link_buffers.insert(m_link_buffers.end(),
                          simple_link->m_link_buffers.begin(),
                          simple_link->m_link_buffers.end());
    m_link_buffers.insert(m_link_buffers.end(),
                          simple_link->m_port_buffers.begin(),
                          simple_link->m_port_buffers.end());
}

void
SimpleNetwork::print(std::ostream& out) const
{
    out << "[SimpleNetwork]";
}

/*
 * The simple network has an array of switches. These switches have buffers
 * that need to be accessed for functional reads and writes. Also the links
 * between different switches have buffers that need to be accessed.
 */
bool
SimpleNetwork::functionalRead(Packet *pkt)
{
    for (unsigned int i = 0; i < m_link_buffers.size(); ++i) {
        if (m_link_buffers[i]->functionalRead(pkt)) {
            return true;
        }
    }
    return false;
}

bool
SimpleNetwork::functionalRead(Packet *pkt, WriteMask &mask)
{
    bool read = false;
    for (unsigned int i = 0; i < m_link_buffers.size(); ++i) {
        if (m_link_buffers[i]->functionalRead(pkt, mask)) {
            read = true;
        }
    }
    return read;
}

uint32_t
SimpleNetwork::functionalWrite(Packet *pkt)
{
    uint32_t num_functional_writes = 0;
    for (unsigned int i = 0; i < m_link_buffers.size(); ++i) {
        num_functional_writes += m_link_buffers[i]->functionalWrite(pkt);
    }
    return num_functional_writes;
}

SimpleNetwork::NetworkStats::NetworkStats(SimpleNetwork *parent)
    : statistics::Group(parent), parent(parent)
{
    for (MessageSizeType type = MessageSizeType_FIRST;
         type < MessageSizeType_NUM; ++type) {
        std::string name_count = csprintf(
            "msg_count.%s", MessageSizeType_to_string(MessageSizeType(type)));
        auto msg_count = new statistics::Formula(
            parent, name_count.c_str(), statistics::units::Count::get(),
            "Total messages through network");
        msg_count->flags(statistics::nozero);

        std::string name_bytes = csprintf(
            "msg_byte.%s", MessageSizeType_to_string(MessageSizeType(type)));
        auto msg_bytes = new statistics::Formula(
            parent, name_bytes.c_str(), statistics::units::Byte::get(),
            "Total bytes through network");
        msg_bytes->flags(statistics::nozero);

        m_msg_counts.push_back(msg_count);
        m_msg_bytes.push_back(msg_bytes);
    }
}

void
SimpleNetwork::NetworkStats::regStats()
{
    // Note: Switches are not available at construction time only at regStats
    for (MessageSizeType type = MessageSizeType_FIRST;
         type < MessageSizeType_NUM; ++type) {
        for (auto &it : parent->m_switches) {
            *(m_msg_counts[type]) += sum(it.second->getMsgCount(type));
        }
        *(m_msg_bytes[type]) =
            *(m_msg_counts[type]) *
            statistics::constant(Network::MessageSizeType_to_int(type));
    }

    statistics::Group::regStats();
}

} // namespace ruby
} // namespace gem5
