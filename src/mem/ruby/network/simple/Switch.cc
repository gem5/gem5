/*
 * Copyright (c) 2020 Inria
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

#include "mem/ruby/network/simple/Switch.hh"

#include "base/cprintf.hh"
#include "mem/ruby/network/MessageBuffer.hh"
#include "mem/ruby/network/simple/SimpleLink.hh"
#include "mem/ruby/network/simple/SimpleNetwork.hh"

namespace gem5
{

namespace ruby
{

using stl_helpers::operator<<;

namespace
{

std::vector<int>
effectiveChannels(const std::vector<int> &channels, int num_vnets)
{
    if (channels.empty()) {
        return std::vector<int>(num_vnets, 1);
    }

    assert(channels.size() == num_vnets);
    return channels;
}

} // anonymous namespace

Switch::Switch(const Params &p)
    : BasicRouter(p),
      perfectSwitch(m_id, this, p.virt_nets),
      m_int_routing_latency(p.int_routing_latency),
      m_ext_routing_latency(p.ext_routing_latency),
      m_routing_unit(*(p.routing_unit)),
      switchStats(this)
{}

void
Switch::init()
{
    BasicRouter::init();
    perfectSwitch.init(m_network_ptr);
    m_routing_unit.init_parent(this);
}

void
Switch::addIntInPort(SimpleIntLink *link, PortDirection dst_inport)
{
    int num_vnets = m_network_ptr->params().number_of_virtual_networks;
    const std::vector<int> channels =
        effectiveChannels(link->params().physical_vnets_channels, num_vnets);

    const std::vector<MessageBuffer *> &in = link->m_link_buffers;

    std::vector<VNetBuffers> in_buffs;
    int idx = 0;
    for (int i = 0; i < num_vnets; ++i) {
        in_buffs.emplace_back();
        for (int j = 0; j < channels[i]; ++j) {
            assert(idx < in.size());
            assert(in[idx] != nullptr);
            in_buffs.back().push_back(in[idx]);
            ++idx;
        }
    }
    assert(idx == in.size());

    perfectSwitch.addInPort(in_buffs, dst_inport);
}

void
Switch::addExtInPort(SimpleExtLink *link,
                     const std::vector<MessageBuffer *> &ext_buffers,
                     PortDirection dst_inport)
{
    int num_vnets = m_network_ptr->params().number_of_virtual_networks;
    [[maybe_unused]] const std::vector<int> channels =
        effectiveChannels(link->params().physical_vnets_channels, num_vnets);
    assert(ext_buffers.size() == num_vnets);

    std::vector<VNetBuffers> in_buffs;
    for (int i = 0; i < num_vnets; ++i) {
        in_buffs.emplace_back();
        if (ext_buffers[i] != nullptr) {
            in_buffs.back().push_back(ext_buffers[i]);
        }
    }

    perfectSwitch.addInPort(in_buffs, dst_inport);
}

void
Switch::addIntOutPort(SimpleIntLink *link, const NetDest &routing_table_entry,
                      PortDirection dst_inport, PortDirection src_outport)
{
    int num_vnets = m_network_ptr->params().number_of_virtual_networks;
    const std::vector<int> channels =
        effectiveChannels(link->params().physical_vnets_channels, num_vnets);
    std::vector<int> bw = m_network_ptr->params().physical_vnets_bandwidth;
    bw.resize(channels.size(), link->m_bw_multiplier);

    const bool shared_channel =
        m_network_ptr->params().physical_vnets_int_channels.empty();
    assert(link->m_link_buffers.size() == link->m_port_buffers.size());
    addOutPort(link->name(), link->m_link_buffers, link->m_port_buffers,
               routing_table_entry, link->m_latency, link->m_weight,
               link->m_bw_multiplier, channels, bw, shared_channel, false,
               dst_inport, src_outport);
}

void
Switch::addExtOutPort(SimpleExtLink *link,
                      const std::vector<MessageBuffer *> &ext_buffers,
                      const NetDest &routing_table_entry,
                      PortDirection dst_inport, PortDirection src_outport)
{
    int num_vnets = m_network_ptr->params().number_of_virtual_networks;
    const std::vector<int> orig_channels =
        effectiveChannels(link->params().physical_vnets_channels, num_vnets);
    const bool shared_channel =
        m_network_ptr->params().physical_vnets_ext_channels.empty();
    std::vector<int> orig_bw =
        m_network_ptr->params().physical_vnets_bandwidth;
    orig_bw.resize(orig_channels.size(), link->m_bw_multiplier);

    // since the external links always have single buffer per vnet,
    // force the number of channels to 1 and increment the bw accordingly
    std::vector<int> new_channels;
    std::vector<int> new_bw;
    for (int i = 0; i < orig_channels.size(); ++i) {
        new_channels.push_back(1);
        new_bw.push_back(orig_bw[i] * orig_channels[i]);
    }

    assert(ext_buffers.size() == link->m_port_buffers.size());

    addOutPort(link->name(), ext_buffers, link->m_port_buffers,
               routing_table_entry, link->m_latency, link->m_weight,
               link->m_bw_multiplier, new_channels, new_bw, shared_channel,
               true, dst_inport, src_outport);
}

void
Switch::addOutPort(std::string link_name,
                   const std::vector<MessageBuffer *> &flat_out_buffers,
                   const std::vector<MessageBuffer *> &flat_port_buffers,
                   const NetDest &routing_table_entry, Cycles link_latency,
                   int link_weight, int link_bandwidth_multiplier,
                   const std::vector<int> &physical_vnets_channels,
                   const std::vector<int> &physical_vnets_bandwidth,
                   bool shared_channel, bool is_external,
                   PortDirection dst_inport, PortDirection src_outport)
{
    int num_vnets = m_network_ptr->params().number_of_virtual_networks;
    assert(num_vnets > 0);
    assert(num_vnets == physical_vnets_channels.size());
    assert(num_vnets == physical_vnets_bandwidth.size());

    std::vector<VNetBuffers> out_buffers;
    std::vector<VNetBuffers> port_buffers;
    int idx = 0;
    for (int i = 0; i < num_vnets; ++i) {
        out_buffers.emplace_back();
        port_buffers.emplace_back();
        for (int j = 0; j < physical_vnets_channels[i]; ++j) {
            assert(idx < flat_out_buffers.size());
            assert(flat_port_buffers[idx] != nullptr);
            if (flat_out_buffers[idx] == nullptr) {
                // Only possible with an external link.
                assert(is_external && (j == 0));
            }

            out_buffers.back().push_back(flat_out_buffers[idx]);
            port_buffers.back().push_back(flat_port_buffers[idx]);
            ++idx;
        }
    }
    assert(idx == flat_out_buffers.size());

    assert(num_vnets == out_buffers.size());
    assert(num_vnets == port_buffers.size());
    for (int i = 0; i < num_vnets; ++i) {
        assert(out_buffers[i].size() == port_buffers[i].size());
        assert(out_buffers[i].size() == physical_vnets_channels[i]);
    }
    // An empty network-level channel list means that all vnets share one
    // physical channel. This needs to use scalar throttle to share bw
    // rather than each getting allocated a bw
    if (shared_channel) {
        throttles.emplace_back(
            m_id, m_network_ptr->params().ruby_system, throttles.size(),
            link_latency, link_bandwidth_multiplier,
            m_network_ptr->getEndpointBandwidth(), this, link_name);
    } else {
        throttles.emplace_back(
            m_id, m_network_ptr->params().ruby_system, throttles.size(),
            link_latency, physical_vnets_channels, physical_vnets_bandwidth,
            m_network_ptr->getEndpointBandwidth(), this, link_name);
    }

    Tick routing_latency = is_external ? cyclesToTicks(m_ext_routing_latency)
                                       : cyclesToTicks(m_int_routing_latency);

    // Hook the queues to the PerfectSwitch
    perfectSwitch.addOutPort(port_buffers, routing_table_entry, dst_inport,
                             src_outport, routing_latency, link_weight);

    // Hook the queues to the Throttle
    throttles.back().addLinks(port_buffers, out_buffers);
}

void
Switch::print(std::ostream &out) const
{
    // FIXME printing
    out << "[Switch]";
}

Switch::SwitchStats::SwitchStats(Switch *parent)
    : statistics::Group(parent),
      parent(parent),
      ADD_STAT(percent_links_utilized, statistics::units::Ratio::get(),
               "Percent utilization of all links (out of 100)")
{
    for (unsigned int type = MessageSizeType_FIRST; type < MessageSizeType_NUM;
         ++type) {
        std::string name_count = csprintf(
            "msg_count.%s", MessageSizeType_to_string(MessageSizeType(type)));
        auto msg_count = new statistics::Formula(
            parent, name_count.c_str(), statistics::units::Count::get(),
            "Total messages through switch");
        msg_count->flags(statistics::nozero);

        std::string name_bytes = csprintf(
            "msg_bytes.%s", MessageSizeType_to_string(MessageSizeType(type)));
        auto msg_bytes = new statistics::Formula(
            parent, name_bytes.c_str(), statistics::units::Byte::get(),
            "Total bytes through switch");
        msg_bytes->flags(statistics::nozero);

        m_msg_counts.push_back(msg_count);
        m_msg_bytes.push_back(msg_bytes);
    }
}

void
Switch::SwitchStats::regStats()
{
    // Note: Throttles are not available at construction time only at regStats
    for (const auto &throttle : parent->throttles) {
        percent_links_utilized += throttle.getUtilization();
    }
    percent_links_utilized /= statistics::constant(parent->throttles.size());

    for (unsigned int type = MessageSizeType_FIRST; type < MessageSizeType_NUM;
         ++type) {
        for (const auto &throttle : parent->throttles) {
            *(m_msg_counts[type]) += throttle.getMsgCount(type);
        }
        *(m_msg_bytes[type]) =
            *(m_msg_counts[type]) *
            statistics::constant(
                Network::MessageSizeType_to_int(MessageSizeType(type)));
    }

    statistics::Group::regStats();
}

void
Switch::profFrontEndRdy(Message *msg, MessageBuffer *src_link, int vnet)
{
    m_network_ptr->routeProfiler.profFrontEndRdy(msg, this, src_link, vnet);
}

void
Switch::profFrontEndRdyClone(Message *msg, MessageBuffer *src_link, int vnet,
                             Message *clone_from_msg)
{
    m_network_ptr->routeProfiler.profFrontEndRdyClone(msg, this, src_link,
                                                      vnet, clone_from_msg);
}

void
Switch::profFrontEndFwd(Message *msg, int vnet)
{
    m_network_ptr->routeProfiler.profFrontEndFwd(msg, this, vnet);
}

void
Switch::profBackEndRdy(Message *msg, int vnet)
{
    m_network_ptr->routeProfiler.profBackEndRdy(msg, this, vnet);
}

void
Switch::profBackEndFwd(Message *msg, MessageBuffer *dest_link, int vnet)
{
    m_network_ptr->routeProfiler.profBackEndFwd(msg, this, dest_link, vnet);
}

void
Switch::profBackEndFwdExt(Message *msg, MessageBuffer *dest_link, int vnet)
{
    m_network_ptr->routeProfiler.profBackEndFwdExt(msg, this, dest_link, vnet);
}

} // namespace ruby
} // namespace gem5
