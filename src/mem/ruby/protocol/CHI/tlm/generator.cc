/*
 * Copyright (c) 2024-2026 Arm Limited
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

#include "mem/ruby/protocol/CHI/tlm/generator.hh"

#include <algorithm>

#include "debug/TLM.hh"
#include "mem/ruby/protocol/CHI/tlm/controller.hh"
#include "mem/ruby/protocol/CHI/tlm/snp_handler.hh"
#include "mem/ruby/protocol/CHI/tlm/source.hh"
#include "sim/sim_exit.hh"

namespace gem5
{

namespace tlm::chi
{

bool
TlmGenerator::Transaction::Expectation::run(Transaction *tran)
{
    auto res_print =
        csprintf("txn_id=%u: Checking %s...", tran->phase().txn_id, name());
    if (cb(tran)) {
        inform("%s\n", res_print + " Success ");
        return true;
    } else {
        inform("%s\n", res_print + " Fail ");
        return false;
    }
}

bool
TlmGenerator::Transaction::Assertion::run(Transaction *tran)
{
    if (Expectation::run(tran)) {
        return true;
    } else {
        panic("%u: Failing assertion\n", tran->phase().txn_id);
    }
}

TlmGenerator::Transaction::Transaction(ARM::CHI::Payload *pa,
                                       ARM::CHI::Phase &ph)
    : runCallbacksEvent([this] { runCallbacks(); }, "Transaction runCallback",
                        false, Event::CPU_Tick_Pri),
      passed(true),
      parent(nullptr),
      _payload(pa),
      _phase(ph),
      _start(std::nullopt),
      _scheduled(std::nullopt)
{
    if (_payload) {
        _payload->ref();
    }
}

TlmGenerator::Transaction::~Transaction()
{
    if (_payload) {
        _payload->unref();
    }
}

void
TlmGenerator::Transaction::setGenerator(TlmGenerator *gen)
{
    parent = gen;
}

std::string
TlmGenerator::Transaction::str() const
{
    return transactionToString(*_payload, _phase);
}

void
TlmGenerator::Transaction::inject()
{
    parent->inject(this);
}

void
TlmGenerator::Transaction::send()
{
    parent->send(this);
}

bool
TlmGenerator::Transaction::hasCallbacks() const
{
    return !actions.empty();
}

bool
TlmGenerator::Transaction::failed() const
{
    return !passed;
}

void
TlmGenerator::Transaction::addCallback(ActionPtr &&action)
{
    actions.push_back(std::move(action));
}

void
TlmGenerator::Transaction::runCallbacks()
{
    // print transaction
    auto it = actions.begin();
    while (it != actions.end()) {
        const bool is_passing = (*it)->run(this);
        if (!is_passing) {
            passed = false;
        }
        bool wait = (*it)->wait();

        unsigned timeout = (*it)->waitCycles();

        it = actions.erase(it);

        if (wait) {
            if (timeout) {
                scheduleEvaluation(timeout);
            }
            break;
        }
    }

    // Once we have run out of callback we consider this
    // as terminated and we can remove it
    if (it == actions.end()) {
        parent->terminate(this);
    }
}

void
TlmGenerator::Transaction::scheduleEvaluation(unsigned timeout)
{
    parent->scheduleEvaluation(timeout, this);
}

void
TlmGenerator::TransactionEvent::process()
{
    transaction->inject();
}

TlmGenerator::TlmGenerator(const Params &p)
    : ClockedObject(p),
      cpuId(p.cpu_id),
      departureRate(p.departure_rate),
      arrivalRate(p.arrival_rate),
      cyclesToNextArrival(1),
      maxPendingTrans(
          p.max_pending_tran.value_or(std::numeric_limits<uint16_t>::max())),
      pCredit(),
      tickEvent([this] { tick(); }, "TlmGenerator tick", false,
                Event::CPU_Tick_Pri),
      outPort(name() + ".out_port", 0, this),
      inPort(name() + ".in_port", 0, this),
      suiteFailure(false),
      cbusyTracker(p.cbusy_tracker),
      snpHandler(p.snp_handler),
      source(p.chi_source),
      stats(this)
{
    inPort.onChange([this](const TlmData &data) {
        auto payload = data.first;
        auto phase = data.second;
        this->recv(payload, phase);
    });

    if (snpHandler) {
        snpHandler->setGenerator(this);
    }
    assert(source);
    source->setGenerator(this);

    registerExitCallback([this]() { passFailCheck(); });
}

unsigned
TlmGenerator::generateNArrivals()
{
    if (inputTransactions.empty() || arrivalRate == 0) {
        return 0;
    }

    // One or more transactions per cycle
    if (arrivalRate >= 1) {
        return arrivalRate;
    } else {
        // Less than one transaction per cycle
        if (cyclesToNextArrival > 1) {
            cyclesToNextArrival--;
            return 0;
        }

        cyclesToNextArrival = static_cast<unsigned>(-arrivalRate);
        return 1;
    }
}

void
TlmGenerator::tick()
{
    auto arrivals = generateNArrivals();
    while (!inputTransactions.empty() && arrivals > 0) {
        unscheduledTransactions.push_back(inputTransactions.front());
        inputTransactions.pop_front();
        arrivals--;
    }

    const auto pending = pendingTransactions.size();
    assert(pending <= maxPendingTrans);
    auto slots = std::min(departureRate,
                          static_cast<unsigned>(maxPendingTrans - pending));

    while (!unscheduledTransactions.empty() && slots > 0) {
        auto tran = unscheduledTransactions.front();
        scheduleTransaction(curTick(), tran);
        unscheduledTransactions.pop_front();
        slots--;
    }

    if (!inputTransactions.empty() || !unscheduledTransactions.empty()) {
        schedule(tickEvent, nextCycle());
    }
}

void
TlmGenerator::scheduleTransaction(Tick when, Transaction *transaction)
{
    transaction->setGenerator(this);
    transaction->setStart(when);

    auto event = new TransactionEvent(transaction, when);

    schedule(event, when);
}

void
TlmGenerator::enqueueInput(Transaction *transaction)
{
    inputTransactions.push_back(transaction);

    if (!tickEvent.scheduled()) {
        schedule(tickEvent, nextCycle());
    }
}

void
TlmGenerator::enqueueBack(Transaction *transaction)
{
    unscheduledTransactions.push_back(transaction);

    if (!tickEvent.scheduled()) {
        schedule(tickEvent, nextCycle());
    }
}

void
TlmGenerator::enqueueFront(Transaction *transaction)
{
    unscheduledTransactions.push_front(transaction);

    if (!tickEvent.scheduled()) {
        schedule(tickEvent, nextCycle());
    }
}

void
TlmGenerator::inject(Transaction *transaction)
{
    ARM::CHI::Phase &phase = transaction->phase();

    pendingTransactions.insert({phase.txn_id, transaction});

    send(transaction);
}

void
TlmGenerator::send(Transaction *transaction)
{
    auto payload = transaction->payload();
    ARM::CHI::Phase &phase = transaction->phase();

    send(payload, phase);
}

void
TlmGenerator::send(ARM::CHI::Payload *payload, ARM::CHI::Phase &phase)
{
    DPRINTF(TLM, "[c%d] send %s\n", cpuId,
            transactionToString(*payload, phase));

    auto tlm_data = TlmData(payload, &phase);
    outPort.send(tlm_data);

    switch (phase.channel) {
        case ARM::CHI::CHANNEL_REQ:
            stats.reqOut++;
            break;
        case ARM::CHI::CHANNEL_DAT:
            stats.datOut++;
            break;
        case ARM::CHI::CHANNEL_RSP:
            stats.rspOut++;
            break;
        default:
            break;
    }
}

void
TlmGenerator::terminate(Transaction *transaction)
{
    ARM::CHI::Phase &phase = transaction->phase();
    if (auto it = pendingTransactions.find(phase.txn_id);
        it != pendingTransactions.end()) {

        pendingTransactions.erase(it);

        // If the transaction has failed, mark the suite as failure
        suiteFailure = suiteFailure || transaction->failed();

        if (!isActive()) {
            exitSimulationLoopClassic("TlmGenerator done");
        }
    } else {
        panic("%u: Can't find transaction id.\n", phase.txn_id);
    }
}

TlmGenerator::Transaction *
TlmGenerator::PCrdWaitingQueues::get(uint16_t tgt_id)
{
    if (auto it = waitingForPCrd.find(tgt_id); it == waitingForPCrd.end()) {

        return nullptr;
    } else {
        if (auto &queue = it->second; queue.empty()) {
            return nullptr;
        } else {
            auto waiting = queue.front();
            queue.pop_front();
            return waiting;
        }
    }
}

void
TlmGenerator::PCrdWaitingQueues::insert(uint16_t tgt_id, Transaction *tran)
{
    waitingForPCrd[tgt_id].push_back(tran);
}

bool
TlmGenerator::PCrdWaitingQueues::empty() const
{
    for (auto it : waitingForPCrd) {
        if (!it.second.empty()) {
            return false;
        }
    }
    return true;
}

bool
TlmGenerator::getPCrd(uint16_t tgt_id)
{
    auto &p_credit = pCredit[tgt_id];
    if (p_credit > 0) {
        return p_credit--;
    } else {
        return p_credit;
    }
}

void
TlmGenerator::recv(ARM::CHI::Payload *payload, ARM::CHI::Phase *phase)
{
    DPRINTF(TLM, "[c%d] rcvd %s\n", cpuId,
            transactionToString(*payload, *phase));

    if (handleSnoop(payload, phase)) {
        return;
    }

    handleCBusy(phase);

    if (handlePCredit(phase)) {
        return;
    } else if (auto it = pendingTransactions.find(phase->txn_id);
               it != pendingTransactions.end()) {

        // Copy the new phase
        it->second->phase() = *phase;

        // Check existing expectations
        it->second->runCallbacks();
    } else {
        warn("%u: Transaction untested\n", phase->txn_id);
    }
}

bool
TlmGenerator::handleSnoop(ARM::CHI::Payload *payload, ARM::CHI::Phase *phase)
{
    if (snpHandler && phase->channel == ARM::CHI::CHANNEL_SNP) {
        return snpHandler->snoop(payload, phase);
    } else {
        return false;
    }
}

void
TlmGenerator::scheduleEvaluation(unsigned cycles, Transaction *transaction)
{
    auto &event = transaction->runCallbacksEvent;
    panic_if(event.scheduled(), "Already scheduled\n");
    schedule(event, clockEdge(Cycles(cycles)));
}

void
TlmGenerator::handleCBusy(ARM::CHI::Phase *phase)
{
    if (phase->channel != ARM::CHI::CHANNEL_RSP &&
        phase->channel != ARM::CHI::CHANNEL_DAT) {
        return;
    }

    uint8_t cbusy10 = bits(phase->c_busy, 1, 0);
    bool cbusy2 = bits(phase->c_busy, 2);

    if (cbusy2) {
        stats.cbusy2++;
    }
    stats.cbusy10[cbusy10]++;

    if (cbusyTracker) {
        const ruby::MachineID responder(tlm_to_ruby::srcId(phase->src_id));
        cbusyTracker->update(responder, phase->c_busy);
    }
}

bool
TlmGenerator::isRetryAck(ARM::CHI::Phase *phase) const
{
    return phase->channel == ARM::CHI::CHANNEL_RSP &&
           phase->rsp_opcode == ARM::CHI::RSP_OPCODE_RETRY_ACK;
}

bool
TlmGenerator::isPCrdGrant(ARM::CHI::Phase *phase) const
{
    return phase->channel == ARM::CHI::CHANNEL_RSP &&
           phase->rsp_opcode == ARM::CHI::RSP_OPCODE_PCRD_GRANT;
}

bool
TlmGenerator::handlePCredit(ARM::CHI::Phase *phase)
{
    if (isPCrdGrant(phase)) {
        if (auto tran = pCreditQueues.get(phase->src_id); tran) {
            // There is a waiting transaction, pass it the credit
            tran->phase().allow_retry = false;
            enqueueFront(tran);
        } else {
            pCredit[phase->src_id]++;
        }

        stats.pcrdGrant++;
        return true;
    } else if (isRetryAck(phase)) {
        auto it = pendingTransactions.find(phase->txn_id);
        panic_if(it == pendingTransactions.end(),
                 "%u: Can't find transaction id\n", phase->txn_id);

        auto tran = it->second;

        pendingTransactions.erase(it);

        auto completer_id = phase->src_id;
        if (getPCrd(completer_id)) {
            tran->phase().allow_retry = false;
            enqueueFront(tran);
        } else {
            pCreditQueues.insert(completer_id, tran);
        }

        stats.retryAck++;
        return true;
    } else {
        return false;
    }
}

void
TlmGenerator::passFailCheck()
{
    // We are failing either if a condition hasn't been met,
    // or if there are pending actions when simulation exits
    if (suiteFailure) {
        inform(" Suite Fail: failed transaction ");
    } else if (!pendingTransactions.empty()) {
        inform(" Suite Fail: non-empty transaction queue ");
        inform(" Pending transactions:");
        for (auto &[txn_id, txn] : pendingTransactions) {
            inform("\t%s", txn->str());
        }
    } else {
        inform(" Suite Success ");
    }
}

Port &
TlmGenerator::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "out_port") {
        return outPort;
    } else if (if_name == "in_port") {
        return inPort;
    } else {
        return SimObject::getPort(if_name, idx);
    }
}

void
TlmGenerator::setArrivalRate(int rate)
{
    arrivalRate = rate;
    cyclesToNextArrival = 1;
}

TlmGenerator::Stats::Stats(statistics::Group *_parent)
    : statistics::Group(_parent),
      ADD_STAT(reqOut, statistics::units::Count::get(),
               "Number of transactions sent in the REQ channel"),
      ADD_STAT(rspOut, statistics::units::Count::get(),
               "Number of transactions sent in the RSP channel"),
      ADD_STAT(datOut, statistics::units::Count::get(),
               "Number of transactions sent in the DAT channel"),
      ADD_STAT(retryAck, statistics::units::Count::get(),
               "Number of RetryAck received"),
      ADD_STAT(pcrdGrant, statistics::units::Count::get(),
               "Number of PCrdGrant received"),
      ADD_STAT(cbusy2, statistics::units::Count::get(),
               "CBusy signals revceived"),
      ADD_STAT(cbusy10, statistics::units::Count::get(),
               "CBusy signals revceived")
{
    cbusy10.init(4);
}

} // namespace tlm::chi

} // namespace gem5
