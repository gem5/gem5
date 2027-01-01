/*
 * Copyright (c) 2026 The Regents of the University of California
 * All rights reserved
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
 * HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include "cpu/func_unit.hh"
#include "cpu/o3/fu_pool.hh"
#include "cpu/op_class.hh"
#include "params/FUDesc.hh"
#include "params/FUPool.hh"
#include "params/OpDesc.hh"

namespace gem5::o3
{
namespace
{

TEST(FUPoolTest, DistinguishesUnavailableAndBusyUnits)
{
    OpDescParams op_params;
    op_params.name = "integer_operation";
    op_params.eventq_index = 0;
    op_params.opClass = IntAluOp;
    op_params.opLat = Cycles(3);
    op_params.pipelined = false;
    OpDesc operation(op_params);

    FUDescParams desc_params;
    desc_params.name = "integer_units";
    desc_params.eventq_index = 0;
    desc_params.count = 2;
    desc_params.opList = {&operation};
    FUDesc description(desc_params);

    FUPoolParams pool_params;
    pool_params.name = "pool";
    pool_params.eventq_index = 0;
    pool_params.FUList = {&description};
    FUPool pool(pool_params);

    EXPECT_EQ(pool.size(), 2);
    EXPECT_TRUE(pool.isCapable(IntAluOp));
    EXPECT_FALSE(pool.isCapable(FloatAddOp));
    EXPECT_EQ(pool.getUnit(FloatAddOp), FUPool::NoCapableFU);
    EXPECT_EQ(pool.getOpLatency(IntAluOp), Cycles(3));
    EXPECT_FALSE(pool.isPipelined(IntAluOp));
    EXPECT_TRUE(pool.isDrained());

    const int first = pool.getUnit(IntAluOp);
    const int second = pool.getUnit(IntAluOp);
    ASSERT_GE(first, 0);
    ASSERT_GE(second, 0);
    EXPECT_NE(first, second);
    EXPECT_EQ(pool.getUnit(IntAluOp), FUPool::NoFreeFU);
    EXPECT_FALSE(pool.isDrained());

    pool.freeUnitNextCycle(first);
    EXPECT_EQ(pool.getUnit(IntAluOp), FUPool::NoFreeFU);
    pool.processFreeUnits();
    EXPECT_EQ(pool.getUnit(IntAluOp), first);
    pool.freeUnitNextCycle(first);
    pool.freeUnitNextCycle(second);
    pool.processFreeUnits();
    EXPECT_TRUE(pool.isDrained());
}

TEST(FUPoolTest, SharesPhysicalUnitAcrossOperationClasses)
{
    OpDescParams int_params;
    int_params.name = "integer_operation";
    int_params.eventq_index = 0;
    int_params.opClass = IntAluOp;
    int_params.opLat = Cycles(1);
    int_params.pipelined = true;
    OpDesc integer_operation(int_params);

    OpDescParams float_params;
    float_params.name = "floating_operation";
    float_params.eventq_index = 0;
    float_params.opClass = FloatAddOp;
    float_params.opLat = Cycles(5);
    float_params.pipelined = false;
    OpDesc floating_operation(float_params);

    FUDescParams desc_params;
    desc_params.name = "shared_unit";
    desc_params.eventq_index = 0;
    desc_params.count = 1;
    desc_params.opList = {&integer_operation, &floating_operation};
    FUDesc description(desc_params);

    FUPoolParams pool_params;
    pool_params.name = "pool";
    pool_params.eventq_index = 0;
    pool_params.FUList = {&description};
    FUPool pool(pool_params);

    EXPECT_EQ(pool.size(), 1);
    EXPECT_EQ(pool.getOpLatency(FloatAddOp), Cycles(5));
    EXPECT_FALSE(pool.isPipelined(FloatAddOp));
    EXPECT_TRUE(pool.isPipelined(IntAluOp));

    const int unit = pool.getUnit(IntAluOp);
    ASSERT_GE(unit, 0);
    EXPECT_EQ(pool.getUnit(FloatAddOp), FUPool::NoFreeFU);
    pool.freeUnitNextCycle(unit);
    pool.processFreeUnits();
    EXPECT_TRUE(pool.isDrained());
    EXPECT_EQ(pool.getUnit(FloatAddOp), unit);
    pool.freeUnitNextCycle(unit);
    pool.processFreeUnits();
    EXPECT_TRUE(pool.isDrained());
}

} // anonymous namespace
} // namespace gem5::o3
