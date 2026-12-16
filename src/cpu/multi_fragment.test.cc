/*
 * Copyright (c) 2026 Jiaqi Wang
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

#include <gtest/gtest.h>

#include "cpu/multi_fragment.hh"

namespace gem5
{

TEST(MultiFragmentRequest, AcceptsSparseOrderedFragments)
{
    MultiFragmentRequest request{
        .fragments =
            {
                {.addr = 0x1030, .size = 64, .dataOffset = 0},
                {.addr = 0x0fb0, .size = 32, .dataOffset = 64},
                {.addr = 0x4000, .size = 1, .dataOffset = 127},
            },
        .dataSize = 128,
    };
    EXPECT_TRUE(request.valid());
}

TEST(MultiFragmentRequest, RejectsEmptyRequest)
{
    MultiFragmentRequest request{
        .fragments = {},
        .dataSize = 64,
    };
    EXPECT_FALSE(request.valid());
}

TEST(MultiFragmentRequest, RejectsZeroAndOutOfBoundsFragments)
{
    MultiFragmentRequest zero{
        .fragments = {{.addr = 0x1000, .size = 0, .dataOffset = 0}},
        .dataSize = 64,
    };
    EXPECT_FALSE(zero.valid());

    MultiFragmentRequest pastEnd{
        .fragments = {{.addr = 0x1000, .size = 2, .dataOffset = 63}},
        .dataSize = 64,
    };
    EXPECT_FALSE(pastEnd.valid());

    MultiFragmentRequest offsetPastEnd{
        .fragments = {{.addr = 0x1000, .size = 1, .dataOffset = 65}},
        .dataSize = 64,
    };
    EXPECT_FALSE(offsetPastEnd.valid());
}

} // namespace gem5
