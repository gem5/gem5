# Copyright (c) 2012-2021 Arm Limited
# All rights reserved.
#
# The license below extends only to copyright in the software and shall
# not be construed as granting a license to any other intellectual
# property including but not limited to intellectual property relating
# to a hardware implementation of the functionality of the software
# licensed hereunder.  You may use the software subject to the license
# terms below provided that you ensure that this notice is replicated
# unmodified and in its entirety in all distributions of the software,
# modified or unmodified, in source code or in binary form.
#
# Copyright (c) 2013 Amin Farmahini-Farahani
# Copyright (c) 2015 University of Kaiserslautern
# Copyright (c) 2015 The University of Bologna
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""Interfaces for GDDR memory devices

These memory "interfaces" contain the timing, energy, etc parameters for each
memory type and are usually based on datasheets for the memory devices.

You can use these interfaces in the MemCtrl object as the ``dram`` timing
interface.
"""

from m5.objects import DRAMInterface


class GDDR5_4000_2x32(DRAMInterface):
    """
    A single GDDR5 x64 interface, with default timings based on a GDDR5-4000
    1 Gbit part (SK Hynix H5GQ1H24AFR) in a 2x32 configuration.
    """

    read_buffer_size = 64
    write_buffer_size = 64

    # size of device
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 6: 1 Gb
    device_size = "128MiB"

    # 2x32 configuration, 1 device with a 32-bit interface
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 6: x32
    device_bus_width = 32

    # GDDR5 is a BL8 device
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0: BL8
    burst_length = 8

    # Each device has a page (row buffer) size of 2KiB: 1 Gbit over
    # 16 banks x 4096 rows (A0-A11)
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 6: 2K page
    device_rowbuffer_size = "2KiB"

    # 2x32 configuration, so 2 devices
    devices_per_rank = 2

    # assume single rank
    ranks_per_channel = 1

    # GDDR5 has 4 bank groups
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 6: 4 BG
    bank_groups_per_rank = 4

    # GDDR5 has 16 banks with 4 bank groups
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 6: 16 banks
    banks_per_rank = 16

    # 1000 MHz
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: 4.0 Gbps
    tCK = "1ns"

    # 8 beats across an x64 interface translates to 2 clocks @ 1000 MHz
    # Data bus runs @2000 Mhz => DDR ( data runs at 4000 MHz )
    # 8 beats at 4000 MHz = 2 beats at 1000 MHz
    # tBURST is equivalent to the CAS-to-CAS delay (tCCD)
    # With bank group architectures, tBURST represents the CAS-to-CAS
    # delay for bursts to different bank groups (tCCD_S)
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0: BL8 = 2 nCK
    tBURST = "2ns"

    # @1000MHz data rate, tCCD_L is 3 CK
    # CAS-to-CAS delay for bursts to the same bank group
    # tBURST is equivalent to tCCD_S; no explicit parameter required
    # for CAS-to-CAS delay for bursts to different bank groups
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 MR3: tCCDL 3 nCK
    tCCD_L = "3ns"

    # tRCDRD is 12 ns, tRCDWR is 10 ns
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: tRCDRD
    tRCD = "12ns"
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: tRCDWR
    tRCD_WR = "10ns"

    # tCL is not directly found in datasheet and assumed equal tRCD
    tCL = "12ns"

    # Write latency can be set from 3 to 7 CK; use 7 CK
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0: WL 3-7, 7 used
    tCWL = "7ns"

    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44
    tRP = "12ns"
    tRAS = "28ns"

    # RRD_S (different bank group)
    # RRD_S is 5.5 ns in datasheet.
    # rounded to the next multiple of tCK
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: 5.5 ns -> 6
    tRRD = "6ns"

    # RRD_L (same bank group)
    # RRD_L is 5.5 ns in datasheet.
    # rounded to the next multiple of tCK
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: 5.5 ns -> 6
    tRRD_L = "6ns"

    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: tFAW
    tXAW = "23ns"

    # tXAW < 4 x tRRD.
    # Therefore, activation limit is set to 0
    activation_limit = 0

    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44
    tRFC = "65ns"
    tWR = "12ns"

    # Here using the average of WTR_S and WTR_L
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: mean tWTRS/L
    tWTR = "5ns"

    # Read-to-Precharge 2 CK
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44: 2 nCK
    tRTP = "2ns"

    # READ to WRITE command delay is (CL + BL/4 + 2 - WL) CK
    # BL/4 is already accounted for with tBURST
    # Result is CL - WL + 2 CK = 7 CK @ 1000 MHz
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0: CL+BL/4+2-WL
    tRTW = "7ns"

    # Default different rank bus delay to 2 CK, @1000 MHz = 2 ns
    tCS = "2ns"

    # 8k rows in 32 ms
    # Source: SK hynix H5GQ1H24AFR Rev. 1.0 Table 44
    tREFI = "3.9us"


class GDDR6_16000_1x16(DRAMInterface):
    """
    A single GDDR6 x16 channel at 16 Gbps/pin (2.0 GHz CK), one of the
    two independent channels of an 8 Gb device. Architecture from JEDEC
    JESD250D (February 2021); timings from the Samsung K4Z80325BC 8 Gb
    GDDR6 C-die datasheet (Rev. 1.3, January 2020), speed grade HC16.

    JESD250D leaves all core timings to the vendor (Table 73). The
    datasheet gives no read or write latency per speed, only the ranges
    (RL 9 to 31, WL 5 to 8 tCK); RL = tRCDRD and WL = 7 tCK are
    assumptions, as in GDDR5_4000_2x32.
    """

    # 8 Gb device: two channels of 4 Gb (JESD250D Table 19)
    device_size = "512MiB"

    # One x16 channel; BL16 gives 32 B per burst (256-bit prefetch)
    # Source: JESD250D Table 19: x16 channel
    device_bus_width = 16
    # Source: JESD250D: BL16
    burst_length = 16

    # 2 KB page per channel: 16384 rows (R[13:0]), C[5:0] (Table 19)
    device_rowbuffer_size = "2KiB"

    devices_per_rank = 1
    ranks_per_channel = 1

    # 16 banks in 4 bank groups (Table 20)
    banks_per_rank = 16
    # Source: JESD250D Table 20: 4 BG
    bank_groups_per_rank = 4

    # 2.0 GHz CK for 16 Gbps/pin: 8 bits per CK
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92: HC16, 2 GHz
    tCK = "0.5ns"

    # BL16 = 2 tCK (tCCDS = 2 tCK)
    # Source: JESD250D Table 73: tCCDS 2 nCK
    tBURST = "1ns"

    # tCCDL = 3 tCK (bank groups with tCCDL = 3 up to 2000 MHz)
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92: tCCDL 3 nCK
    tCCD_L = "1.5ns"

    # Samsung K4Z80325BC-HC16 (Table 92)
    tRCD = "15ns"
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92: tRCDWR
    tRCD_WR = "9ns"
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92
    tRP = "15ns"
    tRAS = "30ns"
    tWR = "15ns"

    # RL = tRCDRD = 30 tCK; WL = 7 tCK (assumptions, see above)
    tCL = "15ns"
    tCWL = "3.5ns"

    # tRRDL = tRRDS = MAX(4 ns, 2 tCK); tFAW = MAX(16 ns, 8 tCK)
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92
    tRRD = "4ns"
    tRRD_L = "4ns"
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92: tFAW
    tXAW = "16ns"
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92: 4 ACT per tFAW
    activation_limit = 4

    # tRTPL = 4 tCK from the READ command
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92
    tRTP = "2ns"

    # tWTRS = 2 tCK + 4 ns; tWTRL = 4 tCK + 4 ns
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92
    tWTR = "5ns"
    tWTR_L = "6ns"

    # READ to WRITE command delay is CL + BL/8 - WL + 3 tCK plus the bus
    # turnaround (taken as 0); BL16 takes BL/8 = 2 tCK in QDR, so
    # 30 + 2 - 7 + 3 = 28 tCK; minus the burst (2 tCK): 26 tCK.
    # JEDEC leaves tRTW system-dependent (JESD250D Table 73 note 38)
    # Source: JESD250D Table 53, Fig. 82
    tRTW = "13ns"

    # Default different rank bus delay to 2 CK, @2000 MHz = 1 ns
    tCS = "1ns"

    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92
    tPPD = "0.5ns"

    # tRFCab for 8 Gb; 16K refreshes in 32 ms (tREFI 1.9 us)
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92
    tRFC = "120ns"
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 17: 8 Gb
    tREFI = "1.9us"

    # tXP = 12 tCK; tXS = MAX(tRFCab / tCK, 20) tCK
    # Source: Samsung K4Z80325BC Rev. 1.3 Table 92
    tXP = "6ns"
    tXS = "120ns"

    # Queues are counted in 32 B bursts and must cover the channel's
    # bandwidth-delay product (32 GB/s), as for HBM_6400_8H_1x64
    read_buffer_size = 128
    write_buffer_size = 128


class GDDR7_28000_1x8(GDDR6_16000_1x16):
    """
    A single GDDR7 x8 channel at 28 Gbps (PAM3, 7 GHz WCK, 1.75 GHz CK4),
    one of the four independent channels of a 16 Gb device, based on
    JEDEC JESD239F (2026) and on GDDR6_16000_1x16.

    JESD239F defines the architecture, tCCD, tCCDSB, tPPD, tREFI and tXS.
    It leaves the core timings and the read and write latencies to the
    vendor (Tables 150 to 152), and no GDDR7 datasheet with timings is
    public; those are inherited from GDDR6_16000_1x16. GDDR7 has no bank
    groups but same-bank limits (tCCDSB, tWTRSB, tRTPSB); they are
    modelled as 16 bank groups of one bank each.
    """

    # 16 Gb device in 4-channel mode: 4 Gb, 16 banks, 16384 rows and a
    # 2 KB page per channel (JESD239F Table 2), as GDDR6_16000_1x16

    # One byte-wide channel: PAM3 BL16 carries 16 data bits per UI
    # (10 DQ + DQE), 32 B per burst (256-bit prefetch); gem5 models
    # it as BL32 at x8
    # Source: JESD239F Table 2: x8 channel, PAM3
    device_bus_width = 8
    # Source: JESD239F Table 2: 32 B per burst
    burst_length = 32

    # Same-bank limits as bank-group limits: one bank per group
    bank_groups_per_rank = 16

    # CK4 = WCK / 4 = 1.75 GHz for 28 Gbps
    # Source: JESD239F Table 150: CK4 = WCK/4
    tCK = "0.571ns"

    # tCCD = BL/8 = 2 nCK4 (32 B at 28 GB/s)
    # Source: JESD239F Table 150: tCCD 2 nCK4
    tBURST = "1.143ns"

    # tCCDSB = 4 nCK4
    # Source: JESD239F Table 150: tCCDSB 4 nCK4
    tCCD_L = "2.286ns"

    # RL and WL keep GDDR6_16000_1x16's 15 ns and 3.5 ns, rounded up to
    # whole CK4: RL = 27 nCK4, WL = 7 nCK4
    tCL = "15.429ns"
    tCWL = "4ns"

    # READ to WRITE command delay (Table 150):
    # RL + DQERL + BL/8 + 3 - WL + RU(tBTT / tCK4) = 25 nCK4 with DQERL
    # and tBTT taken as 0; minus BL/8 (2 nCK4): 23 nCK4
    tRTW = "13.143ns"

    # tPPD = 2 nCK4; rank-to-rank delay 2 CK4
    # Source: JESD239F Table 150: 2 nCK4
    tPPD = "1.143ns"
    tCS = "1.143ns"

    # ACT, RD and WR each take 2 CK4 (JESD239F Table 75), but on
    # separate row and column CA buses. MemCtrl, which this preset
    # uses, has one shared command window (only HBMCtrl splits row
    # and column buses), so two_cycle_activate/two_cycle_rdwr stay
    # False rather than make row and column commands block each other.
