# Copyright (c) 2023 The Regents of the University of California
# All Rights Reserved.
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

"""Interfaces for DDR5 memories"""

from m5.objects import DRAMInterface
from m5.proxy import Self


# A single DDR5-4400 32bit channel (4x8 configuration)
# A DDR5 DIMM is made up of two (32 bit) channels.
# Following configuration is modeling only a single 32bit channel.
# Timings are based on Micron data sheet:
# https://media-www.micron.com/-/media/client/global/
# documents/products/data-sheet/dram/ddr5/ddr5_sdram_core.pdf
# Configuration: 2Gbx8 devices (16Gb addressing; JESD79-5C.01 Table 5)
# Maximum bandwidth of DDR5_4400_4x8 (4400 MT/s) can be 17.6GB/s
class DDR5_4400_4x8(DRAMInterface):
    # size of a single device: 16Gb (2 Gig x 8)
    # Source: JESD79-5C.01 Table 5: 16 Gb
    device_size = "2GiB"

    # single channel of 32bit width
    # requires 8-bit wide 4 devices
    # Source: JESD79-5C.01 Table 5: x8
    device_bus_width = 8

    # DDR5 is a BL16 device
    # Source: JESD79-5C.01 MR0: BL16
    burst_length = 16

    # Each x8 device has a page (row buffer) size of 1KiB (1K columns x8)
    # Four devices lead to a page size of 4KiB
    # Source: JESD79-5C.01 Table 5: x8 1 KB page
    device_rowbuffer_size = "1KiB"

    # four x8 devices per rank
    devices_per_rank = 4

    ranks_per_channel = 1

    # 16Gb x8 configuration of DDR5 has 8 bank groups,
    # 4 banks per bank group and 32 banks in total
    # Source: JESD79-5C.01 Table 5: x8 8 BG
    bank_groups_per_rank = 8
    # Source: JESD79-5C.01 Table 5: x8 32 banks
    banks_per_rank = 32

    write_buffer_size = 64
    read_buffer_size = 64

    # For 4400 MT/s
    # Source: JESD79-5C.01 Table 284: DDR5-4400
    tCK = "0.454ns"

    # 16 beats across an x32 interface translates to 8 clocks @ 2200 MHz
    # Source: JESD79-5C.01 Table 331: tCCD_S 8 nCK
    tBURST = "3.632ns"

    # For 4400 MT/s, the number is max(8nCK, 5ns)
    # Source: JESD79-5C.01 Table 331: tCCD_L
    tCCD_L = "5ns"

    # Write to write, same bank group. A full BL16 write on an x8 device
    # needs no read-modify-write, so tCCD_L_WR2 applies: max(16nCK, 10ns)
    # Source: JESD79-5C.01 Table 331: tCCD_L_WR2
    tCCD_L_WR = "10ns"

    # page 389 of the data sheet
    # Source: JESD79-5C.01 Table 284: 4400AN 32-32-32
    tRCD = "14.545ns"
    # CL = 32 nCK at this tCK (tAA(min) rounds up to CL nCK)
    tCL = "14.528ns"
    # Source: JESD79-5C.01 Table 284: CWL = CL-2
    # CWL = CL - 2 = 30 nCK
    tCWL = "13.62ns"
    # Source: JESD79-5C.01 Table 284: 4400AN 32-32-32
    tRP = "14.545ns"
    # Source: JESD79-5C.01 Table 284
    tRAS = "32ns"

    # RRD_S (different bank group) : 8nCK
    # Source: JESD79-5C.01 Table 331: tRRD_S 8 nCK
    tRRD = "3.632ns"

    # RRD_L (same bank group) is MAX(8nCK, 5ns) for 1KiB page
    # Source: JESD79-5C.01 Table 331: tRRD_L 1 KB
    tRRD_L = "5ns"

    # tFAW for 1KiB page is MAX(32nCK, 14.545ns)
    # Source: JESD79-5C.01 Table 331: tFAW 1 KB
    tXAW = "14.545ns"
    # Source: JESD79-5C.01 Table 331: 4 ACT per tFAW
    activation_limit = 4

    # Note: could not find the rank to rank delay
    # from the datasheet, but, since we are modeling
    # a single rank device, it should not matter.
    # Using the DDR4 number as default (i.e. ~2tCK)
    tCS = "1ns"

    # tRFC (Normal) for 16Gb device is 295ns
    # Source: JESD79-5C.01 Table 70: 16 Gb tRFC1
    tRFC = "295ns"

    # Source: JESD79-5C.01 Table 331: 2 nCK
    tPPD = "0.908ns"  # 2nCK
    # Source: JESD79-5C.01 Table 331
    tWR = "30ns"

    # Rd/Wr turnaround timings
    ###################################################################
    # Note: gem5 adds tBURST separately while calculting rd--rd/wr or
    # wr--wr/rd delays so we can ignore tBURST factor from the following
    # equations while calculating the final value of the timing parameter
    ####################################################################
    # From JESD79-5C.01 Tables 330-334 and Micron ddr5_sdram_core.pdf Table 406:
    # (1) tCCD_L_RTW = tCCD_S_RTW =
    # CL - CWL + RBL/2 + 2 tCK - (Read DQS offset) + (tRPST - 0.5 tCK) + tWPRE
    # where CWL = CL-2 and RBL/2 = tBURST. Using mode-register defaults
    # (MR40 Read DQS offset = 0; MR8 tRPST = 0.5 tCK, tWPRE = 2 tCK, both
    # valid up to 4800 MT/s per JESD79-5C.01 Table 37 Notes 2 & 6), this is
    # 2 + 2 - 0 + 0 + 2 = 6 tCK. Higher speed bins override tRTW per Table 38.
    # Therefore, tRTW = 6 * 0.454 = 2.724ns

    # (2) tCCD_L_WTR = CWL + WBL/2 + max(16nCK,10ns)
    # (3) tCCD_S_WTR = CWL + WBL/2 + max(4nCK,2.5ns) (<=6400 MT/s; scales
    #     down above 6400 MT/s per JESD79-5C.01 Tables 333-334)
    # gem5 adds CWL (tCWL) and WBL/2 (tBURST) itself, so only the last
    # term goes into tWTR_L and tWTR

    # Source: JESD79-5C.01 Table 331 note 5, Table 37: 6 nCK
    tRTW = "2.724ns"
    # Source: JESD79-5C.01 Table 331: tCCD_L_WTR
    tWTR_L = "10ns"
    # Source: JESD79-5C.01 Table 331: tCCD_S_WTR
    tWTR = "2.5ns"

    # tRTP : max(12nCK, 7.5ns)
    # Source: JESD79-5C.01 Table 331
    tRTP = "7.5ns"

    # <=85C, half for >85C
    # Source: JESD79-5C.01 Table 69
    tREFI = "3.9us"

    # active powerdown and precharge powerdown exit time max(7.5ns, 8nCK)
    # Source: JESD79-5C.01 Table 60
    tXP = "7.5ns"

    # self refresh exit time
    # According to the datasheet tXS = tRFC = 295ns (normal Refresh mode)
    # Source: JESD79-5C.01 Table 56: tXS = tRFC1
    tXS = "295ns"

    page_policy = "close_adaptive"
    # JESD79-5: 2N mode, two-cycle ACT and RD/WR
    command_rate = 2
    two_cycle_activate = True
    two_cycle_rdwr = True
    tAAD = Self.tCK * Self.command_rate

    # self refresh exit to commands needing a locked DLL: tDLLK(min)
    # = 1280 nCK
    # Source: JESD79-5C.01 Table 56, Table 28
    tXSDLL = "581.12ns"

    # Power related parameters
    # Reference: https://media-www.micron.com/-/media/client/global/
    # documents/products/data-sheet/dram/ddr5/16gb_ddr5_sdram_diereva.pdf
    # Using the x8 values for DDR5-4800
    # DDR5 has VDD 1.1 V, VDDQ 1.1 V and VPP 1.8 V (JESD79-5C.01
    # Table 3); only the VDD currents are populated here.
    # DDR5 power-down keeps the DLL on (fast exit), so the power-down
    # currents go in the fast-exit fields IDD2P1/IDD3P1.
    IDD0 = "103mA"
    # Using the value of IDD2P
    # Source: Micron 16gb_ddr5_sdram_dierevA.pdf Rev. C Table 6: DDR5-4800, x8
    IDD2P1 = "88mA"
    IDD2N = "92mA"
    # Using the value of IDD3P
    # Source: Micron 16gb_ddr5_sdram_dierevA.pdf Rev. C Table 6: DDR5-4800, x8
    IDD3P1 = "140mA"
    IDD3N = "142mA"
    IDD4W = "349mA"
    IDD4R = "377mA"
    # IDD5B - 277, IDD5C -- 135mA, IDD5F -- 262mA in the datasheet
    # Source: Micron 16gb_ddr5_sdram_dierevA.pdf Rev. C Table 6: DDR5-4800, x8
    IDD5 = "277mA"
    # IDD6N
    # Source: Micron 16gb_ddr5_sdram_dierevA.pdf Rev. C Table 6: DDR5-4800, x8
    IDD6 = "102mA"

    # Source: JESD79-5C.01: VDD 1.1 V
    VDD = "1.1V"


class DDR5_4800_4x8(DDR5_4400_4x8):
    """
    DDR5-4800 in a 4x8 configuration, with timings based
    on JEDEC JESD79-5C.01 (speed bin DDR5-4800AN, Tables 285 and 331) and the
    Micron DDR5 core data sheet (Table 361). Maximum bandwidth of DDR5_4800_4x8
    (4800 MT/s) can be 19.2GB/s.
    """

    # For 4800 MT/s
    # Source: JESD79-5C.01 Table 285: DDR5-4800
    tCK = "0.416ns"

    # 16 beats across an x32 interface translates to 8 clocks @ 2400 MHz
    # Source: JESD79-5C.01 Table 331: tCCD_S 8 nCK
    tBURST = "3.328ns"

    # DDR5-4800AN 34-34-34
    # Source: JESD79-5C.01 Table 285: 4800AN 34-34-34
    tRCD = "14.166ns"
    # CL = 34 nCK at this tCK (tAA(min) rounds up to CL nCK)
    tCL = "14.144ns"
    # Source: JESD79-5C.01 Table 285: CWL = CL-2
    # CWL = CL - 2 = 32 nCK
    tCWL = "13.312ns"
    # Source: JESD79-5C.01 Table 285: 4800AN 34-34-34
    tRP = "14.166ns"

    # RRD_S (different bank group) : 8nCK
    # Source: JESD79-5C.01 Table 331: tRRD_S 8 nCK
    tRRD = "3.328ns"

    # tFAW for 1KiB page is MAX(32 CK, 13.333ns)
    # Source: JESD79-5C.01 Table 331: tFAW 1 KB
    tXAW = "13.333ns"

    # tCCD_L_RTW = tCCD_S_RTW = 6 tCK (see DDR5_4400_4x8)
    # Source: JESD79-5C.01 Table 331 note 5, Table 37: 6 nCK
    tRTW = "2.496ns"

    # 2nCK
    # Source: JESD79-5C.01 Table 331: 2 nCK
    tPPD = "0.832ns"

    # self refresh exit to commands needing a locked DLL: tDLLK(min)
    # = 1536 nCK
    # Source: JESD79-5C.01 Table 56, Table 28
    tXSDLL = "638.976ns"


class DDR5_5600_4x8(DDR5_4400_4x8):
    """
    DDR5-5600 in a 4x8 configuration, with timings based
    on JEDEC JESD79-5C.01 (speed bin DDR5-5600AN, Tables 38, 287 and 332).
    Maximum bandwidth of DDR5_5600_4x8 (5600 MT/s) can be 22.4GB/s.
    """

    # For 5600 MT/s
    # Source: JESD79-5C.01 Table 287: DDR5-5600
    tCK = "0.357ns"

    # 16 beats across an x32 interface translates to 8 clocks @ 2800 MHz
    # Source: JESD79-5C.01 Table 332: tCCD_S 8 nCK
    tBURST = "2.856ns"

    # DDR5-5600AN 40-40-40 (Table 287)
    tRCD = "14.285ns"
    # CL = 40 nCK at this tCK (tAA(min) rounds up to CL nCK)
    tCL = "14.28ns"
    # Source: JESD79-5C.01 Table 287: CWL = CL-2
    # CWL = CL - 2 = 38 nCK
    tCWL = "13.566ns"
    # Source: JESD79-5C.01 Table 287: 5600AN 40-40-40
    tRP = "14.285ns"

    # RRD_S (different bank group) : 8nCK
    # Source: JESD79-5C.01 Table 332: tRRD_S 8 nCK
    tRRD = "2.856ns"

    # RRD_L (same bank group) is MAX(8nCK, 5ns) for 1KiB page (Table 332)
    tRRD_L = "5ns"

    # tFAW for 1KiB page is MAX(32 CK, 11.428ns) (Table 332)
    tXAW = "11.428ns"

    # tCCD_L_RTW = tCCD_S_RTW: JESD79-5C.01 Table 38 (Notes 2, 4) requires
    # tWPRE >= 3 tCK and tRPST = 1.5 tCK for 5600-6400 MT/s. With MR40 Read
    # DQS offset = 0: (CL - CWL) + 2 - 0 + (1.5 - 0.5) + 3 = 8 tCK
    # = 8 * 0.357 = 2.856ns
    tRTW = "2.856ns"

    # 2nCK (Table 332)
    tPPD = "0.714ns"

    # self refresh exit to commands needing a locked DLL: tDLLK(min)
    # = 1792 nCK
    # Source: JESD79-5C.01 Table 56, Table 28
    tXSDLL = "639.744ns"


# Maximum bandwidth of DDR5_6400_4x8 (6400 MT/s) can be 25.6GB/s
class DDR5_6400_4x8(DDR5_4400_4x8):
    # For 6400 MT/s
    # Source: JESD79-5C.01 Table 289: DDR5-6400
    tCK = "0.312ns"

    # 16 beats across an x32 interface translates to 8 clocks @ 3200 MHz
    # Source: JESD79-5C.01 Table 332: tCCD_S 8 nCK
    tBURST = "2.496ns"

    # Source: JESD79-5C.01 Table 289: 6400AN 46-46-46
    tRCD = "14.375ns"
    # CL = 46 nCK at this tCK (tAA(min) rounds up to CL nCK)
    tCL = "14.352ns"
    # Source: JESD79-5C.01 Table 289: CWL = CL-2
    # CWL = CL - 2 = 44 nCK
    tCWL = "13.728ns"
    # Source: JESD79-5C.01 Table 289: 6400AN 46-46-46
    tRP = "14.375ns"

    # RRD_S (different bank group) : 8nCK
    # Source: JESD79-5C.01 Table 332: tRRD_S 8 nCK
    tRRD = "2.496ns"

    # RRD_L (same bank group) is MAX(8nCK, 5ns) for 1KiB page
    # Source: JESD79-5C.01 Table 332: tRRD_L 1 KB
    tRRD_L = "5ns"

    # tFAW for 1KiB page is MAX(32 CK, 10.00ns)
    # Source: JESD79-5C.01 Table 332: tFAW 1 KB
    tXAW = "10ns"

    # tCCD_L_RTW = tCCD_S_RTW: JESD79-5C.01 Table 38 (Notes 2, 4, 7, 8) and
    # Micron ddr5_sdram_core.pdf (Notes 37, 38) require tWPRE >= 3 tCK and
    # tRPST = 1.5 tCK for 5200-6400 MT/s. With MR40 Read DQS offset = 0:
    # (CL - CWL) + 2 - 0 + (1.5 - 0.5) + 3 = 8 tCK = 8 * 0.312 = 2.496ns
    tRTW = "2.496ns"

    # 2nCK (JESD79-5C.01 Table 332)
    tPPD = "0.624ns"

    # self refresh exit to commands needing a locked DLL: tDLLK(min)
    # = 2048 nCK
    # Source: JESD79-5C.01 Table 56, Table 28
    tXSDLL = "638.976ns"


class DDR5_7200_4x8(DDR5_4400_4x8):
    """
    DDR5-7200 in a 4x8 configuration, with timings based
    on JEDEC JESD79-5C.01 (speed bin DDR5-7200AN, Tables 38, 291 and 333).
    Maximum bandwidth of DDR5_7200_4x8 (7200 MT/s) can be 28.8GB/s.
    """

    # For 7200 MT/s
    # Source: JESD79-5C.01 Table 291: DDR5-7200
    tCK = "0.277ns"

    # 16 beats across an x32 interface translates to 8 clocks @ 3600 MHz
    # Source: JESD79-5C.01 Table 333: tCCD_S 8 nCK
    tBURST = "2.216ns"

    # DDR5-7200AN 52-52-52 (Table 291)
    tRCD = "14.444ns"
    # CL = 52 nCK at this tCK (tAA(min) rounds up to CL nCK)
    tCL = "14.404ns"
    # Source: JESD79-5C.01 Table 291: CWL = CL-2
    # CWL = CL - 2 = 50 nCK
    tCWL = "13.85ns"
    # Source: JESD79-5C.01 Table 291: 7200AN 52-52-52
    tRP = "14.444ns"

    # RRD_S (different bank group) : 8nCK
    # Source: JESD79-5C.01 Table 333: tRRD_S 8 nCK
    tRRD = "2.216ns"

    # RRD_L (same bank group) is max(8nCK, 4.444ns) for 1KiB page (Table 333)
    tRRD_L = "4.444ns"

    # tFAW for 1KiB page is Max(32nCK, 8.888ns) (Table 333)
    tXAW = "8.888ns"

    # tCCD_S_WTR = CWL + WBL/2 + Max(4nCK, 2.222ns) (Table 333).
    # gem5 adds tCWL and tBURST itself.
    tWTR = "2.222ns"

    # tCCD_L_RTW = tCCD_S_RTW: JESD79-5C.01 Table 38 (Notes 2, 4) requires
    # tWPRE = 4 tCK and tRPST = 1.5 tCK for 6800-7200 MT/s. With MR40 Read
    # DQS offset = 0: (CL - CWL) + 2 - 0 + (1.5 - 0.5) + 4 = 9 tCK
    # = 9 * 0.277 = 2.493ns
    tRTW = "2.493ns"

    # 2nCK: Table 333 gives 2 nCK for 6800 and 7200 MT/s, 4 nCK from 7600
    tPPD = "0.554ns"

    # self refresh exit to commands needing a locked DLL: tDLLK(min)
    # = 2304 nCK
    # Source: JESD79-5C.01 Table 56, Table 28
    tXSDLL = "638.208ns"


# Maximum bandwidth of DDR5_8400_4x8 (8400 MT/s) can be 33.6GB/s
# Micron ddr5_sdram_core.pdf Rev. D gives the 8400AN core timings
# (Table 370) but leaves the 8000-8800 command table TBD;
# 8400 MT/s timings follow JEDEC JESD79-5C.01 (Tables 38, 294, 334).
class DDR5_8400_4x8(DDR5_4400_4x8):
    # For 8400 MT/s
    # Source: JESD79-5C.01 Table 294: DDR5-8400
    tCK = "0.238ns"

    # 16 beats across an x32 interface translates to 8 clocks @ 4200 MHz
    # Source: JESD79-5C.01 Table 334: tCCD_S 8 nCK
    tBURST = "1.904ns"

    # Source: JESD79-5C.01 Table 294: 8400AN 60-60-60
    tRCD = "14.285ns"
    # CL = 60 nCK at this tCK (tAA(min) rounds up to CL nCK)
    tCL = "14.28ns"
    # Source: JESD79-5C.01 Table 294: CWL = CL-2
    # CWL = CL - 2 = 58 nCK
    tCWL = "13.804ns"
    # Source: JESD79-5C.01 Table 294: 8400AN 60-60-60
    tRP = "14.285ns"

    # RRD_S (different bank group) : 8nCK (JESD79-5C.01 Table 334)
    tRRD = "1.904ns"

    # RRD_L (same bank group) for 1KiB page is max(8nCK, 4.000ns)
    # (JESD79-5C.01 Table 334; SK hynix 32Gb M-die Rev. 1.2 Table 324)
    tRRD_L = "4ns"

    # tFAW for 1KiB page is MAX(32 CK, 7.619ns) (JESD79-5C.01 Table 334)
    tXAW = "7.619ns"

    # tCCD_L_RTW = tCCD_S_RTW: JESD79-5C.01 Table 38 (Notes 2, 4, 6, 7, 8)
    # and Micron ddr5_sdram_core.pdf (Notes 37-39) require tWPRE = 4 tCK and
    # tRPST = 1.5 tCK for 6800-8800 MT/s. With MR40 Read DQS offset = 0:
    # (CL - CWL) + 2 - 0 + (1.5 - 0.5) + 4 = 9 tCK = 9 * 0.238 = 2.142ns
    tRTW = "2.142ns"

    # tCCD_S_WTR = CWL + WBL/2 + Max(4nCK, 1.904ns) at 8400 MT/s
    # (JESD79-5C.01 Table 334; SK hynix 32Gb M-die Rev. 1.2 Table 324).
    # gem5 adds tCWL and tBURST itself.
    tWTR = "1.904ns"

    # 4nCK for 8000-8800 MT/s (JESD79-5C.01 Table 334)
    tPPD = "0.952ns"

    # self refresh exit to commands needing a locked DLL: tDLLK(min)
    # = 2560 nCK
    # Source: JESD79-5C.01 Table 56, Table 28
    tXSDLL = "609.28ns"
