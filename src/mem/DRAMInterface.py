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

from m5.objects.MemCtrl import MemCtrl
from m5.objects.MemInterface import MemInterface
from m5.params import *
from m5.proxy import Self


# Enum for the page policy, either open, open_adaptive, close, or
# close_adaptive.
class PageManage(Enum):
    vals = ["open", "open_adaptive", "close", "close_adaptive"]


class DRAMInterface(MemInterface):
    type = "DRAMInterface"
    cxx_header = "mem/dram_interface.hh"
    cxx_class = "gem5::memory::DRAMInterface"

    # scheduler page policy
    page_policy = Param.PageManage("open_adaptive", "Page management policy")

    # enforce a limit on the number of accesses per row
    max_accesses_per_row = Param.Unsigned(
        16, "Max accesses per row before closing"
    )

    # default to 0 bank groups per rank, indicating bank group architecture
    # is not used
    # update per memory class when bank group architecture is supported
    bank_groups_per_rank = Param.Unsigned(0, "Number of bank groups per rank")

    # Enable DRAM powerdown states if True. This is False by default due to
    # performance being lower when enabled
    enable_dram_powerdown = Param.Bool(False, "Enable powerdown states")

    # For power modelling we need to know if the DRAM has a DLL or not
    dll = Param.Bool(True, "DRAM has DLL or not")

    # DRAMPower provides in addition to the core power, the possibility to
    # include RD/WR termination and IO power. This calculation assumes some
    # default values. The integration of DRAMPower with gem5 does not include
    # IO and RD/WR termination power by default. This might be added as an
    # additional feature in the future.

    # timing behaviour and constraints - all in nanoseconds

    # the amount of time in nanoseconds from issuing an activate command
    # to the data being available in the row buffer for a read
    tRCD = Param.Latency("RAS to Read CAS delay")

    # the amount of time in nanoseconds from issuing an activate command
    # to the data being available in the row buffer for a write
    tRCD_WR = Param.Latency(Self.tRCD, "RAS to Write CAS delay")

    # the time from issuing a read command to seeing the actual data
    tCL = Param.Latency("Read CAS latency")

    # the time from issuing a write command to seeing the actual data
    tCWL = Param.Latency(Self.tCL, "Write CAS latency")

    # minimum time between a precharge and subsequent activate
    tRP = Param.Latency("Row precharge time")

    # minimum time between an activate and a precharge to the same row
    tRAS = Param.Latency("ACT to PRE delay")

    # minimum time between a write data transfer and a precharge
    tWR = Param.Latency("Write recovery time")

    # minimum time between a read and precharge command
    tRTP = Param.Latency("Read to precharge")

    # tBURST_MAX is the column array cycle delay required before next access,
    # which could be greater than tBURST when the memory access time is greater
    # than tBURST
    tBURST_MAX = Param.Latency(Self.tBURST, "Column access delay")

    # tBURST_MIN is the minimum delay between bursts, which could be less than
    # tBURST when interleaving is supported
    tBURST_MIN = Param.Latency(Self.tBURST, "Minimim delay between bursts")

    # CAS-to-CAS delay for bursts to the same bank group
    # only utilized with bank group architectures; set to 0 for default case
    # tBURST is equivalent to tCCD_S; no explicit parameter required
    # for CAS-to-CAS delay for bursts to different bank groups
    tCCD_L = Param.Latency("0ns", "Same bank group CAS to CAS delay")

    # Write-to-Write delay for bursts to the same bank group
    # only utilized with bank group architectures; set to 0 for default case
    # This will be used to enable different same bank group delays
    # for writes versus reads
    tCCD_L_WR = Param.Latency(
        Self.tCCD_L, "Same bank group Write to Write delay"
    )

    # time taken to complete one refresh cycle (N rows in all banks)
    tRFC = Param.Latency("Refresh cycle time")

    # refresh command interval, how often a "ref" command needs
    # to be sent. It is 7.8 us for a 64ms refresh requirement
    tREFI = Param.Latency("Refresh command interval")

    # write-to-read, same rank turnaround penalty for same bank group
    tWTR_L = Param.Latency(
        Self.tWTR,
        "Write to read, same rank switching time, same bank group",
    )

    # minimum precharge to precharge delay time
    tPPD = Param.Latency("0ns", "PRE to PRE delay")

    # maximum delay between two-cycle ACT command phases
    tAAD = Param.Latency(
        Self.tCK, "Maximum delay between two-cycle ACT commands"
    )

    two_cycle_activate = Param.Bool(
        False, "Two cycles required to send activate"
    )
    two_cycle_rdwr = Param.Bool(False, "Two cycles required to send RD/WR")

    # minimum row activate to row activate delay time
    tRRD = Param.Latency("ACT to ACT delay")

    # only utilized with bank group architectures; set to 0 for default case
    tRRD_L = Param.Latency("0ns", "Same bank group ACT to ACT delay")

    # time window in which a maximum number of activates are allowed
    # to take place, set to 0 to disable
    tXAW = Param.Latency("X activation window")
    activation_limit = Param.Unsigned("Max number of activates in window")

    # time to exit power-down mode
    # Exit power-down to next valid command delay
    tXP = Param.Latency("0ns", "Power-up Delay")

    # Exit Powerdown to commands requiring a locked DLL
    tXPDLL = Param.Latency("0ns", "Power-up Delay with locked DLL")

    # time to exit self-refresh mode
    tXS = Param.Latency("0ns", "Self-refresh exit latency")

    # time to exit self-refresh mode with locked DLL
    tXSDLL = Param.Latency("0ns", "Self-refresh exit latency DLL")

    # number of data beats per clock. with DDR, default is 2, one per edge
    # used in drampower.cc
    beats_per_clock = Param.Unsigned(2, "Data beats per clock")

    data_clock_sync = Param.Bool(False, "Synchronization commands required")

    # Currently rolled into other params
    ######################################################################

    # tRC  - assumed to be tRAS + tRP

    # Power Behaviour and Constraints
    # DRAMs like LPDDR and WideIO have 2 external voltage domains. These are
    # defined as VDD and VDD2. Each current is defined for each voltage domain
    # separately. For example, current IDD0 is active-precharge current for
    # voltage domain VDD and current IDD02 is active-precharge current for
    # voltage domain VDD2.
    # By default all currents are set to 0mA. Users who are only interested in
    # the performance of DRAMs can leave them at 0.

    # Operating 1 Bank Active-Precharge current
    IDD0 = Param.Current("0mA", "Active precharge current")

    # Operating 1 Bank Active-Precharge current multiple voltage Range
    IDD02 = Param.Current("0mA", "Active precharge current VDD2")

    # Precharge Power-down Current: Slow exit
    IDD2P0 = Param.Current("0mA", "Precharge Powerdown slow")

    # Precharge Power-down Current: Slow exit multiple voltage Range
    IDD2P02 = Param.Current("0mA", "Precharge Powerdown slow VDD2")

    # Precharge Power-down Current: Fast exit
    IDD2P1 = Param.Current("0mA", "Precharge Powerdown fast")

    # Precharge Power-down Current: Fast exit multiple voltage Range
    IDD2P12 = Param.Current("0mA", "Precharge Powerdown fast VDD2")

    # Precharge Standby current
    IDD2N = Param.Current("0mA", "Precharge Standby current")

    # Precharge Standby current multiple voltage range
    IDD2N2 = Param.Current("0mA", "Precharge Standby current VDD2")

    # Active Power-down current: slow exit
    IDD3P0 = Param.Current("0mA", "Active Powerdown slow")

    # Active Power-down current: slow exit multiple voltage range
    IDD3P02 = Param.Current("0mA", "Active Powerdown slow VDD2")

    # Active Power-down current : fast exit
    IDD3P1 = Param.Current("0mA", "Active Powerdown fast")

    # Active Power-down current : fast exit multiple voltage range
    IDD3P12 = Param.Current("0mA", "Active Powerdown fast VDD2")

    # Active Standby current
    IDD3N = Param.Current("0mA", "Active Standby current")

    # Active Standby current multiple voltage range
    IDD3N2 = Param.Current("0mA", "Active Standby current VDD2")

    # Burst Read Operating Current
    IDD4R = Param.Current("0mA", "READ current")

    # Burst Read Operating Current multiple voltage range
    IDD4R2 = Param.Current("0mA", "READ current VDD2")

    # Burst Write Operating Current
    IDD4W = Param.Current("0mA", "WRITE current")

    # Burst Write Operating Current multiple voltage range
    IDD4W2 = Param.Current("0mA", "WRITE current VDD2")

    # Refresh Current
    IDD5 = Param.Current("0mA", "Refresh current")

    # Refresh Current multiple voltage range
    IDD52 = Param.Current("0mA", "Refresh current VDD2")

    # Self-Refresh Current
    IDD6 = Param.Current("0mA", "Self-refresh Current")

    # Self-Refresh Current multiple voltage range
    IDD62 = Param.Current("0mA", "Self-refresh Current VDD2")

    # Main voltage range of the DRAM
    VDD = Param.Voltage("0V", "Main Voltage Range")

    # Second voltage range defined by some DRAMs
    VDD2 = Param.Voltage("0V", "2nd Voltage Range")

    def controller(self):
        """
        Instantiate the memory controller and bind it to
        the current interface.
        """
        controller = MemCtrl()
        controller.dram = self
        return controller


# A single DDR3-1600 x64 channel (one command and address bus), with
# timings based on a DDR3-1600 4 Gbit datasheet (Micron MT41J512M8) in
# an 8x8 configuration.
class DDR3_1600_8x8(DRAMInterface):
    # size of device in bytes
    device_size = "512MiB"

    # 8x8 configuration, 8 devices each with an 8-bit interface
    device_bus_width = 8

    # DDR3 is a BL8 device
    burst_length = 8

    # Each device has a page (row buffer) size of 1 Kibibyte (1KiB columns x8)
    device_rowbuffer_size = "1KiB"

    # 8x8 configuration, so 8 devices
    devices_per_rank = 8

    # Use two ranks
    ranks_per_channel = 2

    # DDR3 has 8 banks in all configurations
    banks_per_rank = 8

    # 800 MHz
    tCK = "1.25ns"

    # 8 beats across an x64 interface translates to 4 clocks @ 800 MHz
    tBURST = "5ns"

    # DDR3-1600 11-11-11
    tRCD = "13.75ns"
    tCL = "13.75ns"
    tRP = "13.75ns"
    tRAS = "35ns"
    tRRD = "6ns"
    tXAW = "30ns"
    activation_limit = 4
    tRFC = "260ns"

    tWR = "15ns"

    # Greater of 4 CK or 7.5 ns
    tWTR = "7.5ns"

    # Greater of 4 CK or 7.5 ns
    tRTP = "7.5ns"

    # Default same rank rd-to-wr bus turnaround to 2 CK, @800 MHz = 2.5 ns
    tRTW = "2.5ns"

    # Default different rank bus delay to 2 CK, @800 MHz = 2.5 ns
    tCS = "2.5ns"

    # <=85C, half for >85C
    tREFI = "7.8us"

    # active powerdown and precharge powerdown exit time
    tXP = "6ns"

    # self refresh exit time
    tXS = "270ns"

    # Current values from datasheet Die Rev E,J
    IDD0 = "55mA"
    IDD2N = "32mA"
    IDD3N = "38mA"
    IDD4W = "125mA"
    IDD4R = "157mA"
    IDD5 = "235mA"
    IDD3P1 = "38mA"
    IDD2P1 = "32mA"
    IDD6 = "20mA"
    VDD = "1.5V"


# A single HMC-2500 x32 model based on:
# [1] DRAMSpec: a high-level DRAM bank modelling tool
# developed at the University of Kaiserslautern. This high level tool
# uses RC (resistance-capacitance) and CV (capacitance-voltage) models to
# estimate the DRAM bank latency and power numbers.
# [2] High performance AXI-4.0 based interconnect for extensible smart memory
# cubes (E. Azarkhish et. al)
# Assumed for the HMC model is a 30 nm technology node.
# The modelled HMC consists of 4 Gbit layers which sum up to 2GiB of memory (4
# layers).
# Each layer has 16 vaults and each vault consists of 2 banks per layer.
# In order to be able to use the same controller used for 2D DRAM generations
# for HMC, the following analogy is done:
# Channel (DDR) => Vault (HMC)
# device_size (DDR) => size of a single layer in a vault
# ranks per channel (DDR) => number of layers
# banks per rank (DDR) => banks per layer
# devices per rank (DDR) => devices per layer ( 1 for HMC).
# The parameters for which no input is available are inherited from the DDR3
# configuration.
# This configuration includes the latencies from the DRAM to the logic layer
# of the HMC
class HMC_2500_1x32(DDR3_1600_8x8):
    # size of device
    # two banks per device with each bank 4MiB [2]
    device_size = "8MiB"

    # 1x32 configuration, 1 device with 32 TSVs [2]
    device_bus_width = 32

    # HMC is a BL8 device [2]
    burst_length = 8

    # Each device has a page (row buffer) size of 256 bytes [2]
    device_rowbuffer_size = "256B"

    # 1x32 configuration, so 1 device [2]
    devices_per_rank = 1

    # 4 layers so 4 ranks [2]
    ranks_per_channel = 4

    # HMC has 2 banks per layer [2]
    # Each layer represents a rank. With 4 layers and 8 banks in total, each
    # layer has 2 banks; thus 2 banks per rank.
    banks_per_rank = 2

    # 1250 MHz [2]
    tCK = "0.8ns"

    # 8 beats across an x32 interface translates to 4 clocks @ 1250 MHz
    tBURST = "3.2ns"

    # Values using DRAMSpec HMC model [1]
    tRCD = "10.2ns"
    tCL = "9.9ns"
    tRP = "7.7ns"
    tRAS = "21.6ns"

    # tRRD depends on the power supply network for each vendor.
    # We assume a tRRD of a double bank approach to be equal to 4 clock
    # cycles (Assumption)
    tRRD = "3.2ns"

    # activation limit is set to 0 since there are only 2 banks per vault
    # layer.
    activation_limit = 0

    # Values using DRAMSpec HMC model [1]
    tRFC = "59ns"
    tWR = "8ns"
    tRTP = "4.9ns"

    # Default different rank bus delay assumed to 1 CK for TSVs, @1250 MHz =
    # 0.8 ns (Assumption)
    tCS = "0.8ns"

    # Value using DRAMSpec HMC model [1]
    tREFI = "3.9us"

    # The default page policy in the vault controllers is simple closed page
    # [2] nevertheless 'close' policy opens and closes the row multiple times
    # for bursts largers than 32Bytes. For this reason we use 'close_adaptive'
    page_policy = "close_adaptive"

    # RoCoRaBaCh resembles the default address mapping in HMC
    addr_mapping = "RoCoRaBaCh"

    # These parameters do not directly correlate with buffer_size in real
    # hardware. Nevertheless, their value has been tuned to achieve a
    # bandwidth similar to the cycle-accurate model in [2]
    write_buffer_size = 32
    read_buffer_size = 32

    def controller(self):
        """
        Instantiate the memory controller and bind it to
        the current interface.
        """
        controller = MemCtrl(
            min_writes_per_switch=8,
            static_backend_latency="4ns",
            static_frontend_latency="4ns",
        )
        controller.dram = self
        return controller


# A single DDR3-2133 x64 channel refining a selected subset of the
# options for the DDR-1600 configuration, based on the same DDR3-1600
# 4 Gbit datasheet (Micron MT41J512M8). Most parameters are kept
# consistent across the two configurations.
class DDR3_2133_8x8(DDR3_1600_8x8):
    # 1066 MHz
    tCK = "0.938ns"

    # 8 beats across an x64 interface translates to 4 clocks @ 1066 MHz
    tBURST = "3.752ns"

    # DDR3-2133 14-14-14
    tRCD = "13.09ns"
    tCL = "13.09ns"
    tRP = "13.09ns"
    tRAS = "33ns"
    tRRD = "5ns"
    tXAW = "25ns"

    # Current values from datasheet
    IDD0 = "70mA"
    IDD2N = "37mA"
    IDD3N = "44mA"
    IDD4W = "157mA"
    IDD4R = "191mA"
    IDD5 = "250mA"
    IDD3P1 = "44mA"
    IDD2P1 = "43mA"
    IDD6 = "20mA"
    VDD = "1.5V"


# A single DDR4-2400 x64 channel (one command and address bus), with
# timings based on a DDR4-2400 8 Gbit datasheet (Micron MT40A2G4)
# in an 16x4 configuration.
# Total channel capacity is 32GiB
# 16 devices/rank * 2 ranks/channel * 1GiB/device = 32GiB/channel
class DDR4_2400_16x4(DRAMInterface):
    # size of device
    device_size = "1GiB"

    # 16x4 configuration, 16 devices each with a 4-bit interface
    device_bus_width = 4

    # DDR4 is a BL8 device
    burst_length = 8

    # Each device has a page (row buffer) size of 512 byte (1K columns x4)
    device_rowbuffer_size = "512B"

    # 16x4 configuration, so 16 devices
    devices_per_rank = 16

    # Match our DDR3 configurations which is dual rank
    ranks_per_channel = 2

    # DDR4 has 2 (x16) or 4 (x4 and x8) bank groups
    # Set to 4 for x4 case
    bank_groups_per_rank = 4

    # DDR4 has 16 banks(x4,x8) and 8 banks(x16) (4 bank groups in all
    # configurations). Currently we do not capture the additional
    # constraints incurred by the bank groups
    banks_per_rank = 16

    # override the default buffer sizes and go for something larger to
    # accommodate the larger bank count
    write_buffer_size = 128
    read_buffer_size = 64

    # 1200 MHz
    tCK = "0.833ns"

    # 8 beats across an x64 interface translates to 4 clocks @ 1200 MHz
    # tBURST is equivalent to the CAS-to-CAS delay (tCCD)
    # With bank group architectures, tBURST represents the CAS-to-CAS
    # delay for bursts to different bank groups (tCCD_S)
    tBURST = "3.332ns"

    # @2400 data rate, tCCD_L is 6 CK
    # CAS-to-CAS delay for bursts to the same bank group
    # tBURST is equivalent to tCCD_S; no explicit parameter required
    # for CAS-to-CAS delay for bursts to different bank groups
    tCCD_L = "5ns"

    # DDR4-2400 17-17-17
    tRCD = "14.16ns"
    tCL = "14.16ns"
    tRP = "14.16ns"
    tRAS = "32ns"

    # RRD_S (different bank group) for 512B page is MAX(4 CK, 3.3ns)
    tRRD = "3.332ns"

    # RRD_L (same bank group) for 512B page is MAX(4 CK, 4.9ns)
    tRRD_L = "4.9ns"

    # tFAW for 512B page is MAX(16 CK, 13ns)
    tXAW = "13.328ns"
    activation_limit = 4
    # tRFC is 350ns
    tRFC = "350ns"

    tWR = "15ns"

    # Here using the average of WTR_S and WTR_L
    tWTR = "5ns"

    # Greater of 4 CK or 7.5 ns
    tRTP = "7.5ns"

    # Default same rank rd-to-wr bus turnaround to 2 CK, @1200 MHz = 1.666 ns
    tRTW = "1.666ns"

    # Default different rank bus delay to 2 CK, @1200 MHz = 1.666 ns
    tCS = "1.666ns"

    # <=85C, half for >85C
    tREFI = "7.8us"

    # active powerdown and precharge powerdown exit time
    tXP = "6ns"

    # self refresh exit time
    # exit delay to ACT, PRE, PREALL, REF, SREF Enter, and PD Enter is:
    # tRFC + 10ns = 340ns
    tXS = "340ns"

    # Current values from datasheet
    IDD0 = "43mA"
    IDD02 = "3mA"
    IDD2N = "34mA"
    IDD3N = "38mA"
    IDD3N2 = "3mA"
    IDD4W = "103mA"
    IDD4R = "110mA"
    IDD5 = "250mA"
    IDD3P1 = "32mA"
    IDD2P1 = "25mA"
    IDD6 = "30mA"
    VDD = "1.2V"
    VDD2 = "2.5V"


# A single DDR4-2400 x64 channel (one command and address bus), with
# timings based on a DDR4-2400 8 Gbit datasheet (Micron MT40A1G8)
# in an 8x8 configuration.
# Total channel capacity is 16GiB
# 8 devices/rank * 2 ranks/channel * 1GiB/device = 16GiB/channel
class DDR4_2400_8x8(DDR4_2400_16x4):
    # 8x8 configuration, 8 devices each with an 8-bit interface
    device_bus_width = 8

    # Each device has a page (row buffer) size of 1 Kbyte (1K columns x8)
    device_rowbuffer_size = "1KiB"

    # 8x8 configuration, so 8 devices
    devices_per_rank = 8

    # RRD_L (same bank group) for 1K page is MAX(4 CK, 4.9ns)
    tRRD_L = "4.9ns"

    tXAW = "21ns"

    # Current values from datasheet
    IDD0 = "48mA"
    IDD3N = "43mA"
    IDD4W = "123mA"
    IDD4R = "135mA"
    IDD3P1 = "37mA"


# A single DDR4-2400 x64 channel (one command and address bus), with
# timings based on a DDR4-2400 8 Gbit datasheet (Micron MT40A512M16)
# in an 4x16 configuration.
# Total channel capacity is 4GiB
# 4 devices/rank * 1 ranks/channel * 1GiB/device = 4GiB/channel
class DDR4_2400_4x16(DDR4_2400_16x4):
    # 4x16 configuration, 4 devices each with an 16-bit interface
    device_bus_width = 16

    # Each device has a page (row buffer) size of 2 Kbyte (1K columns x16)
    device_rowbuffer_size = "2KiB"

    # 4x16 configuration, so 4 devices
    devices_per_rank = 4

    # Single rank for x16
    ranks_per_channel = 1

    # DDR4 has 2 (x16) or 4 (x4 and x8) bank groups
    # Set to 2 for x16 case
    bank_groups_per_rank = 2

    # DDR4 has 16 banks(x4,x8) and 8 banks(x16) (4 bank groups in all
    # configurations). Currently we do not capture the additional
    # constraints incurred by the bank groups
    banks_per_rank = 8

    # RRD_S (different bank group) for 2K page is MAX(4 CK, 5.3ns)
    tRRD = "5.3ns"

    # RRD_L (same bank group) for 2K page is MAX(4 CK, 6.4ns)
    tRRD_L = "6.4ns"

    tXAW = "30ns"

    # Current values from datasheet
    IDD0 = "80mA"
    IDD02 = "4mA"
    IDD2N = "34mA"
    IDD3N = "47mA"
    IDD4W = "228mA"
    IDD4R = "243mA"
    IDD5 = "280mA"
    IDD3P1 = "41mA"


# A single LPDDR2-S4 x32 interface (one command/address bus), with
# default timings based on a LPDDR2-1066 4 Gbit part (Micron MT42L128M32D1)
# in a 1x32 configuration.
class LPDDR2_S4_1066_1x32(DRAMInterface):
    # No DLL in LPDDR2
    dll = False

    # size of device
    device_size = "512MiB"

    # 1x32 configuration, 1 device with a 32-bit interface
    device_bus_width = 32

    # LPDDR2_S4 is a BL4 and BL8 device
    burst_length = 8

    # Each device has a page (row buffer) size of 1KiB
    # (this depends on the memory density)
    device_rowbuffer_size = "1KiB"

    # 1x32 configuration, so 1 device
    devices_per_rank = 1

    # Use a single rank
    ranks_per_channel = 1

    # LPDDR2-S4 has 8 banks in all configurations
    banks_per_rank = 8

    # 533 MHz
    tCK = "1.876ns"

    # Fixed at 15 ns
    tRCD = "15ns"

    # 8 CK read latency, 4 CK write latency @ 533 MHz, 1.876 ns cycle time
    tCL = "15ns"

    # Pre-charge one bank 15 ns (all banks 18 ns)
    tRP = "15ns"

    tRAS = "42ns"
    tWR = "15ns"

    tRTP = "7.5ns"

    # 8 beats across an x32 DDR interface translates to 4 clocks @ 533 MHz.
    # Note this is a BL8 DDR device.
    # Requests larger than 32 bytes are broken down into multiple requests
    # in the controller
    tBURST = "7.5ns"

    # LPDDR2-S4, 4 Gbit
    tRFC = "130ns"
    tREFI = "3.9us"

    # active powerdown and precharge powerdown exit time
    tXP = "7.5ns"

    # self refresh exit time
    tXS = "140ns"

    # Irrespective of speed grade, tWTR is 7.5 ns
    tWTR = "7.5ns"

    # Default same rank rd-to-wr bus turnaround to 2 CK, @533 MHz = 3.75 ns
    tRTW = "3.75ns"

    # Default different rank bus delay to 2 CK, @533 MHz = 3.75 ns
    tCS = "3.75ns"

    # Activate to activate irrespective of density and speed grade
    tRRD = "10.0ns"

    # Irrespective of density, tFAW is 50 ns
    tXAW = "50ns"
    activation_limit = 4

    # Current values from datasheet
    IDD0 = "15mA"
    IDD02 = "70mA"
    IDD2N = "2mA"
    IDD2N2 = "30mA"
    IDD3N = "2.5mA"
    IDD3N2 = "30mA"
    IDD4W = "10mA"
    IDD4W2 = "190mA"
    IDD4R = "3mA"
    IDD4R2 = "220mA"
    IDD5 = "40mA"
    IDD52 = "150mA"
    IDD3P1 = "1.2mA"
    IDD3P12 = "8mA"
    IDD2P1 = "0.6mA"
    IDD2P12 = "0.8mA"
    IDD6 = "1mA"
    IDD62 = "3.2mA"
    VDD = "1.8V"
    VDD2 = "1.2V"


# A single WideIO x128 interface (one command and address bus), with
# default timings based on an estimated WIO-200 8 Gbit part.
class WideIO_200_1x128(DRAMInterface):
    # No DLL for WideIO
    dll = False

    # size of device
    device_size = "1024MiB"

    # 1x128 configuration, 1 device with a 128-bit interface
    device_bus_width = 128

    # This is a BL4 device
    burst_length = 4

    # Each device has a page (row buffer) size of 4KB
    # (this depends on the memory density)
    device_rowbuffer_size = "4KiB"

    # 1x128 configuration, so 1 device
    devices_per_rank = 1

    # Use one rank for a one-high die stack
    ranks_per_channel = 1

    # WideIO has 4 banks in all configurations
    banks_per_rank = 4

    # 200 MHz
    tCK = "5ns"

    # WIO-200
    tRCD = "18ns"
    tCL = "18ns"
    tRP = "18ns"
    tRAS = "42ns"
    tWR = "15ns"
    # Read to precharge is same as the burst
    tRTP = "20ns"

    # 4 beats across an x128 SDR interface translates to 4 clocks @ 200 MHz.
    # Note this is a BL4 SDR device.
    tBURST = "20ns"

    # WIO 8 Gb
    tRFC = "210ns"

    # WIO 8 Gb, <=85C, half for >85C
    tREFI = "3.9us"

    # Greater of 2 CK or 15 ns, 2 CK @ 200 MHz = 10 ns
    tWTR = "15ns"

    # Default same rank rd-to-wr bus turnaround to 2 CK, @200 MHz = 10 ns
    tRTW = "10ns"

    # Default different rank bus delay to 2 CK, @200 MHz = 10 ns
    tCS = "10ns"

    # Activate to activate irrespective of density and speed grade
    tRRD = "10.0ns"

    # Two instead of four activation window
    tXAW = "50ns"
    activation_limit = 2

    # The WideIO specification does not provide current information


# A single LPDDR3 x32 interface (one command/address bus), with
# default timings based on a LPDDR3-1600 4 Gbit part (Micron
# EDF8132A1MC) in a 1x32 configuration.
class LPDDR3_1600_1x32(DRAMInterface):
    # No DLL for LPDDR3
    dll = False

    # size of device
    device_size = "512MiB"

    # 1x32 configuration, 1 device with a 32-bit interface
    device_bus_width = 32

    # LPDDR3 is a BL8 device
    burst_length = 8

    # Each device has a page (row buffer) size of 4KB
    device_rowbuffer_size = "4KiB"

    # 1x32 configuration, so 1 device
    devices_per_rank = 1

    # Technically the datasheet is a dual-rank package, but for
    # comparison with the LPDDR2 config we stick to a single rank
    ranks_per_channel = 1

    # LPDDR3 has 8 banks in all configurations
    banks_per_rank = 8

    # 800 MHz
    tCK = "1.25ns"

    tRCD = "18ns"

    # 12 CK read latency, 6 CK write latency @ 800 MHz, 1.25 ns cycle time
    tCL = "15ns"

    tRAS = "42ns"
    tWR = "15ns"

    # Greater of 4 CK or 7.5 ns, 4 CK @ 800 MHz = 5 ns
    tRTP = "7.5ns"

    # Pre-charge one bank 18 ns (all banks 21 ns)
    tRP = "18ns"

    # 8 beats across a x32 DDR interface translates to 4 clocks @ 800 MHz.
    # Note this is a BL8 DDR device.
    # Requests larger than 32 bytes are broken down into multiple requests
    # in the controller
    tBURST = "5ns"

    # LPDDR3, 4 Gb
    tRFC = "130ns"
    tREFI = "3.9us"

    # active powerdown and precharge powerdown exit time
    tXP = "7.5ns"

    # self refresh exit time
    tXS = "140ns"

    # Irrespective of speed grade, tWTR is 7.5 ns
    tWTR = "7.5ns"

    # Default same rank rd-to-wr bus turnaround to 2 CK, @800 MHz = 2.5 ns
    tRTW = "2.5ns"

    # Default different rank bus delay to 2 CK, @800 MHz = 2.5 ns
    tCS = "2.5ns"

    # Activate to activate irrespective of density and speed grade
    tRRD = "10.0ns"

    # Irrespective of size, tFAW is 50 ns
    tXAW = "50ns"
    activation_limit = 4

    # Current values from datasheet
    IDD0 = "8mA"
    IDD02 = "60mA"
    IDD2N = "0.8mA"
    IDD2N2 = "26mA"
    IDD3N = "2mA"
    IDD3N2 = "34mA"
    IDD4W = "2mA"
    IDD4W2 = "190mA"
    IDD4R = "2mA"
    IDD4R2 = "230mA"
    IDD5 = "28mA"
    IDD52 = "150mA"
    IDD3P1 = "1.4mA"
    IDD3P12 = "11mA"
    IDD2P1 = "0.8mA"
    IDD2P12 = "1.8mA"
    IDD6 = "0.5mA"
    IDD62 = "1.8mA"
    VDD = "1.8V"
    VDD2 = "1.2V"


# A single GDDR5 x64 interface, with
# default timings based on a GDDR5-4000 1 Gbit part (SK Hynix
# H5GQ1H24AFR) in a 2x32 configuration.
class GDDR5_4000_2x32(DRAMInterface):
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


# A single GDDR6 x16 channel at 16 Gbps/pin (2.0 GHz CK), one of the
# two independent channels of an 8 Gb device. Architecture from JEDEC
# JESD250D (February 2021); timings from the Samsung K4Z80325BC 8 Gb
# GDDR6 C-die datasheet (Rev. 1.3, January 2020), speed grade HC16.
#
# JESD250D leaves all core timings to the vendor (Table 73). The
# datasheet gives no read or write latency per speed, only the ranges
# (RL 9 to 31, WL 5 to 8 tCK); RL = tRCDRD and WL = 7 tCK are
# assumptions, as in GDDR5_4000_2x32.
class GDDR6_16000_1x16(DRAMInterface):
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


# A single GDDR7 x8 channel at 28 Gbps (PAM3, 7 GHz WCK, 1.75 GHz CK4),
# one of the four independent channels of a 16 Gb device, based on
# JEDEC JESD239F (2026) and on GDDR6_16000_1x16.
#
# JESD239F defines the architecture, tCCD, tCCDSB, tPPD, tREFI and tXS.
# It leaves the core timings and the read and write latencies to the
# vendor (Tables 150 to 152), and no GDDR7 datasheet with timings is
# public; those are inherited from GDDR6_16000_1x16. GDDR7 has no bank
# groups but same-bank limits (tCCDSB, tWTRSB, tRTPSB); they are
# modelled as 16 bank groups of one bank each.
class GDDR7_28000_1x8(GDDR6_16000_1x16):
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


# A single HBM x128 interface (one command and address bus), with
# default timings based on data publicly released
# ("HBM: Memory Solution for High Performance Processors", MemCon, 2014),
# IDD measurement values, and by extrapolating data from other classes.
# Architecture values based on published HBM spec
# A 4H stack is defined, 2Gb per die for a total of 1GiB of memory.
class HBM_1000_4H_1x128(DRAMInterface):
    # HBM gen1 supports up to 8 128-bit physical channels
    # Configuration defines a single channel, with the capacity
    # set to (full_ stack_capacity / 8) based on 2Gb dies
    # To use all 8 channels, set 'channels' parameter to 8 in
    # system configuration

    # 128-bit interface legacy mode
    device_bus_width = 128

    # HBM supports BL4 and BL2 (legacy mode only)
    burst_length = 4

    # size of channel in bytes, 4H stack of 2Gb dies is 1GiB per stack;
    # with 8 channels, 128MiB per channel
    device_size = "128MiB"

    device_rowbuffer_size = "2KiB"

    # 1x128 configuration
    devices_per_rank = 1

    # HBM does not have a CS pin; set rank to 1
    ranks_per_channel = 1

    # HBM has 8 or 16 banks depending on capacity
    # 2Gb dies have 8 banks
    banks_per_rank = 8

    # depending on frequency, bank groups may be required
    # will always have 4 bank groups when enabled
    # current specifications do not define the minimum frequency for
    # bank group architecture
    # setting bank_groups_per_rank to 0 to disable until range is defined
    bank_groups_per_rank = 0

    # 500 MHz for 1Gbps DDR data rate
    tCK = "2ns"

    # use values from IDD measurement in JEDEC spec
    # use tRP value for tRCD and tCL similar to other classes
    tRP = "15ns"
    tRCD = "15ns"
    tCL = "15ns"
    tRAS = "33ns"

    # BL2 and BL4 supported, default to BL4
    # DDR @ 500 MHz means 4 * 2ns / 2 = 4ns
    tBURST = "4ns"

    # value for 2Gb device from JEDEC spec
    tRFC = "160ns"

    # value for 2Gb device from JEDEC spec
    tREFI = "3.9us"

    # extrapolate the following from LPDDR configs, using ns values
    # to minimize burst length, prefetch differences
    tWR = "18ns"
    tRTP = "7.5ns"
    tWTR = "10ns"

    # start with 2 cycles turnaround, similar to other memory classes
    # could be more with variations across the stack
    tRTW = "4ns"

    # single rank device, set to 0
    tCS = "0ns"

    # from MemCon example, tRRD is 4ns with 2ns tCK
    tRRD = "4ns"

    # from MemCon example, tFAW is 30ns with 2ns tCK
    tXAW = "30ns"
    activation_limit = 4

    # 4tCK
    tXP = "8ns"

    # start with tRFC + tXP -> 160ns + 8ns = 168ns
    tXS = "168ns"


# A single HBM x64 interface (one command and address bus), with
# default timings based on HBM gen1 and data publicly released
# A 4H stack is defined, 8Gb per die for a total of 4GiB of memory.
# Note: This defines a pseudo-channel with a unique controller
# instantiated per pseudo-channel
# Stay at same IO rate (1Gbps) to maintain timing relationship with
# HBM gen1 class (HBM_1000_4H_x128) where possible
class HBM_1000_4H_1x64(HBM_1000_4H_1x128):
    # For HBM gen2 with pseudo-channel mode, configure 2X channels.
    # Configuration defines a single pseudo channel, with the capacity
    # set to (full_ stack_capacity / 16) based on 8Gb dies
    # To use all 16 pseudo channels, set 'channels' parameter to 16 in
    # system configuration

    # 64-bit pseudo-channle interface
    device_bus_width = 64

    # HBM pseudo-channel only supports BL4
    burst_length = 4

    # size of channel in bytes, 4H stack of 8Gb dies is 4GiB per stack;
    # with 16 channels, 256MiB per channel
    device_size = "256MiB"

    # page size is halved with pseudo-channel; maintaining the same same number
    # of rows per pseudo-channel with 2X banks across 2 channels
    device_rowbuffer_size = "1KiB"

    # HBM has 8 or 16 banks depending on capacity
    # Starting with 4Gb dies, 16 banks are defined
    banks_per_rank = 16

    # reset tRFC for larger, 8Gb device
    # use HBM1 4Gb value as a starting point
    tRFC = "260ns"

    # start with tRFC + tXP -> 160ns + 8ns = 168ns
    tXS = "268ns"
    # Default different rank bus delay to 2 CK, @1000 MHz = 2 ns
    tCS = "2ns"
    tREFI = "3.9us"

    # active powerdown and precharge powerdown exit time
    tXP = "10ns"

    # self refresh exit time
    tXS = "65ns"


# A single HBM2 x64 interface (tested with HBMCtrl in gem5)
# to be used as a single pseudo channel. The timings are based
# on HBM gen2 specifications. 4H stack, 8Gb per die and total capacity
# of 4GiB.
class HBM_2000_4H_1x64(DRAMInterface):
    # 64-bit interface for a single pseudo channel
    device_bus_width = 64

    # HBM2 supports BL4
    burst_length = 4

    # size of channel in bytes, 4H stack of 8Gb dies is 4GiB per stack;
    # with 16 pseudo channels, 256MiB per pseudo channel
    device_size = "256MiB"

    device_rowbuffer_size = "1KiB"

    # 1x128 configuration
    devices_per_rank = 1

    ranks_per_channel = 1

    banks_per_rank = 16
    bank_groups_per_rank = 4

    # 1000 MHz for 2Gbps DDR data rate
    tCK = "1ns"

    tRP = "14ns"

    tCCD_L = "3ns"

    tRCD = "12ns"
    tRCD_WR = "6ns"
    tCL = "18ns"
    tCWL = "7ns"
    tRAS = "28ns"

    # BL4 in pseudo channel mode
    # DDR @ 1000 MHz means 4 * 1ns / 2 = 2ns
    tBURST = "2ns"

    # value for 2Gb device from JEDEC spec
    tRFC = "220ns"

    # value for 2Gb device from JEDEC spec
    tREFI = "3.9us"

    tWR = "14ns"
    tRTP = "5ns"
    tWTR = "4ns"
    tWTR_L = "9ns"
    tRTW = "18ns"

    # tAAD from RBus
    tAAD = "1ns"

    # single rank device, set to 0
    tCS = "0ns"

    tRRD = "4ns"
    tRRD_L = "6ns"

    # for a single pseudo channel
    tXAW = "16ns"
    activation_limit = 4

    # 4tCK
    tXP = "8ns"

    # start with tRFC + tXP -> 160ns + 8ns = 168ns
    tXS = "216ns"

    page_policy = "close_adaptive"

    read_buffer_size = 64
    write_buffer_size = 64

    two_cycle_activate = True


# A single HBM3 x64 pseudo-channel interface, anchored to
# JEDEC JESD238B.01 (April 2025). HBM3 introduces several
# changes over HBM2 that this preset captures:
#
#   * Native burst length BL=8 (JESD238B.01 Figure 32 onwards);
#     HBM2 pseudo-channel defaults to BL=4.
#   * 6.4 Gbps/pin base data rate (used by current production
#     silicon — e.g. NVIDIA H100 HBM3 stacks). The JESD238B.01
#     speed bins (Table 92) start at 6.8 Gbps; the 6.4 Gbps
#     point is the most widely deployed bin in shipping HBM3
#     parts, hence chosen here as the minimum-viable baseline.
#     tCK = 0.625 ns (1.6 GHz CK; WDQS at 3.2 GHz DDR).
#   * Per-bank Refresh (REFpb) is a first-class command; refresh
#     handling differs from HBM2 but the DRAMInterface side just
#     needs the matching tRFCpb / tRREFD timings. Controller-side
#     wiring is left to a follow-up HBMCtrl change.
#
# Total stack assumed: 16 channels x 2 pseudo-channels x 8H x
# 16 Gb/die = 16 GiB per stack -> 512 MiB per pseudo-channel.
# Tune ``device_size`` for other stack heights / die densities.
#
# Where JESD238B.01 leaves a parameter to the vendor datasheet,
# values are taken from public HBM3 6.4 Gbps part datasheets and
# marked accordingly so reviewers can refine.
class HBM_6400_8H_1x64(DRAMInterface):
    # 64-bit interface for a single pseudo-channel (DQ[31:0] on
    # PC0, DQ[63:32] on PC1; JESD238B.01 Table 94).
    device_bus_width = 64

    # HBM3 native burst length is 8 (JESD238B.01 Figure 32, 33,
    # 40, 41 — every read/write burst diagram uses BL=8).
    burst_length = 8

    # 8H x 16 Gb/die stack -> 8 Gb per channel -> 512 MiB per
    # pseudo-channel (16 channels x 2 PCs per stack).
    device_size = "512MiB"

    # Row buffer size: HBM3 retains the 1 KiB row (JESD238B.01
    # §3.2 — 32-bit DQ x BL=8 x 1024 columns per row segment).
    device_rowbuffer_size = "1KiB"

    devices_per_rank = 1

    ranks_per_channel = 1

    # 16 banks per pseudo-channel, organised as 4 bank groups
    # (JESD238B.01 §3.2 Table 5).
    banks_per_rank = 16
    bank_groups_per_rank = 4

    # 1.6 GHz CK for 6.4 Gbps/pin DDR data rate; tCK = 0.625 ns
    # (just outside the JESD238B.01 Table 92 6.8 Gbps speed bin
    # — chosen to match shipping HBM3 silicon as noted above).
    tCK = "0.625ns"

    # Row-access timings (JESD238B.01 Table 93). The spec leaves
    # MIN values for most row timings to the vendor datasheet;
    # values below are taken from publicly available HBM3
    # 6.4 Gbps datasheets (SK hynix, Samsung) and rounded to gem5
    # quantum granularity. Refine for a specific part.
    tRP = "14ns"
    tRCD = "14ns"
    tRCD_WR = "8ns"
    tCL = "18ns"
    tCWL = "8ns"
    tRAS = "29ns"

    # tCCD_L = max(4 nCK, 2.5 ns) per JESD238B.01 Table 93.
    # At tCK = 0.625 ns -> 4 nCK = 2.5 ns -> floor.
    tCCD_L = "2.5ns"

    # BL=8 at DDR -> 8/2 = 4 tCK on the data bus -> 2.5 ns.
    tBURST = "2.5ns"

    # tRFCab for 8H x 16 Gb (8 Gb / channel) -> 350 ns
    # (JESD238B.01 Table 93, Refresh Timings row).
    #
    # JESD238B.01 also defines tRFCpb (per-bank refresh duration,
    # 200 ns at 16 Gb/die) and tRREFD (REFpb-to-REFpb spacing,
    # MAX(3 tCK, 8 ns)). Those plug into REFpb dispatch in
    # HBMCtrl rather than DRAMInterface, so they are deferred to
    # the follow-up HBMCtrl HBM3 change tracked in gem5/gem5#3269.
    tRFC = "350ns"

    # Average periodic refresh interval (Table 93).
    tREFI = "3.9us"

    tWR = "14ns"
    tRTP = "7.5ns"
    tWTR = "4ns"
    tWTR_L = "9ns"
    tRTW = "18ns"

    # tAAD inherited from HBM2 timing — RBus latency.
    tAAD = "1ns"

    # Single-rank pseudo-channel.
    tCS = "0ns"

    # tRRD_S: vendor-typical 3 ns at 6.4 Gbps. tRRD_L is the
    # same-bank-group variant; JESD238B.01 Table 93 leaves the
    # MIN to the datasheet — 4 ns is conservative.
    tRRD = "3ns"
    tRRD_L = "4ns"

    # tFAW for HBM3 at 6.4 Gbps — vendor datasheets typically
    # advertise 12 ns (HBM2 was ~16 ns at slower clocks).
    tXAW = "12ns"
    activation_limit = 4

    # Power-down exit. HBM3 datasheets typically allow ~5 nCK
    # exit; at tCK = 0.625 ns -> 3.125 ns. Round to 4 ns.
    tXP = "4ns"

    # tXS ~ tRFC(ab) + tXP -> 350 + 4 = 354 ns; round up.
    tXS = "360ns"

    page_policy = "close_adaptive"

    read_buffer_size = 64
    write_buffer_size = 64

    two_cycle_activate = True


# A single HBM3E x64 pseudo-channel interface at the 9.6 Gbps/pin
# speed bin used by current production HBM3E silicon (NVIDIA H200
# ships with Micron HBM3E 9.6 Gbps; Samsung Shinebolt and SK hynix
# HBM3E parts target the same bin).
#
# HBM3E reuses the JESD238B.01 (HBM3) protocol — same banks, same
# burst length, same RFM model — and simply pushes the speed bin
# higher. So this preset extends HBM_6400_8H_1x64 with the
# tCK-derived timings rescaled to a 2.4 GHz CK; everything else
# carries over.
#
# tCK = 1 / (9.6 Gbps / 2 DDR) = 0.417 ns -> fCK = 2.4 GHz.
# Stack assumption is the same as the HBM3 preset (8H x 16 Gb/die).
# Per-stack aggregate bandwidth at 9.6 Gbps/pin x 1024 pins is
# ~1.23 TB/s, matching public datasheets for the speed bin.
class HBM_9600_8H_1x64(HBM_6400_8H_1x64):
    # 2.4 GHz CK / 9.6 Gbps DDR.
    tCK = "0.417ns"

    # BL=8 at DDR -> 4 tCK on the data bus -> 4 * 0.417 = 1.67 ns.
    # Round-trip with JESD238B.01 Table 93's tCCD_L lower bound of
    # 2.5 ns means tBURST is the smaller of the two and tCCD_L is
    # still the binding column-to-column constraint at this speed.
    tBURST = "1.67ns"

    # tCCD_L = max(4 nCK, 2.5 ns). At tCK = 0.417 ns -> 4 nCK = 1.67 ns
    # -> the 2.5 ns floor wins.
    tCCD_L = "2.5ns"

    # Power-down / self-refresh exit. HBM3E datasheets typically
    # quote ~5 nCK; at this tCK that is 2.085 ns. Round to 3 ns.
    tXP = "3ns"

    # tXS ~ tRFC(ab) + tXP. tRFC stays at the HBM3 8 Gb/channel
    # value (350 ns); 350 + 3 = 353 ns -> round to 360 ns to match
    # the HBM3 preset.
    tXS = "360ns"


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


# DDR5-4800 in a 4x8 configuration, with timings based on
# JEDEC JESD79-5C.01 (speed bin DDR5-4800AN, Tables 285 and 331) and the Micron
# DDR5 core data sheet (Table 361). Maximum bandwidth of DDR5_4800_4x8 (4800
# MT/s) can be 19.2GB/s.
class DDR5_4800_4x8(DDR5_4400_4x8):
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


# DDR5-5600 in a 4x8 configuration, with timings based
# on JEDEC JESD79-5C.01 (speed bin DDR5-5600AN, Tables 38, 287 and 332).
# Maximum bandwidth of DDR5_5600_4x8 (5600 MT/s) can be 22.4GB/s.
class DDR5_5600_4x8(DDR5_4400_4x8):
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


# DDR5-7200 in a 4x8 configuration, with timings based
# on JEDEC JESD79-5C.01 (speed bin DDR5-7200AN, Tables 38, 291 and 333).
# Maximum bandwidth of DDR5_7200_4x8 (7200 MT/s) can be 28.8GB/s.
class DDR5_7200_4x8(DDR5_4400_4x8):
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


# A single LPDDR5 x16 interface (one command/address bus)
# for a single x16 channel with default timings based on
# initial JEDEC specification
# Starting with 5.5Gbps data rates and 8Gbit die
# Configuring for 16-bank mode with bank-group architecture
# burst of 32, which means bursts can be interleaved
class LPDDR5_5500_1x16_BG_BL32(DRAMInterface):
    # Increase buffer size to account for more bank resources
    read_buffer_size = 64

    # Set page policy to better suit DMC Huxley
    page_policy = "close_adaptive"

    # 16-bit channel interface
    device_bus_width = 16

    # LPDDR5 is a BL16 or BL32 device
    # With BG mode, BL16 and BL32 are supported
    # Use BL32 for higher command bandwidth
    burst_length = 32

    # size of device in bytes
    device_size = "1GiB"

    # 2KiB page with BG mode
    device_rowbuffer_size = "2KiB"

    # Use a 1x16 configuration
    devices_per_rank = 1

    # Use a single rank
    ranks_per_channel = 1

    # LPDDR5 supports configurable bank options
    # 8B  : BL32, all frequencies
    # 16B : BL32 or BL16, <=3.2Gbps
    # 16B with Bank Group Arch (4B/BG): BL32 or BL16, >3.2Gbps
    # Initial configuration will have 16 banks with Bank Group Arch
    # to maximim resources and enable higher data rates
    banks_per_rank = 16
    bank_groups_per_rank = 4

    # 5.5Gb/s DDR with 4:1 WCK:CK ratio for 687.5 MHz CK
    tCK = "1.455ns"

    # Greater of 2 CK or 18ns
    tRCD = "18ns"

    # Base RL is 16 CK @ 687.5 MHz = 23.28ns
    tCL = "23.280ns"

    # Greater of 2 CK or 18ns
    tRP = "18ns"

    # Greater of 3 CK or 42ns
    tRAS = "42ns"

    # Greater of 3 CK or 34ns
    tWR = "34ns"

    # active powerdown and precharge powerdown exit time
    # Greater of 3 CK or 7ns
    tXP = "7ns"

    # self refresh exit time (tRFCab + 7.5ns)
    tXS = "217.5ns"

    # Greater of 2 CK or 7.5 ns minus 2 CK
    tRTP = "4.59ns"

    # With BG architecture, burst of 32 transferred in two 16-beat
    # sub-bursts, with a 16-beat gap in between.
    # Each 16-beat sub-burst is 8 WCK @2.75 GHz or 2 CK @ 687.5 MHz
    # tBURST is the delay to transfer the Bstof32 =  6 CK @ 687.5 MHz
    tBURST = "8.73ns"
    # can interleave a Bstof32 from another bank group at tBURST_MIN
    # 16-beats is 8 WCK @2.75 GHz or 2 CK @ 687.5 MHz
    tBURST_MIN = "2.91ns"
    # tBURST_MAX is the maximum burst delay for same bank group timing
    # this is 8 CK @ 687.5 MHz
    tBURST_MAX = "11.64ns"

    # 8 CK @ 687.5 MHz
    tCCD_L = "11.64ns"

    # LPDDR5, 8 Gbit/channel for 280ns tRFCab
    tRFC = "210ns"
    tREFI = "3.9us"

    # Greater of 4 CK or 6.25 ns
    tWTR = "6.25ns"
    # Greater of 4 CK or 12 ns
    tWTR_L = "12ns"

    # Required RD-to-WR timing is RL+ BL/n + tWCKDQ0/tCK - WL
    # tWCKDQ0/tCK will be 1 CK for most cases
    # For gem5 RL = WL and BL/n is already accounted for with tBURST
    # Result is and additional 1 CK is required
    tRTW = "1.455ns"

    # Default different rank bus delay to 2 CK, @687.5 MHz = 2.91 ns
    tCS = "2.91ns"

    # 2 CK
    tPPD = "2.91ns"

    # Greater of 2 CK or 5 ns
    tRRD = "5ns"
    tRRD_L = "5ns"

    # With Bank Group Arch mode tFAW is 20 ns
    tXAW = "20ns"
    activation_limit = 4

    # at 5Gbps, 4:1 WCK to CK ratio required
    # 2 data beats per WCK (DDR) -> 8 per CK
    beats_per_clock = 8

    # 2 cycles required to send activate command
    # 2 command phases can be sent back-to-back or
    # with a gap up to tAAD = 8 CK
    two_cycle_activate = True
    tAAD = "11.640ns"

    data_clock_sync = True


# A single LPDDR5 x16 interface (one command/address bus)
# for a single x16 channel with default timings based on
# initial JEDEC specification
# Starting with 5.5Gbps data rates and 8Gbit die
# Configuring for 16-bank mode with bank-group architecture, burst of 16
class LPDDR5_5500_1x16_BG_BL16(LPDDR5_5500_1x16_BG_BL32):
    # LPDDR5 is a BL16 or BL32 device
    # With BG mode, BL16 and BL32 are supported
    # Use BL16 for smaller access granularity
    burst_length = 16

    # For Bstof16 with BG arch, 2 CK @ 687.5 MHz with 4:1 clock ratio
    tBURST = "2.91ns"
    tBURST_MIN = "2.91ns"
    # For Bstof16 with BG arch, 4 CK @ 687.5 MHz with 4:1 clock ratio
    tBURST_MAX = "5.82ns"

    # 4 CK @ 687.5 MHz
    tCCD_L = "5.82ns"


# A single LPDDR5 x16 interface (one command/address bus)
# for a single x16 channel with default timings based on
# initial JEDEC specification
# Starting with 5.5Gbps data rates and 8Gbit die
# Configuring for 8-bank mode, burst of 32
class LPDDR5_5500_1x16_8B_BL32(LPDDR5_5500_1x16_BG_BL32):
    # 4KiB page with 8B mode
    device_rowbuffer_size = "4KiB"

    # LPDDR5 supports configurable bank options
    # 8B  : BL32, all frequencies
    # 16B : BL32 or BL16, <=3.2Gbps
    # 16B with Bank Group Arch (4B/BG): BL32 or BL16, >3.2Gbps
    # Select 8B
    banks_per_rank = 8
    bank_groups_per_rank = 0

    # For Bstof32 with 8B mode, 4 CK @ 687.5 MHz with 4:1 clock ratio
    tBURST = "5.82ns"
    tBURST_MIN = "5.82ns"
    tBURST_MAX = "5.82ns"

    # Greater of 4 CK or 12 ns
    tWTR = "12ns"

    # Greater of 2 CK or 10 ns
    tRRD = "10ns"

    # With 8B mode tFAW is 40 ns
    tXAW = "40ns"
    activation_limit = 4

    # Reset BG arch timing for 8B mode
    tCCD_L = "0ns"
    tRRD_L = "0ns"
    tWTR_L = "0ns"


# A single LPDDR5 x16 interface (one command/address bus)
# for a single x16 channel with default timings based on
# initial JEDEC specification
# 6.4Gbps data rates and 8Gbit die
# Configuring for 16-bank mode with bank-group architecture
# burst of 32, which means bursts can be interleaved
class LPDDR5_6400_1x16_BG_BL32(LPDDR5_5500_1x16_BG_BL32):
    # 5.5Gb/s DDR with 4:1 WCK:CK ratio for 687.5 MHz CK
    tCK = "1.25ns"

    # Base RL is 17 CK @ 800 MHz = 21.25ns
    tCL = "21.25ns"

    # With BG architecture, burst of 32 transferred in two 16-beat
    # sub-bursts, with a 16-beat gap in between.
    # Each 16-beat sub-burst is 8 WCK @3.2 GHz or 2 CK @ 800 MHz
    # tBURST is the delay to transfer the Bstof32 =  6 CK @ 800 MHz
    tBURST = "7.5ns"
    # can interleave a Bstof32 from another bank group at tBURST_MIN
    # 16-beats is 8 WCK @2.3 GHz or 2 CK @ 800 MHz
    tBURST_MIN = "2.5ns"
    # tBURST_MAX is the maximum burst delay for same bank group timing
    # this is 8 CK @ 800 MHz
    tBURST_MAX = "10ns"

    # 8 CK @ 800 MHz
    tCCD_L = "10ns"

    # Required RD-to-WR timing is RL+ BL/n + tWCKDQ0/tCK - WL
    # tWCKDQ0/tCK will be 1 CK for most cases
    # For gem5 RL = WL and BL/n is already accounted for with tBURST
    # Result is and additional 1 CK is required
    tRTW = "1.25ns"

    # Default different rank bus delay to 2 CK, @687.5 MHz = 2.5 ns
    tCS = "2.5ns"

    # 2 CK
    tPPD = "2.5ns"

    # 2 command phases can be sent back-to-back or
    # with a gap up to tAAD = 8 CK
    tAAD = "10ns"


# A single LPDDR5 x16 interface (one command/address bus)
# for a single x16 channel with default timings based on initial
# JEDEC specification
# 6.4Gbps data rates and 8Gbit die
# Configuring for 16-bank mode with bank-group architecture, burst of 16
class LPDDR5_6400_1x16_BG_BL16(LPDDR5_6400_1x16_BG_BL32):
    # LPDDR5 is a BL16 or BL32 device
    # With BG mode, BL16 and BL32 are supported
    # Use BL16 for smaller access granularity
    burst_length = 16

    # For Bstof16 with BG arch, 2 CK @ 800 MHz with 4:1 clock ratio
    tBURST = "2.5ns"
    tBURST_MIN = "2.5ns"
    # For Bstof16 with BG arch, 4 CK @ 800 MHz with 4:1 clock ratio
    tBURST_MAX = "5ns"

    # 4 CK @ 800 MHz
    tCCD_L = "5ns"


# A single LPDDR5 x16 interface (one command/address bus)
# for a single x16 channel with default timings based on
# initial JEDEC specification
# 6.4Gbps data rates and 8Gbit die
# Configuring for 8-bank mode, burst of 32
class LPDDR5_6400_1x16_8B_BL32(LPDDR5_6400_1x16_BG_BL32):
    # 4KiB page with 8B mode
    device_rowbuffer_size = "4KiB"

    # LPDDR5 supports configurable bank options
    # 8B  : BL32, all frequencies
    # 16B : BL32 or BL16, <=3.2Gbps
    # 16B with Bank Group Arch (4B/BG): BL32 or BL16, >3.2Gbps
    # Select 8B
    banks_per_rank = 8
    bank_groups_per_rank = 0

    # For Bstof32 with 8B mode, 4 CK @ 800 MHz with 4:1 clock ratio
    tBURST = "5ns"
    tBURST_MIN = "5ns"
    tBURST_MAX = "5ns"

    # Greater of 4 CK or 12 ns
    tWTR = "12ns"

    # Greater of 2 CK or 10 ns
    tRRD = "10ns"

    # With 8B mode tFAW is 40 ns
    tXAW = "40ns"
    activation_limit = 4

    # Reset BG arch timing for 8B mode
    tCCD_L = "0ns"
    tRRD_L = "0ns"
    tWTR_L = "0ns"
