# Copyright (c) 2024 Advanced Micro Devices, Inc.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
# this list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
# this list of conditions and the following disclaimer in the documentation
# and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its
# contributors may be used to endorse or promote products derived from this
# software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

from m5.objects import (
    AMDGPUDevice,
    PciMemBar,
    SubSystem,
)

from ....components.memory.abstract_memory_system import AbstractMemorySystem
from ....prebuilt.viper.gpu_cache_hierarchy import ViperGPUCacheHierarchy
from .viper_shader import ViperShader


class BaseViperGPU(SubSystem):
    _base_pci_dev = 8
    _gpu_count = 0
    _my_id = 0
    _debug_commands = ""
    _discovery_value = 2

    @classmethod
    def next_pci_dev(cls):
        cls._gpu_count += 1  # Use count for this particular type
        return cls._base_pci_dev + cls._gpu_count - 1

    @classmethod
    def get_gpu_count(cls):
        return cls._gpu_count

    def __init__(
        self,
        gpu_memory: AbstractMemorySystem,
        ipt_binary: str = "",
        debug: bool = False,
    ):
        super().__init__()
        if gpu_memory.has_parent():
            raise ValueError(
                "`memory` should not have a parent, i.e. you should "
                "instantiate the gpu memory like gpu_memory = HBM2Stack() "
                "and **not** like board.gpu_memory = HBM2Stack()"
            )
        self.memory = gpu_memory
        if debug:
            self._debug_commands = (
                "dmesg -n8\n"
                "uname -r\n"
                "lspci -v\n"
                "echo 0 > /proc/sys/kernel/printk_ratelimit\n"
            )

        # From amdgpu driver: discovery=0 -> VRAM (gem5 user provided ipt_binary)
        #                     discovery=2 -> Use file from gem5-resources disk
        self._discovery_value = 2 if ipt_binary == "" else 0

        # Setup various PCI related parameters
        self._my_id = self.get_gpu_count()
        pci_dev = self.next_pci_dev()

        self.device = AMDGPUDevice(
            pci_func=0, pci_dev=pci_dev, ipt_binary=ipt_binary
        )

    def setup_caches(self):
        # Make the cache hierarchy. This will create an independent RubySystem
        # class containing only the GPU caches with no network connection to
        # the CPU cache hierarchy.
        self.gpu_caches = ViperGPUCacheHierarchy(
            gpu_memory=self.memory,
            tcp_size=self._tcp_size,
            tcp_assoc=self._tcp_assoc,
            sqc_size=self._sqc_size,
            sqc_assoc=self._sqc_assoc,
            scalar_size=self._scalar_size,
            scalar_assoc=self._scalar_assoc,
            tcc_size=self._tcc_size,
            tcc_assoc=self._tcc_assoc,
            tcc_count=self._tcc_count,
            cu_per_sqc=self._cu_per_sqc,
            cache_line_size=self._cache_line_size,
            shader=self.shader,
        )

    def set_shader(self, shader: ViperShader):
        self.shader = shader

    def get_cpu_dma_ports(self):
        return self.shader.get_cpu_dma_ports()

    def connectGPU(self, board: "ViperBoard") -> None:
        # Connect a CPU pointer. This is only used for SE mode. Any CPU will
        # work, so pick assuming there is at least one
        cpus = board.get_processor()
        self.shader.set_cpu_pointer(cpus.cores[0].core)

        # Connect all PIO buses
        self.shader.connect_iobus(board.get_io_bus(), board.get_pci_host())

        # Collect GPU memory controllers created in the GPU cache hierarchy.
        # First assign them as a child to the device so the SimObject unproxy.
        # The device requires the memories parameter to be set as the system
        # pointer required by the AbstractMemory class is set by AMDGPUDevice.
        self.device.memories = self.memory.get_mem_interfaces()

        board.get_pci_host().devices.append(self.device)


# A scaled down MI210-like device. Defaults to ~1/4th of an MI210.
class MI210(BaseViperGPU):
    def __init__(
        self,
        gpu_memory: AbstractMemorySystem,
        num_cus: int = 32,
        cu_per_sqc: int = 4,
        tcp_size: str = "16KiB",
        tcp_assoc: int = 16,
        sqc_size: str = "32KiB",
        sqc_assoc: int = 8,
        scalar_size: str = "32KiB",
        scalar_assoc: int = 8,
        tcc_size: str = "256KiB",
        tcc_assoc: int = 16,
        tcc_count: int = 8,
        cache_line_size: int = 64,
    ):
        super().__init__(gpu_memory=gpu_memory)

        self._cu_per_sqc = cu_per_sqc
        self._tcp_size = tcp_size
        self._tcp_assoc = tcp_assoc
        self._sqc_size = sqc_size
        self._sqc_assoc = sqc_assoc
        self._scalar_size = scalar_size
        self._scalar_assoc = scalar_assoc
        self._tcc_size = tcc_size
        self._tcc_assoc = tcc_assoc
        self._tcc_count = tcc_count
        self._cache_line_size = cache_line_size

        self.device.device_name = "MI200"

        self.device.DeviceID = 0x740F
        self.device.SubsystemVendorID = 0x1002
        self.device.SubsystemID = 0x0C34

        # Setup device-specific address ranges for various SoC components.
        shader = ViperShader(
            self._my_id,
            num_cus,
            cache_line_size,
            self.device,
            gpu_memory.get_size(),
        )
        self.set_shader(shader)
        self.setup_caches()

        # Setup the SDMA engines depending on device. The MMIO base addresses
        # can be found in the driver code under:
        # include/asic_reg/sdmaX/sdmaX_Y_Z_offset.h
        num_sdmas = 5
        sdma_bases = [0x4980, 0x6180, 0x78000, 0x79000, 0x7A000]
        sdma_sizes = [0x1000] * 5

        self.device.sdmas = shader._create_sdmas(sdma_bases, sdma_sizes)

        # Setup the Command Processor's PM4 engines.
        pm4_starts = [0xC000]
        pm4_ends = [0xD000]

        self.device.mes_pkt_procs = shader._create_pm4s(pm4_starts, pm4_ends)

    def get_driver_command(self, debug: bool = False):
        debug_commands = "dmesg -n8\nuname -r\nlspci -v\n" if debug else ""

        driver_load_command = (
            "export LD_LIBRARY_PATH=/opt/rocm/lib:$LD_LIBRARY_PATH\n"
            "export HSA_ENABLE_INTERRUPT=0\n"
            "export HCC_AMDGPU_TARGET=gfx90a\n"
            "echo 0 > /proc/sys/kernel/randomize_va_space\n"
            f"{debug_commands}\n"
            "dd if=/root/roms/mi200.rom of=/dev/mem bs=1k seek=768 count=128\n"
            "if [ -f /home/gem5/load_amdgpu.sh ]; then\n"
            "    sh /home/gem5/load_amdgpu.sh\n"
            "elif [ ! -f /lib/modules/`uname -r`/updates/dkms/amdgpu.ko ]; then\n"
            '    echo "ERROR: Missing DKMS package for kernel `uname -r`. Exiting gem5."\n'
            "    m5 exit\n"
            "else\n"
            "    echo 'options amdgpu ip_block_mask=0x6f ppfeaturemask=0 dpm=0 audio=0 ras_enable=0' > /etc/modprobe.d/amdgpu.conf\n"
            "    modprobe -v amdgpu\n"
            "fi\n"
        )

        return driver_load_command


# Defaults to a single "XCD" (i.e., 1/8th of a full MI300X).
class MI300X(BaseViperGPU):
    def __init__(
        self,
        gpu_memory: AbstractMemorySystem,
        num_cus: int = 40,
        cu_per_sqc: int = 4,
        tcp_size: str = "16KiB",
        tcp_assoc: int = 16,
        sqc_size: str = "32KiB",
        sqc_assoc: int = 8,
        scalar_size: str = "32KiB",
        scalar_assoc: int = 8,
        tcc_size: str = "256KiB",
        tcc_assoc: int = 16,
        tcc_count: int = 16,
        cache_line_size: int = 64,
        ipt_binary: str = "",
        debug: bool = False,
    ):
        super().__init__(
            gpu_memory=gpu_memory, ipt_binary=ipt_binary, debug=debug
        )

        self._cu_per_sqc = cu_per_sqc
        self._tcp_size = tcp_size
        self._tcp_assoc = tcp_assoc
        self._sqc_size = sqc_size
        self._sqc_assoc = sqc_assoc
        self._scalar_size = scalar_size
        self._scalar_assoc = scalar_assoc
        self._tcc_size = tcc_size
        self._tcc_assoc = tcc_assoc
        self._tcc_count = tcc_count
        self._cache_line_size = cache_line_size

        self.device.device_name = "MI300X"

        self.device.DeviceID = 0x74A1
        self.device.SubsystemVendorID = 0x1002
        self.device.SubsystemID = 0x0C34
        self.device.BAR5 = PciMemBar(size="2MiB")

        # Setup device-specific address ranges for various SoC components.
        shader = ViperShader(
            self._my_id,
            num_cus,
            cache_line_size,
            self.device,
            gpu_memory.get_size(),
        )
        self.set_shader(shader)
        self.setup_caches()

        num_sdmas = 16
        sdma_bases = [
            0x4980,
            0x6180,
            0x65000,
            0x66000,
            0x84980,
            0x86180,
            0xE5000,
            0xE6000,
            0x104980,
            0x106180,
            0x165000,
            0x166000,
            0x184980,
            0x186180,
            0x1E5000,
            0x1E6000,
        ]
        sdma_sizes = [0x1000] * num_sdmas

        self.device.sdmas = shader._create_sdmas(sdma_bases, sdma_sizes)

        # Setup the Command Processor's PM4 engines.
        pm4_starts = [
            0xC000,
            0x4C000,
            0x8C000,
            0xCC000,
            0x10C000,
            0x14C000,
            0x18C000,
            0x1CC000,
        ]
        pm4_ends = [
            0xD000,
            0x4D000,
            0x8D000,
            0xCD000,
            0x10D000,
            0x14D000,
            0x18D000,
            0x1CD000,
        ]

        self.device.mes_pkt_procs = shader._create_pm4s(pm4_starts, pm4_ends)

    def get_driver_command(self):
        driver_load_command = (
            "export LD_LIBRARY_PATH=/opt/rocm/lib:$LD_LIBRARY_PATH\n"
            "export HSA_ENABLE_INTERRUPT=0\n"
            "export HCC_AMDGPU_TARGET=gfx942\n"
            "echo 0 > /proc/sys/kernel/randomize_va_space\n"
            f"{self._debug_commands}\n"
            "dd if=/root/roms/mi300.rom of=/dev/mem bs=1k seek=768 count=128\n"
            # Check if exists (backwards compat with ROCm <7.0)
            "if [ -e /usr/lib/firmware/amdgpu/mi300_discovery ]; then\n"
            "    rm -f /usr/lib/firmware/amdgpu/ip_discovery.bin\n"
            "    ln -s /usr/lib/firmware/amdgpu/mi300_discovery /usr/lib/firmware/amdgpu/ip_discovery.bin\n"
            "fi\n"
            "if [ -f /home/gem5/load_amdgpu.sh ]; then\n"
            # Last stable support
            "    sh /home/gem5/load_amdgpu.sh\n"
            "else\n"
            # develop support
            f"    echo 'options amdgpu ip_block_mask=0x6f ppfeaturemask=0 dpm=0 audio=0 ras_enable=0 discovery={self._discovery_value}' > /etc/modprobe.d/amdgpu.conf\n"
            "    modprobe -v amdgpu\n"
            "fi\n"
        )

        return driver_load_command


# Defaults to a single "XCD" (i.e., 1/8th of a full MI355X).
class MI355X(MI300X):
    def __init__(
        self,
        gpu_memory: AbstractMemorySystem,
        num_cus: int = 40,
        cu_per_sqc: int = 4,
        tcp_size: str = "16KiB",
        tcp_assoc: int = 16,
        sqc_size: str = "32KiB",
        sqc_assoc: int = 8,
        scalar_size: str = "32KiB",
        scalar_assoc: int = 8,
        tcc_size: str = "256KiB",
        tcc_assoc: int = 16,
        tcc_count: int = 16,
        cache_line_size: int = 64,
        ipt_binary: str = "",
        debug: bool = False,
    ):
        super().__init__(
            gpu_memory=gpu_memory,
            num_cus=num_cus,
            cu_per_sqc=cu_per_sqc,
            tcp_size=tcp_size,
            tcp_assoc=tcp_assoc,
            sqc_size=sqc_size,
            sqc_assoc=sqc_assoc,
            scalar_size=scalar_size,
            scalar_assoc=scalar_assoc,
            tcc_size=tcc_size,
            tcc_assoc=tcc_assoc,
            tcc_count=tcc_count,
            cache_line_size=cache_line_size,
            ipt_binary=ipt_binary,
            debug=debug,
        )

        self.device.DeviceID = 0x75A0
        self.device.device_name = "MI355X"

    def get_driver_command(self):
        driver_load_command = (
            "export LD_LIBRARY_PATH=/opt/rocm/lib:$LD_LIBRARY_PATH\n"
            "export HSA_ENABLE_INTERRUPT=0\n"
            "export HCC_AMDGPU_TARGET=gfx950\n"
            "echo 0 > /proc/sys/kernel/randomize_va_space\n"
            f"{self._debug_commands}\n"
            "dd if=/root/roms/mi300.rom of=/dev/mem bs=1k seek=768 count=128\n"
            "if [ -e /usr/lib/firmware/amdgpu/mi350_discovery ]; then\n"
            "    rm -f /usr/lib/firmware/amdgpu/ip_discovery.bin\n"
            "    ln -s /usr/lib/firmware/amdgpu/mi350_discovery /usr/lib/firmware/amdgpu/ip_discovery.bin\n"
            "else\n"
            '    echo "ERROR: ROCm 7.0+ disk image required for MI355X. Exiting gem5."\n'
            "    m5 exit\n"
            "fi\n"
            "if [ -f /home/gem5/load_amdgpu.sh ]; then\n"
            # Last stable support
            "    sh /home/gem5/load_amdgpu.sh\n"
            "else\n"
            # develop support
            f"    echo 'options amdgpu ip_block_mask=0x6f ppfeaturemask=0 dpm=0 audio=0 ras_enable=0 discovery={self._discovery_value}' > /etc/modprobe.d/amdgpu.conf\n"
            "    modprobe -v amdgpu\n"
            "fi\n"
        )

        return driver_load_command


# MI455X (gfx1250) device. Represents ~1/4th of a real part.
class MI455X(BaseViperGPU):
    def __init__(
        self,
        gpu_memory: AbstractMemorySystem,
        num_cus: int = 64,
        cu_per_sqc: int = 4,
        tcp_size: str = "16KiB",
        tcp_assoc: int = 16,
        sqc_size: str = "32KiB",
        sqc_assoc: int = 8,
        scalar_size: str = "32KiB",
        scalar_assoc: int = 8,
        tcc_size: str = "256KiB",
        tcc_assoc: int = 16,
        tcc_count: int = 16,
        cache_line_size: int = 64,
        ipt_binary: str = "",
        debug: bool = False,
    ):
        super().__init__(
            gpu_memory=gpu_memory, ipt_binary=ipt_binary, debug=debug
        )

        self._cu_per_sqc = cu_per_sqc
        self._tcp_size = tcp_size
        self._tcp_assoc = tcp_assoc
        self._sqc_size = sqc_size
        self._sqc_assoc = sqc_assoc
        self._scalar_size = scalar_size
        self._scalar_assoc = scalar_assoc
        self._tcc_size = tcc_size
        self._tcc_assoc = tcc_assoc
        self._tcc_count = tcc_count
        self._cache_line_size = cache_line_size

        self.device.device_name = "MI455X"

        self.device.DeviceID = 0x75C1
        self.device.SubsystemVendorID = 0x1002
        self.device.SubsystemID = 0x0C34
        self.device.BAR5 = PciMemBar(size="2MiB")

        # Setup device-specific address ranges for various SoC components.
        shader = ViperShader(
            self._my_id,
            num_cus,
            cache_line_size,
            self.device,
            gpu_memory.get_size(),
        )
        self.set_shader(shader)
        self.setup_caches()

        # 2 SDMA0 instances, matching the 2 hw_id=42 entries in the gfx1250
        # IP discovery blob. The GFX12 MES only supports two SDMA engines.
        # Each base is that instance's discovery base[0] (a dword offset)
        # converted to a byte offset (base[0] << 2).
        num_sdmas = 2
        sdma_bases = [
            0x4980,
            0x6180,
        ]
        sdma_sizes = [0x1000] * num_sdmas

        self.device.sdmas = shader._create_sdmas(sdma_bases, sdma_sizes)

        # Setup the Command Processor's GFX12 (V12) MES engines.
        mes_starts = [
            0xC000,
            0x4C000,
            0x8C000,
            0xCC000,
            0x10C000,
            0x14C000,
            0x18C000,
            0x1CC000,
        ]
        mes_ends = [
            0xD000,
            0x4D000,
            0x8D000,
            0xCD000,
            0x10D000,
            0x14D000,
            0x18D000,
            0x1CD000,
        ]

        self.device.mes_pkt_procs = shader._create_v12s(mes_starts, mes_ends)

    def get_driver_command(self):
        driver_load_command = (
            "export LD_LIBRARY_PATH=/opt/rocm/lib:$LD_LIBRARY_PATH\n"
            "export HSA_ENABLE_INTERRUPT=0\n"
            "echo 0 > /proc/sys/kernel/randomize_va_space\n"
            f"{self._debug_commands}\n"
            "dd if=/root/roms/mi300.rom of=/dev/mem bs=1k seek=768 count=128\n"
            "if [ -e /usr/lib/firmware/amdgpu/gfx1250_discovery ]; then\n"
            "    rm -f /usr/lib/firmware/amdgpu/ip_discovery.bin\n"
            "    ln -s /usr/lib/firmware/amdgpu/gfx1250_discovery "
            "/usr/lib/firmware/amdgpu/ip_discovery.bin\n"
            "else\n"
            '    echo "ERROR: ROCm 10.1+ disk image required for '
            'MI455X. Exiting gem5."\n'
            "    m5 exit\n"
            "fi\n"
            # Handle missing firmware read by driver by copying gfx1201 files
            # to gfx1250 locations. These are not executed or used by gem5 in
            # any way. This exists to prevent driver probe failures.
            "for f in /usr/lib/firmware/amdgpu/gc_12_0_1_*; do\n"
            '    [ -e "$f" ] || continue\n'
            '    cp -f "$f" "${f/gc_12_0_1_/gc_12_1_0_}"\n'
            "done\n"
            # This ip_block_mask enabled everything except JPEG block which is
            # not modeled by gem5. PowerPlay, audio, and RAS remain disabled.
            f"echo 'options amdgpu ip_block_mask=0x17f ppfeaturemask=0 "
            f"dpm=1 audio=0 ras_enable=0 discovery={self._discovery_value}'"
            " > /etc/modprobe.d/amdgpu.conf\n"
            "modprobe -v amdgpu\n"
        )

        return driver_load_command
