# Copyright (c) 2026 Hyundai Motor Company. All rights reserved.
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

from collections.abc import Sequence

from m5.objects import (
    AbstractMemory,
    MemCtrl,
)
from m5.params import (
    AddrRange,
    Port,
)

from ...utils.override import overrides
from ..boards.abstract_board import AbstractBoard
from .abstract_memory_system import AbstractMemorySystem


class NumaMemory(AbstractMemorySystem):
    """A memory system split in NUMA nodes.

    It is made of one memory system for every NUMA node, e.g., a
    :class:`ChanneledMemory` with as many channels as the memory controllers of
    that NUMA node. The NUMA nodes can have different sizes and types of memory.

    The ranges given to :meth:`set_memory_range` are shared out between the
    NUMA nodes in order: the first ``size`` bytes belong to the first NUMA node,
    where ``size`` is the size of its memory, the following bytes to the second
    NUMA node, etc. A NUMA node gets several ranges if its bytes span several
    of the given ranges (e.g., the memory regions of a platform).

    The ranges of every NUMA node are available with
    :meth:`get_numa_node_ranges`, so the cache hierarchy and the board
    (e.g., to describe the NUMA nodes to the OS) can use them.

    .. note::

        Only the :class:`ArmBoard` uses the NUMA node ranges so far. On other
        boards, a ``NumaMemory`` works as a memory without NUMA information.
    """

    def __init__(self, node_memories: list[AbstractMemorySystem]) -> None:
        """
        :param node_memories: The memory system of every NUMA node. The
                              memory of NUMA node ``n`` is the ``n``-th one.
        """
        super().__init__()
        if not node_memories:
            raise ValueError("At least one NUMA node memory is required.")
        self._node_memories = list(node_memories)
        self._node_ranges: list[list[AddrRange]] = [[] for _ in node_memories]
        # The memories have to be children of this object
        self.numa_memories = self._node_memories

    @overrides(AbstractMemorySystem)
    def incorporate_memory(self, board: AbstractBoard) -> None:
        for memory in self._node_memories:
            memory.incorporate_memory(board)

    @overrides(AbstractMemorySystem)
    def get_mem_ports(self) -> Sequence[tuple[AddrRange, Port]]:
        return [p for m in self._node_memories for p in m.get_mem_ports()]

    @overrides(AbstractMemorySystem)
    def get_memory_controllers(self) -> list[MemCtrl]:
        return [
            c for m in self._node_memories for c in m.get_memory_controllers()
        ]

    @overrides(AbstractMemorySystem)
    def get_mem_interfaces(self) -> list[AbstractMemory]:
        return [i for m in self._node_memories for i in m.get_mem_interfaces()]

    @overrides(AbstractMemorySystem)
    def get_size(self) -> int:
        return sum(m.get_size() for m in self._node_memories)

    @overrides(AbstractMemorySystem)
    def set_memory_range(self, ranges: list[AddrRange]) -> None:
        """Share the ranges out between the NUMA nodes (see the class
        description). The sum of the sizes of the ranges must be the size of
        the memory."""
        if sum(r.size() for r in ranges) != self.get_size():
            raise ValueError(
                "Memory ranges do not match the memory size.\nMemory size: "
                f"{self.get_size()}\nMemory ranges: {ranges}"
            )

        pending = sorted(ranges, key=lambda r: int(r.start))
        for node, memory in enumerate(self._node_memories):
            node_ranges = []
            missing = memory.get_size()
            while missing > 0:
                current = pending[0]
                size = min(missing, current.size())
                node_ranges.append(AddrRange(start=current.start, size=size))
                if size == current.size():
                    pending.pop(0)
                else:
                    pending[0] = AddrRange(
                        start=int(current.start) + size,
                        size=current.size() - size,
                    )
                missing -= size
            memory.set_memory_range(node_ranges)
            self._node_ranges[node] = node_ranges

    @overrides(AbstractMemorySystem)
    def get_uninterleaved_range(self) -> list[AddrRange]:
        return [r for ranges in self._node_ranges for r in ranges]

    @overrides(AbstractMemorySystem)
    def get_peak_bandwidth(self) -> float | None:
        """Returns the theoretical peak bandwidth in bytes per second (B/s),
        summed over the memories of the NUMA nodes, or ``None`` if one of them
        cannot compute it.
        """
        bandwidths = [m.get_peak_bandwidth() for m in self._node_memories]
        if any(bandwidth is None for bandwidth in bandwidths):
            return None
        return sum(bandwidths)

    @overrides(AbstractMemorySystem)
    def get_numa_node_ranges(self) -> list[list[AddrRange]]:
        return [list(ranges) for ranges in self._node_ranges]

    @overrides(AbstractMemorySystem)
    def _pre_instantiate(self, root) -> None:
        for memory in self._node_memories:
            memory._pre_instantiate(root)

    @overrides(AbstractMemorySystem)
    def _post_instantiate(self) -> None:
        for memory in self._node_memories:
            memory._post_instantiate()
