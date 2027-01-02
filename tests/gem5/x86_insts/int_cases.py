# Copyright (c) 2027 Arin Paliwal
# All rights reserved.
#
# This work was supported by funding from Arm through the CASCADE Research
# Centre, Department of Computer Science and Technology, University of
# Cambridge.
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

"""Cases for x86 integer instructions, with their expected results.

To check the expected results on an x86-64 machine: python3 int_cases.py
"""

import resource
import signal
import struct
import subprocess
import sys
import tempfile
from dataclasses import (
    dataclass,
    field,
)
from pathlib import Path

# A case has a record of these 64 bit values in the program.
# rsp is not a value of the register, but how much the case changed it.
FIELDS = ("mem", "flags", "rax", "rbx", "rcx", "rdx", "rsp")
RECORD = struct.Struct(f"<{len(FIELDS)}Q")
FLAGS = {"CF": 0, "PF": 2, "AF": 4, "ZF": 6, "SF": 7, "OF": 11}
ALL = " ".join(FLAGS)
# The program is loaded here and fills whole pages.
BASE, SIZE = 0x400000, 0x10000
DEFAULTS = {
    "mem": 0x8182838485868788,
    "flags": ALL,
    "rax": 0xA1A2A3A4A5A6A7A8,
    "rbx": 0xB1B2B3B4B5B6B7B8,
    "rcx": 0xC1C2C3C4C5C6C7C8,
    "rdx": 0xD1D2D3D4D5D6D7D8,
    "rsp": 0,
}
# The registers of a record, with the ModRM byte of a mov from or to them.
REGISTERS = (("rax", 0x04), ("rbx", 0x1C), ("rcx", 0x0C), ("rdx", 0x14))
FAULT = "divide error"


@dataclass
class Case:
    name: str
    code: str  # hex; {rip} is the displacement to the memory operand
    before: dict = field(default_factory=dict)  # changes to DEFAULTS
    after: object = field(default_factory=dict)  # changes to before, or FAULT
    undefined: str = ""  # flags that are not compared
    offset: int = 0  # of the memory operand ([rsi] or {rip}) within mem
    at: int = None  # its address, if it is not within mem


def low(reg, value, bits):
    """The register after a write of this width."""
    mask = (1 << bits) - 1
    upper = DEFAULTS[reg] & ~mask if bits < 32 else 0
    return upper | value & mask


def divide(insn, bits, code, dividend, divisor, result, source="rbx"):
    """div or idiv. The result is (quotient, remainder) or FAULT."""
    if bits == 8:
        before = {"rax": low("rax", dividend, 16)}
    else:
        before = {
            "rax": low("rax", dividend, bits),
            "rdx": low("rdx", dividend >> bits, bits),
        }
    # A divisor in ah or rdx is already there as part of the dividend.
    if source in ("rbx", "mem"):
        before[source] = divisor
    after = result
    if result != FAULT:
        quotient, remainder = result
        if bits == 8:
            ax = (remainder & 0xFF) << 8 | quotient & 0xFF
            after = {"rax": low("rax", ax, 16)}
        else:
            after = {
                "rax": low("rax", quotient, bits),
                "rdx": low("rdx", remainder, bits),
            }
    name = f"{insn}, {dividend} / {divisor}"
    return Case(name, code, before, after, undefined=ALL)


def word(name, code, reg, old, new, flags, undefined, cl=None):
    """A shift or rotate of a part of the low 16 bits of a register."""
    before = {reg: low(reg, old, 16)}
    if cl is not None:
        before["rcx"] = before.get("rcx", DEFAULTS["rcx"]) & ~0xFF | cl
    after = {reg: low(reg, new, 16), "flags": flags}
    return Case(name, code, before, after, undefined)


CASES = []

# idiv: a divisor from memory must not overwrite a part of the dividend.
for bits, size, prefix, opcode in (
    (8, "byte", "", "f6"),
    (16, "word", "66", "f7"),
    (32, "dword", "", "f7"),
    (64, "qword", "48", "f7"),
):
    for where, modrm, dividend, divisor, result in (
        ("[rsi]", "3e", 100, 7, (14, 2)),
        ("[rsi]", "3e", -100, -7, (14, -2)),
        ("[rip]", "3d{rip}", -100, 7, (-14, -2)),
        ("[rip]", "3d{rip}", 100, -7, (-14, 2)),
    ):
        insn = f"idiv {size} {where}"
        code = prefix + opcode + modrm
        CASES.append(
            divide(insn, bits, code, dividend, divisor, result, "mem")
        )

# idiv: the sign of a divisor in dx or ah is needed after the remainder has
# been written there.
CASES += [
    divide("idiv ah", 8, "f6fc", -56, -1, (56, 0), "ah"),
    divide("idiv dx", 16, "66f7fa", -5, -1, (5, 0), "rdx"),
    divide("idiv edx", 32, "f7fa", -5, -1, (5, 0), "rdx"),
    divide("idiv rdx", 64, "48f7fa", -5, -1, (5, 0), "rdx"),
]

# div faults if the quotient exceeds the unsigned maximum, idiv if it is
# outside of the signed range.
CASES += [
    divide("div bl", 8, "f6f3", 1000, 5, (200, 0)),
    divide("div bl", 8, "f6f3", 1276, 5, (255, 1)),
    divide("div bx", 16, "66f7f3", 80000, 2, (40000, 0)),
    divide("div ebx", 32, "f7f3", 2**33 - 2, 2, (2**32 - 1, 0)),
    divide("div rbx", 64, "48f7f3", 2**65 - 2, 2, (2**64 - 1, 0)),
    divide("idiv bl", 8, "f6fb", -128, 1, (-128, 0)),
    divide("idiv bl", 8, "f6fb", 256, -2, (-128, 0)),
    divide("idiv bx", 16, "66f7fb", -(2**15), 1, (-(2**15), 0)),
    divide("idiv ebx", 32, "f7fb", -(2**31), 1, (-(2**31), 0)),
    divide("idiv rbx", 64, "48f7fb", -(2**63), 1, (-(2**63), 0)),
    divide("div bl", 8, "f6f3", 256, 1, FAULT),
    divide("div bx", 16, "66f7f3", 2**16, 1, FAULT),
    divide("div ebx", 32, "f7f3", 2**32, 1, FAULT),
    divide("div rbx", 64, "48f7f3", 2**64, 1, FAULT),
]
for bits, insn, code in (
    (8, "idiv bl", "f6fb"),
    (16, "idiv bx", "66f7fb"),
    (32, "idiv ebx", "f7fb"),
    (64, "idiv rbx", "48f7fb"),
):
    limit = 2 ** (bits - 1)
    CASES.append(divide(insn, bits, code, limit, 1, FAULT))
    CASES.append(divide(insn, bits, code, -limit - 1, 1, FAULT))

# pop to a RIP-relative address stores there.
CASES += [
    Case(
        "push rbx; pop qword [rip]",
        "538f05{rip}",
        after={"mem": DEFAULTS["rbx"]},
    ),
    Case(
        "push bx; pop word [rip]",
        "6653668f05{rip}",
        after={"mem": 0x818283848586B7B8},
    ),
]

# bt, bts, btr, btc: a 16 or 32 bit register is a signed bit number of that
# size, whatever is above it. It selects the word or dword around [rsi].
MEM = DEFAULTS["mem"]
# insn, register form opcode, ModRM of the immediate form with {rip}
BT_OPS = (
    ("bt", "0fa3", "25"),
    ("bts", "0fab", "2d"),
    ("btr", "0fb3", "35"),
    ("btc", "0fbb", "3d"),
)
# size, bit number, the old bit, mem if the bit is set, mem if it is cleared
BT_BITS = (
    (16, 9, 1, MEM, 0x8182818485868788),
    (16, -11, 0, 0x8182838485A68788, MEM),
    (32, 11, 0, 0x81828B8485868788, MEM),
    (32, -9, 1, MEM, 0x8182838485068788),
)


def bit_test(insn, code, row, number=None):
    """A bt* case, with the bit number in cx or ecx unless it is given."""
    size, bit, old, if_set, if_cleared = row
    new = {
        "bt": MEM,
        "bts": if_set,
        "btr": if_cleared,
        "btc": if_cleared if old else if_set,
    }[insn.split(" [")[0].split()[-1]]
    before = {}
    if number is None:
        mask = (1 << size) - 1
        before["rcx"] = DEFAULTS["rcx"] & ~mask | bit & mask
    after = {"mem": new, "flags": "CF ZF" if old else "ZF"}
    name = f"{insn}, {size} bit, bit {bit}"
    # mem + 4, so that negative bit numbers stay within mem.
    return Case(name, code, before, after, "OF SF AF PF", offset=4)


for i, (insn, opcode, modrm_imm) in enumerate(BT_OPS):
    for row in BT_BITS:
        prefix = "66" if row[0] == 16 else ""
        CASES.append(bit_test(f"{insn} [rsi]", prefix + opcode + "0e", row))
    # One RIP-relative case each with a register and with an immediate.
    row = BT_BITS[i]
    prefix = "66" if row[0] == 16 else ""
    code = prefix + opcode + "0d{rip}"
    CASES.append(bit_test(f"{insn} [rip]", code, row))
    # An immediate has no sign: the 16 or 32 bit row with a positive number.
    row = BT_BITS[(i % 2) * 2]
    prefix = "66" if row[0] == 16 else ""
    code = f"{prefix}0fba{modrm_imm}{{rip}}{row[1]:02x}"
    CASES.append(bit_test(f"{insn} [rip] imm", code, row, number=row[1]))

# The same with a lock prefix.
for insn, opcode, row in (
    ("bts", "0fab", BT_BITS[1]),
    ("btr", "0fb3", BT_BITS[3]),
    ("btc", "0fbb", BT_BITS[0]),
):
    prefix = "f066" if row[0] == 16 else "f0"
    code = prefix + opcode + "0e"
    CASES.append(bit_test(f"lock {insn} [rsi]", code, row))
# With a constant, bt loads only the operand size. Here the dword ends where
# the memory of the program ends, and it is zero.
CASES.append(
    Case(
        "bt dword [rip], 11 at a page end",
        "0fba25{rip}0b",
        after={"flags": "ZF"},
        undefined="OF SF AF PF",
        at=BASE + SIZE - 4,
    )
)

# Shifts and rotates of ah, bh, ch and dh take result and flags from that
# byte, not from the low byte of the register. The value is 0x96.
# insn, ModRM /n, result and flags by 1, result and flags by 3
for insn, n, one, flags_one, three, flags_three in (
    ("rol", 0, 0x2D, "CF OF", 0xB4, ""),
    ("ror", 1, 0x4B, "OF", 0xD2, "CF"),
    ("rcl", 2, 0x2D, "CF OF", 0xB6, ""),
    ("rcr", 3, 0xCB, "", 0xB2, "CF"),
    ("shl", 4, 0x2C, "CF OF", 0xB0, "SF"),
    ("shr", 5, 0x4B, "PF OF", 0x12, "CF PF"),
    ("sar", 7, 0xCB, "SF", 0xF2, "CF SF"),
):
    rotate = insn.startswith("r")
    af = "" if rotate else "AF "
    kept = " PF AF ZF SF" if rotate else ""
    for reg, high, rm, opcode, imm, by, cl, new, flags in (
        ("rax", "ah", 4, "d0", "", "1", None, one, flags_one),
        ("rbx", "bh", 7, "c0", "03", "3", None, three, flags_three),
        ("rcx", "ch", 5, "d2", "", "cl=3", 3, three, flags_three),
        ("rdx", "dh", 6, "d0", "", "1", None, one, flags_one),
    ):
        code = f"{opcode}{0xC0 | n << 3 | rm:02x}{imm}"
        lower = 0x41 if cl is None else cl
        CASES.append(
            word(
                f"{insn} {high}, {by}",
                code,
                reg,
                0x9600 | lower,
                new << 8 | lower,
                flags + kept,
                af if by == "1" else af + "OF",
                cl,
            )
        )
# Counts that leave the value as it is: rol and ror still set CF from it, rcl
# and rcr by 9 rotate all 9 bits, CF included.
KEPT = "PF AF ZF SF"
CASES += [
    word("rol ah, 8", "c0c408", "rax", 0x9641, 0x9641, KEPT, "OF"),
    word("ror ch, cl=8", "d2cd", "rcx", 0x9608, 0x9608, ALL, "OF", 8),
    word("rcl bh, 9", "c0d709", "rbx", 0x9641, 0x9641, ALL, "OF"),
    word("rcr dh, cl=9", "d2de", "rdx", 0x9641, 0x9641, ALL, "OF", 9),
]

# sar of 8 and 16 bit values by their size or more leaves only sign bits.
for name, code, reg, old, new, flags, cl in (
    ("sar al, 8", "c0f808", "rax", 0x4196, 0x41FF, "CF PF SF", None),
    ("sar bl, 12", "c0fb0c", "rbx", 0x9669, 0x9600, "PF ZF", None),
    ("sar dl, cl=31", "d2fa", "rdx", 0x4196, 0x41FF, "CF PF SF", 31),
    ("sar ah, 12", "c0fc0c", "rax", 0x9641, 0xFF41, "CF PF SF", None),
    ("sar ax, 16", "66c1f810", "rax", 0x9669, 0xFFFF, "CF PF SF", None),
    ("sar bx, 20", "66c1fb14", "rbx", 0x6996, 0x0000, "PF ZF", None),
    ("sar dx, cl=31", "66d3fa", "rdx", 0x9669, 0xFFFF, "CF PF SF", 31),
    ("sar ax, cl=16", "66d3f8", "rax", 0x6996, 0x0000, "PF ZF", 16),
):
    CASES.append(word(name, code, reg, old, new, flags, "AF OF", cl))

# Shifts and rotates of 16, 32 and 64 bits compute their flags from a value
# of that size.


def wide(name, code, new, flags, undefined, old, cl=None):
    """A shift or rotate of rbx."""
    before = {"rbx": old}
    if cl is not None:
        before["rcx"] = cl
    after = {"rbx": new, "flags": flags}
    CASES.append(Case(name, code, before, after, undefined))


OLD32, OLD64 = 0x1234567880000003, 0x800000F000000001
# insn, ModRM, 32 bit result and flags by 1, 64 bit result and flags by cl=36
for insn, modrm, new32, flags32, new64, flags64 in (
    ("rol", "c3", 0x00000007, "CF OF", 0x0000001800000F00, ""),
    ("ror", "cb", 0xC0000001, "CF", 0x000000001800000F, ""),
    ("rcl", "d3", 0x00000007, "CF OF", 0x0000001C00000780, ""),
    ("rcr", "db", 0xC0000001, "CF", 0x000000003800000F, ""),
    ("shl", "e3", 0x00000006, "CF PF OF", 0x0000001000000000, "PF"),
    ("shr", "eb", 0x40000001, "CF OF", 0x000000000800000F, "PF"),
    ("sar", "fb", 0xC0000001, "CF SF", 0xFFFFFFFFF800000F, "PF SF"),
):
    rotate = insn.startswith("r")
    kept = " PF AF ZF SF" if rotate else ""
    undefined = "" if rotate else "AF"
    flags = flags32 + kept
    wide(f"{insn} ebx, 1", "d1" + modrm, new32, flags, undefined, OLD32)
    undefined = "OF" if rotate else "AF OF"
    flags = flags64 + kept
    wide(
        f"{insn} rbx, cl=36",
        "48d3" + modrm,
        new64,
        flags,
        undefined,
        OLD64,
        36,
    )
OLD16 = 0x5A5A5A5A5A5A8003
wide("rol bx, 4", "66c1c304", 0x5A5A5A5A5A5A0038, KEPT, "OF", OLD16)
wide("shl bx, 4", "66c1e304", 0x5A5A5A5A5A5A0030, "PF", "AF OF", OLD16)
# The second operand is rdx.
wide("shld ebx, edx, 4", "0fa4d304", 0x0000003D, "", "AF OF", OLD32)
wide("shrd ebx, edx, 4", "0facd304", 0x88000000, "PF SF", "AF OF", OLD32)
new = 0x0000001D1D2D3D4D
wide("shld rbx, rdx, cl=36", "480fa5d3", new, "PF", "AF OF", OLD64, 36)
new = 0x4D5D6D7D8800000F
wide("shrd rbx, rdx, cl=36", "480fadd3", new, "PF", "AF OF", OLD64, 36)

# A count of zero, also 32 masked to zero, changes neither value nor flags.
# Each case shifts by the immediate 0 and then by cl=32.
for insn, by_imm, by_cl in (
    ("rol", "c1c000", "d3c0"),
    ("ror", "c1c800", "d3c8"),
    ("rcl", "c1d000", "d3d0"),
    ("rcr", "c1d800", "d3d8"),
    ("shl", "c1e000", "d3e0"),
    ("shr", "c1e800", "d3e8"),
    ("sar", "c1f800", "d3f8"),
    ("shld", "0fa4d000", "0fa5d0"),
    ("shrd", "0facd000", "0fadd0"),
):
    for flags in (ALL, ""):
        before = {"rax": 0x96969696, "rcx": 32, "flags": flags}
        name = f"{insn} eax by 0 and 32, flags '{flags}'"
        CASES.append(Case(name, by_imm + by_cl, before))

# popcnt counts the bits of the operand size, writes only that size (32 bits
# clear the upper half), sets ZF for a zero source and clears the others.
# size, prefixes, source, count
for size, prefix, source, count in (
    (16, "66f3", 0xFFFFFFFFFFFF00F1, 5),
    (32, "f3", 0xFFFFFFFF80000001, 2),
    (64, "f348", 0x8000000100000001, 3),
):
    for where, modrm, reg in (
        ("rbx", "c3", "rbx"),
        ("[rsi]", "06", "mem"),
        ("[rip]", "05{rip}", "mem"),
    ):
        name = f"popcnt {size} bit from {where}"
        after = {"rax": low("rax", count, size), "flags": ""}
        CASES.append(
            Case(
                name,
                f"{prefix}0fb8{modrm}",
                {reg: source},
                after,
            )
        )
for size, code, source in (
    (16, "66f30fb8c3", 0xFFFFFFFFFFFF0000),
    (32, "f30fb806", 0xFFFFFFFF00000000),
    (64, "f3480fb805{rip}", 0),
):
    reg = "rbx" if code.endswith("c3") else "mem"
    after = {"rax": low("rax", 0, size), "flags": "ZF"}
    name = f"popcnt {size} bit of zero"
    CASES.append(Case(name, code, {reg: source}, after))

# pop [rsp+8] checks the slot at the old rsp + 8 and stores 8 bytes above
# it. A later load of the checked slot must still get its content. rsp is a
# multiple of 16 here. It is moved by 8, so that the two slots are in
# different 16 byte blocks: otherwise the O3 CPU replays the load.
CASES.append(
    Case(
        "pop [rsp+8], then load the checked slot",
        # lea rsp, [rsp-8]; push rbx; push rcx; push rax; pop [rsp+8];
        # pop rdx; pop rbx; lea rsp, [rsp+8]
        "488d6424f8 5351508f4424085a5b 488d642408",
        after={"rdx": DEFAULTS["rcx"], "rbx": DEFAULTS["rax"]},
    )
)
assert len({case.name for case in CASES}) == len(CASES)


def flag_bits(names):
    return sum(1 << FLAGS[name] for name in names.split())


def values(changes):
    """The record of DEFAULTS with the given changes, as a dict."""
    record = {**DEFAULTS, **changes}
    record["flags"] = flag_bits(record["flags"])
    return {name: record[name] % 2**64 for name in FIELDS}


def make_program(cases, path):
    """Write a static x86-64 ELF program that runs the cases, writes their
    records to stdout and exits."""
    start = 0x80  # of the records in the file, behind the headers
    entry = BASE + start + RECORD.size * len(cases)

    def u32(value):
        return struct.pack("<I", value % 2**32)

    records = bytearray()
    code = bytearray()
    # rbp = 8, so that a base register that is wrongly added to a
    # RIP-relative address changes the result.
    code += bytes.fromhex("bd08000000")  # mov ebp, 8
    for case in cases:
        record = BASE + start + len(records)
        operand = case.at or record + case.offset
        at = {name: u32(record + 8 * i) for i, name in enumerate(FIELDS)}
        values_in = values(case.before)
        values_in["flags"] |= 0x202
        records += RECORD.pack(*values_in.values())

        code += b"\xbe" + u32(operand)  # mov esi, operand
        code += b"\xff\x34\x25" + at["flags"]  # push qword [flags]
        code += b"\x9d"  # popfq
        for name, reg in REGISTERS:  # mov reg, [..]
            code += bytes((0x48, 0x8B, reg, 0x25)) + at[name]
        code += b"\x48\x89\x24\x25" + at["rsp"]  # mov [..], rsp
        head, rip, tail = case.code.partition("{rip}")
        code += bytes.fromhex(head)
        if rip:
            end = entry + len(code) + 4 + len(tail) // 2
            code += u32(operand - end)
        code += bytes.fromhex(tail)
        for name, reg in REGISTERS:  # mov [..], reg
            code += bytes((0x48, 0x89, reg, 0x25)) + at[name]
        code += b"\x9c\x5f"  # pushfq; pop rdi
        code += b"\x48\x89\x3c\x25" + at["flags"]  # mov [..], rdi
        code += b"\x48\x29\x24\x25" + at["rsp"]  # sub [..], rsp

    code += bytes.fromhex("b801000000 bf01000000")  # mov eax, 1; mov edi, 1
    code += b"\xbe" + u32(BASE + start)  # mov esi, records
    code += b"\xba" + u32(len(records))  # mov edx, size
    code += bytes.fromhex("0f05")  # syscall (write)
    code += bytes.fromhex("b83c000000 31ff 0f05")  # exit(0)

    # ELF header and one program header: load the whole file, RWX.
    header = struct.pack(
        "<4s5B7xHHIQQQIHHHHHH",
        *(b"\x7fELF", 2, 1, 1, 0, 0, 2, 62, 1, entry, 64, 0, 0),
        *(64, 56, 1, 0, 0, 0),
    )
    header += struct.pack("<IIQQQQQQ", 1, 7, 0, BASE, BASE, SIZE, SIZE, 0x1000)
    image = header.ljust(start, b"\0") + records + code
    assert len(image) <= SIZE - 4
    path = Path(path)
    path.write_bytes(image.ljust(SIZE, b"\0"))
    path.chmod(0o755)


def compare(cases, output):
    """Return a line for each difference between output and the table."""
    if len(output) != RECORD.size * len(cases):
        return [f"The program wrote {len(output)} bytes of records"]
    errors = []
    for case, record in zip(cases, RECORD.iter_unpack(output)):
        if case.after == FAULT:
            errors.append(f"{case.name}: no {FAULT}")
            continue
        expected = values({**case.before, **case.after})
        for name, value in zip(FIELDS, record):
            want = expected[name]
            if name == "flags":
                compared = flag_bits(ALL) & ~flag_bits(case.undefined)
                value, want = (
                    " ".join(f for f in FLAGS if bits & flag_bits(f))
                    for bits in (value & compared, want & compared)
                )
            else:
                value, want = f"{value:#x}", f"{want:#x}"
            if value != want:
                errors.append(
                    f"{case.name}: {name} is '{value}', should be '{want}'"
                )
    return errors


def main():
    """Run the cases on this machine."""
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    with tempfile.TemporaryDirectory() as directory:
        program = Path(directory) / "cases"
        cases = [case for case in CASES if case.after != FAULT]
        make_program(cases, program)
        result = subprocess.run([program], capture_output=True)
        errors = compare(cases, result.stdout)
        faults = [case for case in CASES if case.after == FAULT]
        for case in faults:
            make_program([case], program)
            result = subprocess.run([program], capture_output=True)
            if result.returncode != -signal.SIGFPE:
                errors.append(f"{case.name}: no {FAULT}")
    print(*errors, sep="\n")
    print(f"{len(cases)} cases and {len(faults)} faults, {len(errors)} errors")
    return bool(errors)


if __name__ == "__main__":
    sys.exit(main())
