depends = "riscv-dyn-vlen"


def upgrader(cpt):
    """
    Extend RISC-V vector register state for the internal fault-only-first
    status register (vtmp_fof), growing regs.vector from 40 to 41 8192-byte
    registers (327680 -> 335872 bytes).
    """
    import re

    for sec in cpt.sections():
        res = re.fullmatch(r"(.+)\.xc\.(\d+)", sec)
        if not res:
            continue
        cpu, thread = res.groups()
        isa_section = cpu + ".isa"
        if not cpt.has_section(isa_section):
            isa_section += thread
        if cpt.get(isa_section, "isaName", fallback="") != "riscv":
            continue

        target_size = 41 * 8192
        values = cpt.get(sec, "regs.vector").split()
        if len(values) < target_size:
            values.extend(["0"] * (target_size - len(values)))
            cpt.set(sec, "regs.vector", " ".join(values))
