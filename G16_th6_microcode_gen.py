#!/usr/bin/env python3
"""
G16_th6_microcode_gen.py  --  TARA 16-bit processor control ROM generator

Control ROM : 2048 words x 24 bits
ROM address : { Z, N, OPCODE[4:0], TSTATE[3:0] }   (Z is the MSB, decision D7)
Output      : Logisim "v2.0 raw" hex image

Implements opcodes 0..29 (MUL = 12 acts as NOP; 30, 31 act as NOP).

Hardware conventions used here (match the report):
  WR_SEL : 0 = Rd, 1 = R6, 2 = R7, 3 = Ra        <- Ra write index is 0b11
  QA_SEL : 0 = Ra, 1 = Rd, 2 = R6, 3 = R7
  SWAP   : T3 ACC<-Rd ; T4 MDR<-Ra ; T5 Rd<-MDR ; T6 Ra<-ACC (WR_SEL=3)   (7 states)
  SRL/SRR: T3 ACC<-Rd ; T4 ACC<-ACC shift Ra (LOAD_B, OP_SEL=SHL/SHR) ; T5 Rd<-ACC (6 states)

Usage:
  python3 G16_th6_microcode_gen.py                 # writes G16_control_rom.hex, runs all checks
  python3 G16_th6_microcode_gen.py --listing       # also prints every row
  python3 G16_th6_microcode_gen.py --out my.hex
  python3 G16_th6_microcode_gen.py --no-sim        # skip the software-model programs
"""
import argparse
import sys

# --------------------------------------------------------------------------
# Control word layout (LSB first, 24 bits)
# --------------------------------------------------------------------------
FIELDS = [  # name, lsb, width
    ("BUS_SRC",   0, 3),
    ("MAR_LOAD",  3, 1),
    ("MDR_LOAD",  4, 1),
    ("IR_LOAD",   5, 1),
    ("ACC_LOAD",  6, 1),
    ("PC_SEL",    7, 1),
    ("PC_LOAD",   8, 1),
    ("RF_WRITE",  9, 1),
    ("WR_SEL",   10, 2),
    ("QA_SEL",   12, 2),
    ("ALU_SEL",  14, 1),
    ("ALU_OUT",  15, 1),
    ("LOAD_B",   16, 1),
    ("OP_SEL",   17, 2),
    ("STATUS_WE", 19, 1),
    ("MEM_READ", 20, 1),
    ("MEM_WRITE", 21, 1),
    ("BYTE",     22, 1),
    ("STATE_RST", 23, 1),
]
FIELD = {n: (lo, w) for n, lo, w in FIELDS}
assert sum(w for _, _, w in FIELDS) == 24

# BUS_SRC codes
PC, MDR, ACC, IR, IMM, QA, QB, ZERO = range(8)
BUS_NAMES = ["PC", "MDR", "ACC", "IR", "IMM", "QA", "QB", "ZERO"]

# WR_SEL codes
WR_RD, WR_R6, WR_R7, WR_RA = 0b00, 0b01, 0b10, 0b11
# QA_SEL codes
QA_RA, QA_RD, QA_R6, QA_R7 = 0b00, 0b01, 0b10, 0b11
# OP_SEL codes
OP_OPC, OP_SHL, OP_SHR, OP_ADD = 0b00, 0b01, 0b10, 0b11

# Opcodes
(NOP, HLT, MOV, LIL, LIH, LDW, STW, LDB, STB, ADD, SUB, ADDI, MUL, AND, OR,
 XOR, NOT, SHL, SHR, SLT, BZ, BN, JMP, CALL, RET, PUSH, POP, SWAP, SRL,
 SRR) = range(30)
OPNAMES = ["NOP", "HLT", "MOV", "LIL", "LIH", "LDW", "STW", "LDB", "STB", "ADD",
           "SUB", "ADDI", "MUL", "AND", "OR", "XOR", "NOT", "SHL", "SHR", "SLT",
           "BZ", "BN", "JMP", "CALL", "RET", "PUSH", "POP", "SWAP", "SRL", "SRR",
           "(30)", "(31)"]
UNDEFINED = (MUL, 30, 31)

SAFE = {"STATE_RST": 1}          # word used for every unspecified address


def pack(row):
    """dict of fields -> 24-bit integer"""
    w = 0
    for name, val in row.items():
        lo, width = FIELD[name]
        assert 0 <= val < (1 << width), (name, val)
        w |= val << lo
    return w


def unpack(word):
    return {n: (word >> lo) & ((1 << w) - 1) for n, lo, w in FIELDS}


def describe(word):
    f = unpack(word)
    out = []
    if f["BUS_SRC"] or any(f[k] for k in ("MAR_LOAD", "MDR_LOAD", "IR_LOAD", "ACC_LOAD",
                                          "RF_WRITE", "PC_LOAD")):
        out.append("BUS=" + BUS_NAMES[f["BUS_SRC"]])
    for k in ("MAR_LOAD", "MDR_LOAD", "IR_LOAD", "ACC_LOAD", "PC_SEL", "PC_LOAD", "RF_WRITE"):
        if f[k]:
            out.append(k)
    if f["WR_SEL"]:
        out.append("WR_SEL=" + ["Rd", "R6", "R7", "Ra"][f["WR_SEL"]])
    if f["QA_SEL"]:
        out.append("QA_SEL=" + ["Ra", "Rd", "R6", "R7"][f["QA_SEL"]])
    for k in ("ALU_SEL", "ALU_OUT", "LOAD_B"):
        if f[k]:
            out.append(k)
    if f["OP_SEL"]:
        out.append("OP_SEL=" + ["", "SHL", "SHR", "ADD"][f["OP_SEL"]])
    for k in ("STATUS_WE", "MEM_READ", "MEM_WRITE", "BYTE", "STATE_RST"):
        if f[k]:
            out.append(k)
    return " ".join(out)


# --------------------------------------------------------------------------
# Row building blocks (each row is a dict of the fields it asserts)
# --------------------------------------------------------------------------
FETCH = [
    dict(BUS_SRC=PC, MAR_LOAD=1),              # T0  MAR <- PC
    dict(PC_LOAD=1, MEM_READ=1),               # T1  MDR <- mem[MAR], PC <- PC+2
    dict(BUS_SRC=MDR, IR_LOAD=1),              # T2  IR  <- MDR
]


def r_qa_to_acc(qa_sel=QA_RA):                 # ACC <- QA
    return dict(BUS_SRC=QA, ACC_LOAD=1, QA_SEL=qa_sel)


def r_alu(bus, op_sel=OP_OPC, qa_sel=QA_RA):   # ACC <- ACC op bus
    return dict(BUS_SRC=bus, ACC_LOAD=1, ALU_SEL=1, ALU_OUT=1, LOAD_B=1,
                OP_SEL=op_sel, QA_SEL=qa_sel)


def r_alu_const8(op_sel):                      # ACC <- ACC shifted by constant 8 (LIH only)
    return dict(ACC_LOAD=1, ALU_SEL=1, ALU_OUT=1, OP_SEL=op_sel)


def r_write_acc(wr_sel=WR_RD):                 # reg[wr_sel] <- ACC
    return dict(BUS_SRC=ACC, RF_WRITE=1, WR_SEL=wr_sel)


def r_write_mdr(wr_sel=WR_RD):                 # reg[wr_sel] <- MDR
    return dict(BUS_SRC=MDR, RF_WRITE=1, WR_SEL=wr_sel)


R_PC_FROM_ACC = dict(BUS_SRC=ACC, PC_SEL=1, PC_LOAD=1)

# Execute rows (start at T3). The last row of every list also gets STATE_RST.
EXEC = {
    NOP: [{}],
    MOV: [dict(BUS_SRC=QA, RF_WRITE=1)],
    LIL: [dict(BUS_SRC=IMM, RF_WRITE=1)],
    LIH: [
        r_qa_to_acc(QA_RD),                    # T3  ACC <- Rd
        r_alu_const8(OP_SHL),                  # T4  ACC <- ACC << 8
        r_alu_const8(OP_SHR),                  # T5  ACC <- ACC >> 8   (low byte of Rd)
        dict(BUS_SRC=ACC, MDR_LOAD=1),         # T6  MDR <- ACC
        dict(BUS_SRC=IMM, ACC_LOAD=1),         # T7  ACC <- imm8
        r_alu_const8(OP_SHL),                  # T8  ACC <- ACC << 8
        r_alu(MDR, OP_ADD),                    # T9  ACC <- ACC + MDR
        r_write_acc(),                         # T10 Rd  <- ACC
    ],
    ADDI: [r_qa_to_acc(QA_RD), r_alu(IMM, OP_ADD), r_write_acc()],
    NOT:  [r_qa_to_acc(), r_alu(ZERO), r_write_acc()],
    SHL:  [r_qa_to_acc(QA_RD), r_alu(IMM), r_write_acc()],
    SHR:  [r_qa_to_acc(QA_RD), r_alu(IMM), r_write_acc()],
    JMP:  [dict(BUS_SRC=PC, ACC_LOAD=1), r_alu(IMM, OP_ADD), R_PC_FROM_ACC],
    CALL: [dict(BUS_SRC=PC, ACC_LOAD=1, RF_WRITE=1, WR_SEL=WR_R6),   # R6 <- PC, ACC <- PC
           r_alu(IMM, OP_ADD), R_PC_FROM_ACC],
    RET:  [dict(BUS_SRC=QA, PC_SEL=1, PC_LOAD=1, QA_SEL=QA_R6)],
    PUSH: [
        r_qa_to_acc(QA_R7),                    # T3  ACC <- R7
        r_alu(IMM, OP_ADD),                    # T4  ACC <- ACC + 0xFFFE
        dict(BUS_SRC=ACC, MAR_LOAD=1, RF_WRITE=1, WR_SEL=WR_R7),     # T5 MAR, R7 <- ACC
        dict(BUS_SRC=QA, MDR_LOAD=1, QA_SEL=QA_RD),                  # T6 MDR <- Rs
        dict(MEM_WRITE=1),                     # T7  mem[MAR] <- MDR
    ],
    POP: [
        dict(BUS_SRC=QA, MAR_LOAD=1, ACC_LOAD=1, QA_SEL=QA_R7),      # T3 MAR, ACC <- R7
        dict(MEM_READ=1),                      # T4  MDR <- mem[MAR]
        r_write_mdr(),                         # T5  Rd  <- MDR
        r_alu(IMM, OP_ADD),                    # T6  ACC <- ACC + 2
        r_write_acc(WR_R7),                    # T7  R7  <- ACC
    ],

    # ---- register exchange and register-amount shifts -----------------------
    SWAP: [
        r_qa_to_acc(QA_RD),                                  # T3  ACC <- Rd
        dict(BUS_SRC=QA, MDR_LOAD=1, QA_SEL=QA_RA),          # T4  MDR <- Ra
        r_write_mdr(WR_RD),                                  # T5  Rd  <- MDR   (old Ra)
        r_write_acc(WR_RA),                                  # T6  Ra  <- ACC   (old Rd), WR_SEL=11
    ],
    SRL: [
        r_qa_to_acc(QA_RD),                                  # T3  ACC <- Rd
        r_alu(QA, OP_SHL, QA_RA),                            # T4  ACC <- ACC << Ra
        r_write_acc(),                                       # T5  Rd  <- ACC
    ],
    SRR: [
        r_qa_to_acc(QA_RD),
        r_alu(QA, OP_SHR, QA_RA),                            # T4  ACC <- ACC >> Ra (logical)
        r_write_acc(),
    ],
}

# Load / store / ALU-3-register groups
_EA = [r_qa_to_acc(), r_alu(IMM, OP_ADD), dict(BUS_SRC=ACC, MAR_LOAD=1)]   # T3..T5: MAR <- Rb+off5
EXEC[LDW] = _EA + [dict(MEM_READ=1), r_write_mdr()]
EXEC[LDB] = _EA + [dict(MEM_READ=1, BYTE=1), r_write_mdr()]
EXEC[STW] = _EA + [dict(BUS_SRC=QA, MDR_LOAD=1, QA_SEL=QA_RD), dict(MEM_WRITE=1)]
EXEC[STB] = _EA + [dict(BUS_SRC=QA, MDR_LOAD=1, QA_SEL=QA_RD), dict(MEM_WRITE=1, BYTE=1)]
for _op in (ADD, SUB, AND, OR, XOR, SLT):
    EXEC[_op] = [r_qa_to_acc(), r_alu(QB), r_write_acc()]

# Conditional branches: T3, T4 common; T5..T7 only when taken.
BRANCH_PRE = [
    r_qa_to_acc(QA_RD),                                        # T3  ACC <- Rt
    dict(BUS_SRC=ZERO, ALU_SEL=1, LOAD_B=1, OP_SEL=OP_ADD, STATUS_WE=1),   # T4 flags <- Rt + 0
]
BRANCH_TAKEN = [
    dict(BUS_SRC=PC, ACC_LOAD=1),                              # T5  ACC <- PC
    r_alu(IMM, OP_ADD),                                        # T6  ACC <- ACC + rel*2
    dict(R_PC_FROM_ACC),                                       # T7  PC  <- ACC
]


def branch_taken(op, z, n):
    return bool(z) if op == BZ else bool(n)


def row_for(op, t, z, n):
    """Control row (dict) for ROM address {z, n, op, t}."""
    if op == HLT:                      # D8: halt, IR keeps HLT, T0 resets forever
        return dict(SAFE)
    if t < 3:
        return dict(FETCH[t])
    k = t - 3
    if op in (BZ, BN):
        if k < 2:
            return dict(BRANCH_PRE[k])
        if not branch_taken(op, z, n):
            return dict(SAFE)          # not taken: ends at T5
        if k - 2 >= len(BRANCH_TAKEN):
            return dict(SAFE)
        row = dict(BRANCH_TAKEN[k - 2])
        if k - 2 == len(BRANCH_TAKEN) - 1:
            row["STATE_RST"] = 1
        return row
    prog = EXEC.get(op, [{}])          # MUL, 30, 31: NOP after fetch (D12)
    if k >= len(prog):
        return dict(SAFE)
    row = dict(prog[k])
    if k == len(prog) - 1:
        row["STATE_RST"] = 1
    return row


def addr(z, n, op, t):
    return (z << 10) | (n << 9) | (op << 4) | t


def build():
    rom = [pack(SAFE)] * 2048
    rows = [dict(SAFE) for _ in range(2048)]
    for z in (0, 1):
        for n in (0, 1):
            for op in range(32):
                for t in range(16):
                    r = row_for(op, t, z, n)
                    rows[addr(z, n, op, t)] = r
                    rom[addr(z, n, op, t)] = pack(r)
    return rom, rows


# --------------------------------------------------------------------------
# Self-checks
# --------------------------------------------------------------------------
GOLDEN = {   # expected words for the new instructions (opcode, t) -> word
    (SWAP, 3): 0x001045, (SWAP, 4): 0x000015, (SWAP, 5): 0x000201, (SWAP, 6): 0x800E02,
    (SRL, 3): 0x001045,  (SRL, 4): 0x03C045,  (SRL, 5): 0x800202,
    (SRR, 3): 0x001045,  (SRR, 4): 0x05C045,  (SRR, 5): 0x800202,
}


def run_checks(rom, rows):
    errs = []

    def err(msg):
        errs.append(msg)

    # 1. one bus source per word / ACC drives the bus only when ALU_SEL = 0
    for a, r in enumerate(rows):
        if r.get("BUS_SRC", 0) > 7:
            err(f"1: bad BUS_SRC at {a:#05x}")
        if r.get("BUS_SRC", 0) == ACC and "BUS_SRC" in r and r.get("ALU_SEL", 0):
            err(f"1: BUS=ACC with ALU_SEL=1 at {a:#05x}")
    print("check 1  one bus source per word, ACC on bus only with ALU_SEL=0 ...", "ok" if not errs else "FAIL")

    # 2. every opcode reaches STATE_RST for every Z,N, within T10
    n0 = len(errs)
    for z in (0, 1):
        for n in (0, 1):
            for op in range(32):
                end = next((t for t in range(16) if rows[addr(z, n, op, t)].get("STATE_RST")), None)
                if end is None or end > 10:
                    err(f"2: opcode {op} Z={z} N={n} does not finish by T10")
    print("check 2  every opcode reaches STATE_RST for every Z,N ............", "ok" if len(errs) == n0 else "FAIL")

    # 3. MEM_READ and MEM_WRITE never together; MDR_LOAD never with MEM_READ (D15)
    n0 = len(errs)
    for a, r in enumerate(rows):
        if r.get("MEM_READ") and r.get("MEM_WRITE"):
            err(f"3: MEM_READ and MEM_WRITE together at {a:#05x}")
        if r.get("MEM_READ") and r.get("MDR_LOAD"):
            err(f"3: MEM_READ and MDR_LOAD together at {a:#05x}")
    print("check 3  MEM_READ/MEM_WRITE exclusive ..............................", "ok" if len(errs) == n0 else "FAIL")

    # 4. write enables only with valid source data
    n0 = len(errs)
    for a, r in enumerate(rows):
        needs_bus = (r.get("MAR_LOAD") or r.get("MDR_LOAD") or r.get("IR_LOAD") or r.get("RF_WRITE")
                     or (r.get("PC_LOAD") and r.get("PC_SEL"))
                     or (r.get("ACC_LOAD") and not r.get("ALU_OUT")))
        if needs_bus and "BUS_SRC" not in r:
            err(f"4: bus load without a bus source at {a:#05x}")
        uses_alu = (r.get("ACC_LOAD") and r.get("ALU_OUT")) or r.get("STATUS_WE")
        if uses_alu and r.get("OP_SEL", 0) in (OP_OPC, OP_ADD) and not (r.get("LOAD_B") and r.get("ALU_SEL")):
            err(f"4: ALU result used without LOAD_B/ALU_SEL at {a:#05x}")
    print("check 4  write enables only with valid source data .................", "ok" if len(errs) == n0 else "FAIL")

    # 5. rows differ across Z,N only for the relevant condition
    n0 = len(errs)
    for op in range(32):
        for t in range(16):
            vals = {(z, n): rom[addr(z, n, op, t)] for z in (0, 1) for n in (0, 1)}
            if op == BZ:
                ok = vals[(0, 0)] == vals[(0, 1)] and vals[(1, 0)] == vals[(1, 1)]
            elif op == BN:
                ok = vals[(0, 0)] == vals[(1, 0)] and vals[(0, 1)] == vals[(1, 1)]
            else:
                ok = len(set(vals.values())) == 1
            if not ok:
                err(f"5: opcode {op} T{t} depends on an irrelevant condition")
    print("check 5  conditional rows differ only in the relevant flag .........", "ok" if len(errs) == n0 else "FAIL")

    # 6. undefined opcodes (and HLT) change no architectural state after fetch
    n0 = len(errs)
    for op in UNDEFINED + (HLT,):
        for t in range(3 if op != HLT else 0, 16):
            r = rows[addr(0, 0, op, t)]
            bad = [k for k in r if k != "STATE_RST"]
            if bad:
                err(f"6: opcode {op} T{t} asserts {bad}")
    print("check 6  undefined opcodes / HLT leave state untouched .............", "ok" if len(errs) == n0 else "FAIL")

    # 7. golden words for SWAP / SRL / SRR (WR_SEL=3 selects Ra)
    n0 = len(errs)
    for (op, t), w in GOLDEN.items():
        got = rom[addr(0, 0, op, t)]
        if got != w:
            err(f"7: {OPNAMES[op]} T{t}: got {got:06x}, expected {w:06x}")
    print("check 7  SWAP/SRL/SRR golden words .................................", "ok" if len(errs) == n0 else "FAIL")

    return errs


# --------------------------------------------------------------------------
# Software model of the datapath (runs the ROM on small test programs)
# --------------------------------------------------------------------------
M16 = 0xFFFF


def sext(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


class Cpu:
    F2_OPS = (MOV, NOT, SWAP, SRL, SRR)

    def __init__(self, rom, program, regs=None):
        self.rom = rom
        self.mem = bytearray(65536)
        for i, w in enumerate(program):
            self.mem[2 * i], self.mem[2 * i + 1] = w >> 8, w & 255
        self.r = list(regs or [0] * 8)
        self.PC = self.MAR = self.MDR = self.IR = self.ACC = 0
        self.Z = self.N = 0
        self.t = 0
        self.cycles = 0
        self.lengths = []
        self._len = 0

    def word(self, a):
        return (self.mem[a & M16] << 8) | self.mem[(a + 1) & M16]

    def imm(self, op):
        ir = self.IR
        if op in (LIL, LIH, SHL, SHR):
            return ir & 0xFF
        if op == ADDI:
            return sext(ir, 8) & M16
        if op in (LDW, STW, LDB, STB):
            return sext(ir, 5) & M16
        if op in (BZ, BN):
            return (sext(ir, 8) * 2) & M16
        if op in (JMP, CALL):
            return (sext(ir, 11) * 2) & M16
        if op == PUSH:
            return 0xFFFE
        if op == POP:
            return 0x0002
        return 0

    def alu(self, op, f, bus):
        a = self.ACC
        sel = f["OP_SEL"]
        if sel in (OP_SHL, OP_SHR):
            b = bus if op in self.F2_OPS else 8
            b &= 0xF            # Logisim shifter: 4-bit distance
            return ((a << b) & M16) if sel == OP_SHL else (a >> b)
        b = bus
        if sel == OP_ADD:
            return (a + b) & M16
        fn = {ADD: lambda: a + b, ADDI: lambda: a + b, SUB: lambda: a - b,
              AND: lambda: a & b, OR: lambda: a | b, XOR: lambda: a ^ b,
              NOT: lambda: ~a, SHL: lambda: a << (b & 0xF), SHR: lambda: a >> (b & 0xF),
              SLT: lambda: int(sext(a, 16) < sext(b, 16))}
        return fn.get(op, lambda: a + b)() & M16

    def step(self):
        op = self.IR >> 11
        cw = self.rom[addr(self.Z, self.N, op, self.t)]
        f = unpack(cw)
        rd, ra, rb = (self.IR >> 8) & 7, (self.IR >> 5) & 7, (self.IR >> 2) & 7
        qa = self.r[{QA_RA: ra, QA_RD: rd, QA_R6: 6, QA_R7: 7}[f["QA_SEL"]]]
        qb = self.r[rb]
        src = f["BUS_SRC"]
        if src == ACC and f["ALU_SEL"]:
            raise RuntimeError("bus conflict: ACC on bus with ALU_SEL=1")
        bus = [self.PC, self.MDR, self.ACC, self.IR, self.imm(op), qa, qb, 0][src]
        res = self.alu(op, f, bus)

        n = dict(r=list(self.r), PC=self.PC, MAR=self.MAR, MDR=self.MDR, IR=self.IR,
                 ACC=self.ACC, Z=self.Z, N=self.N)
        if f["MAR_LOAD"]:
            n["MAR"] = bus
        if f["MDR_LOAD"]:
            n["MDR"] = bus
        if f["MEM_READ"]:
            n["MDR"] = self.mem[self.MAR] if f["BYTE"] else self.word(self.MAR)
        if f["MEM_WRITE"]:
            if f["BYTE"]:
                self.mem[self.MAR] = self.MDR & 0xFF
            else:
                self.mem[self.MAR & M16] = self.MDR >> 8
                self.mem[(self.MAR + 1) & M16] = self.MDR & 0xFF
        if f["IR_LOAD"]:
            n["IR"] = bus
        if f["ACC_LOAD"]:
            n["ACC"] = res if f["ALU_OUT"] else bus
        if f["PC_LOAD"]:
            n["PC"] = bus if f["PC_SEL"] else (self.PC + 2) & M16
        if f["RF_WRITE"]:
            n["r"][{WR_RD: rd, WR_R6: 6, WR_R7: 7, WR_RA: ra}[f["WR_SEL"]]] = bus
        if f["STATUS_WE"]:
            n["Z"], n["N"] = int(res == 0), res >> 15
        self.r, self.PC, self.MAR, self.MDR, self.IR, self.ACC, self.Z, self.N = (
            n["r"], n["PC"], n["MAR"], n["MDR"], n["IR"], n["ACC"], n["Z"], n["N"])
        self.cycles += 1
        self._len += 1
        if f["STATE_RST"]:
            self.t = 0
            self.lengths.append(self._len)
            self._len = 0
        else:
            self.t += 1

    def run(self, limit=5000):
        while self.cycles < limit:
            if (self.IR >> 11) == HLT and self.t == 0:
                return self
            self.step()
        raise RuntimeError("program did not halt")


# tiny assembler helpers
def F0(op):               return op << 11
def F1(op, d, a, b):      return op << 11 | d << 8 | a << 5 | b << 2
def F2(op, d, s):         return op << 11 | d << 8 | s << 5
def F3(op, d, imm):       return op << 11 | d << 8 | (imm & 0xFF)
def F4(op, d, b, off):    return op << 11 | d << 8 | b << 5 | (off & 0x1F)
def F5(op, t, rel):       return op << 11 | t << 8 | (rel & 0xFF)
def F6(op, rel):          return op << 11 | (rel & 0x7FF)
def F7(op, s):            return op << 11 | s << 8


def run_programs(rom):
    ok = True

    def check(name, cond, info=""):
        nonlocal ok
        print(f"  {'ok  ' if cond else 'FAIL'} {name} {info}")
        ok &= bool(cond)

    print("software-model programs:")
    c = Cpu(rom, [F3(LIL, 1, 0x34), F3(LIH, 1, 0x12), F3(LIL, 2, 0x56),
                  F2(SWAP, 1, 2), F0(HLT)]).run()
    check("SWAP R1,R2", c.r[1] == 0x0056 and c.r[2] == 0x1234, f"R1={c.r[1]:04x} R2={c.r[2]:04x}")
    check("SWAP takes 7 states", c.lengths[3] == 7, f"({c.lengths[3]})")

    c = Cpu(rom, [F3(LIL, 1, 0x34), F3(LIH, 1, 0x12), F2(SWAP, 1, 1), F0(HLT)]).run()
    check("SWAP R1,R1 (same register)", c.r[1] == 0x1234, f"R1={c.r[1]:04x}")

    c = Cpu(rom, [F3(LIL, 3, 3), F3(LIL, 4, 2), F2(SRL, 3, 4), F0(HLT)]).run()
    check("SRL R3,R4  (3 << 2)", c.r[3] == 0x000C and c.r[4] == 2, f"R3={c.r[3]:04x}")
    check("SRL takes 6 states", c.lengths[2] == 6, f"({c.lengths[2]})")
    c = Cpu(rom, [F3(LIL, 3, 0x0C), F3(LIL, 4, 2), F2(SRR, 3, 4), F0(HLT)]).run()
    check("SRR R3,R4  (0x0C >> 2)", c.r[3] == 0x0003 and c.r[4] == 2, f"R3={c.r[3]:04x}")
    check("SRR takes 6 states", c.lengths[2] == 6, f"({c.lengths[2]})")
    c = Cpu(rom, [F3(LIL, 3, 1), F3(LIH, 3, 0x80), F3(LIL, 4, 15), F2(SRR, 3, 4), F0(HLT)]).run()
    check("SRR is logical (0x8001 >> 15 = 1)", c.r[3] == 0x0001, f"R3={c.r[3]:04x}")

    c = Cpu(rom, [F3(LIL, 1, 5), F3(LIL, 2, 7), F1(ADD, 3, 1, 2), F1(SUB, 4, 2, 1),
                  F1(SLT, 5, 1, 2), F3(ADDI, 1, -2), F0(HLT)]).run()
    check("ADD/SUB/SLT/ADDI", (c.r[3], c.r[4], c.r[5], c.r[1]) == (12, 2, 1, 3),
          f"{c.r[1:6]}")

    c = Cpu(rom, [F3(LIL, 1, 0x40), F3(LIL, 2, 0x99), F4(STW, 2, 1, 0), F4(LDW, 3, 1, 0),
                  F4(LDB, 4, 1, 1), F0(HLT)]).run()
    check("STW/LDW/LDB", c.r[3] == 0x0099 and c.r[4] == 0x99, f"R3={c.r[3]:04x} R4={c.r[4]:04x}")

    c = Cpu(rom, [F3(LIL, 1, 0), F5(BZ, 1, 1), F3(LIL, 2, 1), F3(LIL, 3, 7), F6(CALL, 1),
                  F0(HLT), F3(LIL, 4, 9), F0(RET)]).run()
    check("BZ taken, CALL/RET", c.r[2] == 0 and c.r[3] == 7 and c.r[4] == 9 and c.r[6] == 10,
          f"{c.r[:7]}")
    c = Cpu(rom, [F3(LIL, 1, 1), F5(BZ, 1, 1), F3(LIL, 2, 5), F0(HLT)]).run()
    check("BZ not taken", c.r[2] == 5 and c.lengths[1] == 6, f"R2={c.r[2]}")
    c = Cpu(rom, [F3(LIL, 1, 0xFF), F3(LIH, 1, 0xFF), F5(BN, 1, 1), F3(LIL, 2, 1), F0(HLT)]).run()
    check("BN taken on negative", c.r[2] == 0 and c.lengths[2] == 8, f"R2={c.r[2]}")

    c = Cpu(rom, [F3(LIL, 7, 0x80), F3(LIL, 1, 0x77), F7(PUSH, 1), F7(POP, 2), F0(HLT)]).run()
    check("PUSH/POP", c.r[2] == 0x77 and c.r[7] == 0x80, f"R2={c.r[2]:04x} R7={c.r[7]:04x}")
    return ok


# --------------------------------------------------------------------------
def write_hex(rom, path):
    with open(path, "w") as fh:
        fh.write("v2.0 raw\n")
        for i in range(0, len(rom), 8):
            fh.write(" ".join(f"{w:06x}" for w in rom[i:i + 8]) + "\n")


def print_listing(rom):
    for op in range(30):
        print(f"opcode {op} {OPNAMES[op]}")
        for t in range(16):
            variants = {(z, n): rom[addr(z, n, op, t)] for z in (0, 1) for n in (0, 1)}
            if len(set(variants.values())) == 1:
                w = variants[(0, 0)]
                if w == pack(SAFE) and t > 3 and op != HLT:
                    break
                print(f"  T{t:<2} {w:06x}  {describe(w)}")
                if w & (1 << 23):
                    break
            else:
                for (z, n), w in sorted(variants.items()):
                    print(f"  T{t:<2} Z={z} N={n} {w:06x}  {describe(w)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="G16_control_rom.hex")
    ap.add_argument("--listing", action="store_true")
    ap.add_argument("--no-sim", action="store_true")
    args = ap.parse_args()

    rom, rows = build()
    errs = run_checks(rom, rows)
    sim_ok = True if args.no_sim else run_programs(rom)
    if errs or not sim_ok:
        for e in errs:
            print("ERROR:", e)
        sys.exit(1)
    write_hex(rom, args.out)
    print(f"wrote {args.out} ({len(rom)} words x 24 bits)")
    if args.listing:
        print_listing(rom)


if __name__ == "__main__":
    main()
