"""Small, validated TP-style language. No eval, file operations or host calls."""

import re
from dataclasses import dataclass

DEFAULT = """! Brick transfer   |   DI and register addresses in Guide
/PROG MAIN
R[3]=0
DO[3]=OFF
DO[4]=OFF
WAIT DI[3]=ON TIMEOUT LBL[80]
WAIT DI[4]=ON TIMEOUT LBL[80]
DO[2]=ON
CALL CHECK_PICK
IF R[3]=10, JMP LBL[90]
IF R[3]=20, JMP LBL[90]
J P[1]    ! Home
J P[2]    ! Pick_Approach
L P[3]    ! Pick
DO[1]=ON
WAIT DI[5]=ON TIMEOUT LBL[81]
L P[4]    ! Lift
J P[5]    ! Transit
J P[6]    ! Place_Approach
L P[7]    ! Place
DO[1]=OFF
WAIT DI[6]=ON TIMEOUT LBL[82]
L PR[1]   ! Retreat
J P[1]
R[1]=R[1]+1
DO[3]=ON
JMP LBL[99]
LBL[80]
R[3]=40
JMP LBL[90]
LBL[81]
R[3]=30
JMP LBL[90]
LBL[82]
R[3]=50
LBL[90]
DO[1]=OFF
DO[4]=ON
R[2]=R[2]+1
LBL[99]
DO[2]=OFF
END

/PROG CHECK_PICK
IF DI[1]=OFF, JMP LBL[10]
IF DI[2]=OFF, JMP LBL[20]
R[3]=1
JMP LBL[99]
LBL[10]
R[3]=10
JMP LBL[99]
LBL[20]
R[3]=20
LBL[99]
END"""


@dataclass(frozen=True)
class Op:
    line: int
    kind: str
    args: tuple


@dataclass
class Program:
    code: list
    labels: dict


NUM = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)"
# Whitespace is normalized before parsing. Register expressions allow a
# literal, a register copy, or one addition/subtraction of a literal.
PATTERNS = [
    ("MOVE", r"(J|L) (P|PR)\[(\d+)\]"),
    ("OUT", r"DO\[([1-4])\]\s*=\s*(ON|OFF)"),
    ("WAIT", r"WAIT DI\[([1-6])\]\s*=\s*(ON|OFF) TIMEOUT LBL\[(\d+)\]"),
    ("IF", r"IF DI\[([1-6])\]\s*=\s*(ON|OFF)\s*,\s*JMP LBL\[(\d+)\]"),
    ("IFREG", rf"IF R\[(10|[1-9])\]\s*=\s*({NUM})\s*,\s*JMP LBL\[(\d+)\]"),
    ("LABEL", r"LBL\[(\d+)\]"),
    ("JUMP", r"JMP LBL\[(\d+)\]"),
    ("CALL", r"CALL ([A-Z][A-Z_0-9]*)"),
    ("SET", rf"R\[(10|[1-9])\]\s*=\s*({NUM})"),
    ("COPY", rf"R\[(10|[1-9])\]\s*=\s*R\[(10|[1-9])\](?:\s*([+-])\s*({NUM}))?"),
    ("END", r"END"),
]


def compile_tp(source):
    programs = {}
    active = None
    for line, raw in enumerate(source.splitlines(), 1):
        s = " ".join(raw.partition("!")[0].upper().split())
        if not s:
            continue
        header = re.fullmatch(r"/PROG ([A-Z][A-Z0-9_]*)", s)
        if header:
            name = header[1]
            if name in programs:
                raise ValueError(f"Line {line}: duplicate program {name}.")
            active = programs[name] = Program([], {})
            continue
        if active is None:
            active = programs["MAIN"] = Program([], {})
        for kind, pattern in PATTERNS:
            m = re.fullmatch(pattern, s)
            if m:
                args = m.groups()
                if kind == "MOVE" and not 1 <= int(args[2]) <= (
                    5 if args[1] == "PR" else 10
                ):
                    raise ValueError(f"Line {line}: position index out of bounds.")
                if kind == "LABEL":
                    label = int(args[0])
                    if label in active.labels:
                        raise ValueError(f"Line {line}: duplicate label {label}.")
                    active.labels[label] = len(active.code)
                active.code.append(Op(line, kind, args))
                break
        else:
            raise ValueError(f"Line {line}: unsupported instruction or address: {s}")
    if "MAIN" not in programs:
        raise ValueError("Define /PROG MAIN as the entry point.")
    for name, block in programs.items():
        if not block.code or block.code[-1].kind != "END":
            raise ValueError(f"{name} must finish with END.")
        for op in block.code:
            if (
                op.kind in ("WAIT", "IF", "IFREG", "JUMP")
                and int(op.args[-1]) not in block.labels
            ):
                raise ValueError(f"Line {op.line}: missing local label {op.args[-1]}.")
            if op.kind == "CALL" and op.args[0] not in programs:
                raise ValueError(f"Line {op.line}: unknown program {op.args[0]}.")
    return programs
