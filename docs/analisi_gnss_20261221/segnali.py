"""C/N0 mediano per segnale, terra contro tetto, dai NAV-SIG delle sessioni in ~/data/gnss."""
import io, sys, statistics as st, collections
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from uw.deps import require
require("pyubx2", "pyubx2", "1.4.2")
from pyubx2 import UBXReader, UBX_PROTOCOL
NAMES = {(0,0):"GPS L1 C/A",(0,3):"GPS L2 CL",(0,4):"GPS L2 CM",(2,0):"GAL E1 C",(2,1):"GAL E1 B",(2,5):"GAL E5b I",(2,6):"GAL E5b Q",(3,0):"BDS B1I D1",(3,1):"BDS B1I D2",(3,2):"BDS B2I D1",(3,3):"BDS B2I D2",(6,0):"GLO L1",(6,2):"GLO L2"}
res = {}
for label, s in (("P1 terra", "20261221_160538_P1"), ("P2 tetto", "20261221_162728_P2")):
    cno = collections.defaultdict(list)
    for _, m in UBXReader(open(Path.home() / "data/gnss" / s / "raw.ubx", "rb"), protfilter=UBX_PROTOCOL, quitonerror=0):
        if m is None or m.identity != "NAV-SIG": continue
        for i in range(1, m.numSigs + 1):
            g, sig, c = (getattr(m, f"{k}_{i:02d}") for k in ("gnssId", "sigId", "cno"))
            if c: cno[(g, sig)].append(c)
    res[label] = {k: (st.median(v), len(v)) for k, v in cno.items()}
print("segnale            | P1 terra (mediana, campioni) | P2 tetto")
for k in sorted(set(res["P1 terra"]) | set(res["P2 tetto"])):
    if k in NAMES:
        print(f"{NAMES[k]:18} | {res['P1 terra'].get(k)} | {res['P2 tetto'].get(k)}")
