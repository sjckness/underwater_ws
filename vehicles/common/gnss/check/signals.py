"""u-blox gnssId / sigId: which satellites are tracked on two bands."""
GNSS = {0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou", 5: "QZSS", 6: "GLONASS"}
#: (gnssId, sigId) of the upper band (L1, E1, B1); every other signal is the second band (L2, E5, B2, L5)
UPPER = {(0, 0), (1, 0), (2, 0), (2, 1), (3, 0), (3, 1), (3, 5), (3, 6), (5, 0), (5, 1), (6, 0)}


def dual_band(signals: dict):
    """``signals``: (gnssId, svId) -> {sigId: C/N0}. Returns (satellites, satellites with both bands,
    {(gnssId, "L1"|"L2/L5"): [C/N0, ...]})."""
    both, cno = 0, {}
    for (g, _), sigs in signals.items():
        bands = set()
        for sig, value in sigs.items():
            band = "L1" if (g, sig) in UPPER else "L2/L5"
            bands.add(band)
            cno.setdefault((g, band), []).append(value)
        both += len(bands) == 2
    return len(signals), both, cno
