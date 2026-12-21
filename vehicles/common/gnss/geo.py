"""Geodesia minima: WGS84 LLH <-> ECEF -> ENU locale (esatto, non flat-earth)."""
import math

A = 6378137.0                 # semiasse maggiore WGS84 [m]
F = 1 / 298.257223563
E2 = F * (2 - F)              # eccentricità al quadrato


def llh_to_ecef(lat_deg, lon_deg, h):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = A / math.sqrt(1 - E2 * s * s)
    return ((n + h) * c * math.cos(lon),
            (n + h) * c * math.sin(lon),
            (n * (1 - E2) + h) * s)


def ecef_to_enu(x, y, z, lat0_deg, lon0_deg, h0):
    x0, y0, z0 = llh_to_ecef(lat0_deg, lon0_deg, h0)
    dx, dy, dz = x - x0, y - y0, z - z0
    lat, lon = math.radians(lat0_deg), math.radians(lon0_deg)
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    e = -so * dx + co * dy
    n = -sl * co * dx - sl * so * dy + cl * dz
    u = cl * co * dx + cl * so * dy + sl * dz
    return e, n, u


def llh_to_enu(lat, lon, h, lat0, lon0, h0):
    return ecef_to_enu(*llh_to_ecef(lat, lon, h), lat0, lon0, h0)


def llh_to_enu_np(lat, lon, h, lat0, lon0, h0):
    """Versione vettoriale (numpy) per l'analisi."""
    import numpy as np
    lat_r, lon_r = np.radians(lat), np.radians(lon)
    s, c = np.sin(lat_r), np.cos(lat_r)
    n = A / np.sqrt(1 - E2 * s * s)
    x = (n + h) * c * np.cos(lon_r)
    y = (n + h) * c * np.sin(lon_r)
    z = (n * (1 - E2) + h) * s
    x0, y0, z0 = llh_to_ecef(lat0, lon0, h0)
    dx, dy, dz = x - x0, y - y0, z - z0
    la, lo = math.radians(lat0), math.radians(lon0)
    sl, cl, so, co = math.sin(la), math.cos(la), math.sin(lo), math.cos(lo)
    e = -so * dx + co * dy
    nn = -sl * co * dx - sl * so * dy + cl * dz
    u = cl * co * dx + cl * so * dy + sl * dz
    return e, nn, u


def nmea_gga(lat, lon, alt_msl, num_sv=12, quality=1, hdop=1.0, utc=None):
    """Costruisce una frase GGA (serve al caster per VRS / nearest base)."""
    import datetime as dt
    t = utc or dt.datetime.now(dt.timezone.utc)
    hhmmss = t.strftime("%H%M%S") + ".00"
    la, lo = abs(lat), abs(lon)
    lat_s = f"{int(la):02d}{(la - int(la)) * 60:09.6f}"
    lon_s = f"{int(lo):03d}{(lo - int(lo)) * 60:09.6f}"
    body = (f"GPGGA,{hhmmss},{lat_s},{'N' if lat >= 0 else 'S'},{lon_s},"
            f"{'E' if lon >= 0 else 'W'},{quality},{num_sv:02d},{hdop:.1f},"
            f"{alt_msl:.1f},M,0.0,M,,")
    cs = 0
    for ch in body.encode():
        cs ^= ch
    return f"${body}*{cs:02X}\r\n"
