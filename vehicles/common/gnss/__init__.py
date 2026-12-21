"""The GNSS receiver (u-blox ZED-F9P on a SparkFun GPS-RTK-SMA) and its NTRIP corrections.

Imported from gnss_lab (commit 46a226c): ``receiver``, ``ntrip``, ``stats``, ``geo``, ``sim`` and ``analyze``;
the dashboard is in ``web/``. The application around them is ``uw gnss`` (uw/gnss.py).

``receiver`` and ``sim`` need pyubx2, ``stats`` numpy, ``analyze`` matplotlib (never in the Pi's image).
``ntrip`` and ``geo`` need only the standard library.
"""
