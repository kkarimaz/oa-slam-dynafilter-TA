#!/usr/bin/env python3
"""Write a synthetic tegrastats log (sudo format, with power rails) covering the last hour, for the mock self-test.

  python tools/fake_tegrastats.py <out.log>
Every sample has GR3D 30 %, GPU rail 1500 mW, so the per-run summary in oa3.evaluate is easy to check.
"""
import sys, time

t0 = time.time() - 3600
with open(sys.argv[1], "w") as f:
    for k in range(3700):
        ts = time.strftime("%m-%d-%Y %H:%M:%S", time.localtime(t0 + k))
        f.write("%s RAM 5000/30991MB (lfb 1x4MB) SWAP 0/15495MB (cached 0MB) CPU [20%%@2265,40%%@2265] EMC_FREQ 5%% "
                "GR3D_FREQ 30%% AUX@37C CPU@41C GPU@39.5C GPU 1500mW/1500mW CPU 2000mW/2000mW SOC 1200mW/1200mW\n" % ts)
