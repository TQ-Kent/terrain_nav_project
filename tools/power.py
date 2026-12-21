#!/usr/bin/env python3
"""How many paired trips are needed? For n trips on which two controllers are compared (the same trips for both) and a
share d of trips where their outcomes differ, prints the smallest difference in clean-trip share that the exact
paired test (as in make_report.paired) finds with 80 % power at p < 0.05, before any correction for many comparisons.
  python3 tools/power.py
"""
import math


def p_value(a, b):
    n = a + b
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, k) for k in range(min(a, b) + 1)) / 2 ** n)


def power(n, d, delta):
    """Chance of p < 0.05 when a share d of the n trips differ, and the first is clean on `delta` more of all trips."""
    q = min(1.0, (1 + delta / d) / 2)       # of the differing trips, the share where only the first was clean
    total = 0.0
    for m in range(n + 1):
        weight = math.comb(n, m) * d ** m * (1 - d) ** (n - m)
        total += weight * sum(math.comb(m, a) * q ** a * (1 - q) ** (m - a) for a in range(m + 1) if p_value(a, m - a) < 0.05)
    return total


def smallest_difference(n, d):
    for k in range(1, int(d * 100) + 1):
        if power(n, d, k / 100) >= 0.8:
            return k
    return None


if __name__ == '__main__':
    print('smallest detectable difference in clean trips (percentage points), 80 % power')
    print('trips   ' + '  '.join(f'd={d:.1f}' for d in (0.2, 0.3, 0.4)))
    for n in (10, 15, 30, 60, 120):
        print(f'{n:5d}   ' + '  '.join(f'{smallest_difference(n, d) or "--":>5}' for d in (0.2, 0.3, 0.4)))
