"""Small checks of the paired table: run with  PYTHONPATH=tools:$PYTHONPATH python3 -m pytest tools/test_report.py"""
import make_report


def row(controller, seed, clean, time=20.0, planner='NavFn', scenario='moving'):
    return dict(planner=planner, controller=controller, scenario=scenario, seed=seed, clean=clean, reached=1, time_s=time)


def test_exact_p_matches_hand_values():
    assert make_report.exact_p(0, 0) == 1.0
    assert make_report.exact_p(5, 5) == 1.0
    assert abs(make_report.exact_p(0, 5) - 2 / 32) < 1e-12      # 5 trips all one way: 2 x (1/32)


def test_paired_counts_only_trips_both_drove():
    rows = [row('A', s, 1) for s in range(1, 7)] + [row('B', s, 0, time=25.0) for s in range(1, 6)]   # B lacks seed 6
    make_report.CONTROLLERS[:] = ['A', 'B']
    table = make_report.paired(rows)
    assert table[1][:7] == ['NavFn', 'A', 'B', '5', '5', '0', '0.062']
    assert table[1][7] == '-5.0'
