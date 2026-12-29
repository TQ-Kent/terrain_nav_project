"""AdaptiveSwerve: AdaptiveHybrid's choice of behaviour, with Swerve as the dodge. Ours, not the teammate's.

RPP follows the route when nothing is near, Swerve takes over where AdaptiveHybrid would use VO or WAIT, and MPPI gets the
robot unstuck. The demo shows Swerve's turns as mode VO.
"""
from team_controllers.adaptive_hybrid import AdaptiveHybrid
from team_controllers.swerve import Swerve


class AdaptiveSwerve(AdaptiveHybrid):
    split_movers = True

    def __init__(self, walls, v_max, w_max):
        super().__init__(walls, v_max, w_max)
        self.vo = Swerve(walls, v_max, w_max)

    def request(self, pose, tracks):
        return 'VO' if super().request(pose, tracks) else None     # no WAIT: Swerve stops by itself when it has to
