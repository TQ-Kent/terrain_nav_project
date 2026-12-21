"""PurePursuit: the floor baseline. The same steering as RPP above, but blind: it never sees a wall or a moving obstacle.

It still runs behind Nav2's collision monitor, so it shows what that safety layer alone achieves. A controller that
cannot beat it on the moving maps is not avoiding anything.
"""
import numpy as np

from team_controllers.rpp import Rpp


class PurePursuit(Rpp):
    def gap(self, rx, ry, tracks, tp, predict=True):
        return np.full(np.shape(rx), 10.0)
