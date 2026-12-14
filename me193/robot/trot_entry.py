"""One-time foot placement for the fixed-foot tall trot."""
import math

from me193.leg_coordinates import planar_fk, planar_ik
from me193.foot_diagnostics import apply_trims

TALL_ID = 'hardware-outward120-tall-trot'
STAGED_IDS = (TALL_ID, 'hardware-outward120-quick-trot', 'hardware-outward120-low-roll',
              'hardware-outward120-split-trot', 'hardware-outward120-level-trot', 'hardware-outward120-stride-trot',
              'hardware-outward120-simple-crawl', 'hardware-outward120-dog-paddle')
DURATION = 1.6
ORDER = ('fl', 'rr', 'fr', 'rl')


def smooth(u):
    u = min(1., max(0., u))
    return u*u*(3-2*u)


class TrotEntry:
    def __init__(self, config, positions, gait):
        goal = dict(gait['trajectory']['frames'][0]['positions'])
        apply_trims(config, goal)
        self.points = []
        self.elapsed = 0.
        for leg in ORDER:
            h, k = leg+'_hip', leg+'_knee'
            start = planar_fk(positions[h], positions[k])
            finish = planar_fk(goal[h], goal[k])
            self.points.append((h,k,start,finish))
        # A repeat from the end of the cycle already has its feet in place.
        self.needed = any(math.dist(a,b) > .008 for _,_,a,b in self.points)

    def sample(self, elapsed):
        u = elapsed/DURATION
        result = {}
        for i, (h,k,(x0,z0),(x1,z1)) in enumerate(self.points):
            a = smooth(4*u-i)
            down = z0 + (z1-z0)*smooth(u) - .016*math.sin(math.pi*a)
            result[h],result[k] = planar_ik(x0+(x1-x0)*a, down)
        return result
