#!/usr/bin/env python3
"""Draws the diagrams of docs/CODE_GUIDE.md and docs/CONTROLLERS.md. Edit below, then: python3 tools/draw_code_maps.py"""
import math
import os

from PIL import Image, ImageDraw, ImageFont

IMAGES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs', 'images')
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans{}.ttf'
TITLE, HEAD, BODY, SMALL = (ImageFont.truetype(FONT.format('-Bold'), 38), ImageFont.truetype(FONT.format('-Bold'), 25),
                            ImageFont.truetype(FONT.format(''), 22), ImageFont.truetype(FONT.format(''), 20))
INK, LINE = (20, 30, 45), (60, 75, 95)
OURS, UNITY, NAV2, DATA = (220, 235, 255), (232, 224, 250), (226, 230, 234), (255, 238, 204)


class Page:
    def __init__(self, title, width, height):
        self.image = Image.new('RGB', (width, height), 'white')
        self.draw = ImageDraw.Draw(self.image)
        self.draw.text((width / 2, 45), title, font=TITLE, fill=INK, anchor='mm')

    def box(self, x, y, w, h, head, lines=(), colour=OURS):
        self.draw.rounded_rectangle([x, y, x + w, y + h], 14, fill=colour, outline=LINE, width=2)
        rows = [(head, HEAD)] + [(text, BODY) for text in lines]
        top = y + h / 2 - 32 * (len(rows) - 1) / 2
        for i, (text, font) in enumerate(rows):
            assert font.getlength(text) <= w - 16 and 32 * len(rows) <= h, f'does not fit its box: {text}'
            self.draw.text((x + w / 2, top + 32 * i), text, font=font, fill=INK, anchor='mm')

    def arrow(self, points, label='', at=None, both=False):
        self.draw.line(points, fill=LINE, width=4, joint='curve')
        ends = [(points[-2], points[-1])] + ([(points[1], points[0])] if both else [])
        for (ax, ay), (bx, by) in ends:
            length = ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
            ux, uy = (bx - ax) / length, (by - ay) / length
            self.draw.polygon([(bx, by), (bx - 16 * ux - 9 * uy, by - 16 * uy + 9 * ux),
                               (bx - 16 * ux + 9 * uy, by - 16 * uy - 9 * ux)], fill=LINE)
        if label:
            box = self.draw.multiline_textbbox(at, label, font=SMALL, anchor='mm', align='center')
            self.draw.rectangle([box[0] - 4, box[1] - 3, box[2] + 4, box[3] + 3], fill='white')
            self.draw.multiline_text(at, label, font=SMALL, fill=INK, anchor='mm', align='center')

    def legend(self, y):
        x = 40
        for colour, text in ((OURS, 'our Python / settings'), (UNITY, 'our Unity (C#)'),
                             (NAV2, 'installed or third-party'), (DATA, 'data file')):
            self.draw.rounded_rectangle([x, y, x + 30, y + 30], 6, fill=colour, outline=LINE, width=2)
            self.draw.text((x + 40, y + 15), text, font=SMALL, fill=INK, anchor='lm')
            x += 90 + SMALL.getlength(text)

    def save(self, name):
        self.image.save(os.path.join(IMAGES, name))


def overview():
    p = Page('1. The folders and how they connect', 1400, 1100)
    p.box(470, 100, 460, 130, 'tools/', ['run, score and compare', 'benchmark, report, parity'])
    p.box(470, 340, 460, 160, 'terrain_nav_bringup/', ['launch file, maps,', 'shared settings,',
                                                      'adaptive node'])
    p.box(1040, 340, 320, 160, 'terrain_navigation/', ['nav2_params.yaml:', 'each algorithm\'s', 'settings'], DATA)
    p.box(40, 340, 320, 160, 'unity_project/', ['the second simulator', '(3D scene, robot)'], UNITY)
    p.box(470, 860, 460, 130, 'team_controllers/', ['teammate\'s controllers,', 'one per file'])
    p.arrow([(930, 470), (985, 470), (985, 925), (930, 925)], 'starts one,\nif chosen', (985, 800))
    p.box(470, 660, 460, 130, 'Nav2', ['plans the route and drives', '(installed with ROS 2)'], NAV2)
    p.box(40, 660, 320, 130, 'ROS-TCP-Endpoint', ['bridge: Unity <-> ROS'], NAV2)
    p.arrow([(700, 230), (700, 340)], 'starts it', (700, 285))
    p.arrow([(1040, 420), (930, 420)], 'read by', (985, 392))
    p.arrow([(700, 500), (700, 660)], 'starts, with\nthe settings', (700, 578))
    p.arrow([(470, 380), (360, 380)], 'scenario\nfiles', (415, 340))
    p.arrow([(200, 500), (200, 660)], 'sensors up,\ndrive commands down', (210, 578), both=True)
    p.arrow([(360, 725), (470, 725)], '', both=True)
    p.box(1040, 660, 320, 130, 'python_sim/', ['the Python simulator'])
    p.arrow([(880, 500), (880, 590), (1200, 590), (1200, 660)], 'starts it', (1040, 562))
    p.legend(1040)
    p.save('code_1_folders.png')


def startup():
    p = Page('2. What happens when a run starts', 1400, 1120)
    p.box(120, 100, 400, 100, 'benchmark.py', ['many runs, scored'])
    p.box(880, 100, 400, 100, 'you: ros2 launch', ['one run, to watch'])
    p.box(120, 280, 400, 100, 'sims.py', ['starts and stops a run'])
    p.box(450, 450, 500, 110, 'bringup.launch.py', ['reads the arguments, starts everything'])
    p.arrow([(320, 200), (320, 280)])
    p.arrow([(320, 380), (320, 505), (450, 505)], 'runs it', (320, 430))
    p.arrow([(1080, 200), (1080, 505), (950, 505)])
    p.box(120, 650, 500, 130, 'nav_config.py', ['nav.yaml + nav2_params.yaml', '-> one temporary settings file'])
    p.box(780, 650, 500, 130, 'scenario.py', ['scenarios/<name>.json', '-> temporary map for Nav2'])
    p.arrow([(560, 560), (560, 605), (370, 605), (370, 650)], 'asks for settings', (370, 612))
    p.arrow([(840, 560), (840, 605), (1030, 605), (1030, 650)], 'asks for the map', (1030, 612))
    p.box(40, 890, 300, 130, 'simulator', ['python_sim, or', 'bridge for Unity'])
    p.box(380, 890, 300, 130, 'map_server', ['+ map->odom', 'transform'], NAV2)
    p.box(720, 890, 300, 130, 'Nav2 servers', ['planner, controller,', 'safety and others'], NAV2)
    p.box(1060, 890, 300, 130, 'optional', ['adaptive, auto_goal,', 'RViz'])
    p.arrow([(700, 560), (700, 830)])
    p.draw.line([(190, 830), (1210, 830)], fill=LINE, width=4)
    for x in (190, 530, 870, 1210):
        p.arrow([(x, 830), (x, 890)])
    p.draw.text((720, 812), 'then starts', font=SMALL, fill=INK, anchor='lm')
    p.legend(1060)
    p.save('code_2_startup.png')


def simulators():
    p = Page('3. The two simulators', 1400, 1180)
    p.box(450, 100, 500, 100, 'scenarios/*.json', ['one file, used by both'], DATA)
    p.draw.text((330, 250), 'Python', font=HEAD, fill=INK, anchor='mm')
    p.draw.text((1070, 250), 'Unity', font=HEAD, fill=INK, anchor='mm')
    p.arrow([(450, 150), (330, 150), (330, 225)])
    p.arrow([(950, 150), (1070, 150), (1070, 225)])
    p.box(80, 290, 500, 130, 'scenario.py', ['lidar rays, collision distance,', 'moving obstacles'])
    p.box(80, 500, 500, 160, 'python_sim/sim.py', ['moves the robot every 0.02 s', 'and publishes what the', 'sensors would see'])
    p.arrow([(330, 420), (330, 500)], 'used by', (330, 460))
    p.box(820, 290, 500, 130, 'ScenarioLoader.cs', ['builds boxes, poles, movers', 'and goal on Play'], UNITY)
    p.box(820, 500, 500, 290, 'TurtleBot3 prefab (the robot)', ['AGVController: drives wheels',
          'LaserScanSensor: lidar', 'ROSTransformTreePublisher:', 'position', 'ROSClockPublisher: time'], UNITY)
    p.arrow([(1070, 420), (1070, 500)], 'the lidar sees them', (1070, 460))
    p.box(820, 870, 500, 100, 'ROS-TCP-Endpoint', ['port 10000'], NAV2)
    p.arrow([(1070, 790), (1070, 870)], '', both=True)
    p.box(200, 1020, 1000, 90, 'ROS topics: the same from either side',
          ['out: /clock  /scan  /odom  /tf        in: /cmd_vel'], DATA)
    p.arrow([(330, 660), (330, 1020)], '', both=True)
    p.arrow([(1070, 970), (1070, 1020)], '', both=True)
    p.legend(1130)
    p.save('code_3_simulators.png')


def driving():
    p = Page('4. The driving loop (who sends what to whom)', 1400, 1330)
    p.box(470, 100, 460, 90, 'the goal', ['/navigate_to_pose'], DATA)
    p.box(470, 270, 460, 130, 'bt_navigator', ['decides what to do next:', 'plan, follow or recover'], NAV2)
    p.arrow([(700, 190), (700, 270)])
    p.box(40, 500, 460, 160, 'planner_server', ['finds the route on the', 'global costmap', '(map + lidar)'], NAV2)
    p.box(900, 500, 460, 160, 'controller_server', ['follows the route on the', 'local costmap', '(lidar, 6 x 6 m)'], NAV2)
    p.arrow([(470, 335), (270, 335), (270, 500)], '1. plan (every 1 s)', (290, 420))
    p.arrow([(930, 335), (990, 335), (990, 500)], '2. follow the\nplanned path', (990, 430))
    p.box(470, 710, 460, 130, 'behavior_server', ['when stuck: spin, wait,', 'back up'], NAV2)
    p.arrow([(700, 400), (700, 710)], '3. if stuck', (700, 460))
    p.box(900, 910, 460, 100, 'velocity_smoother', ['limits acceleration'], NAV2)
    p.box(900, 1140, 460, 100, 'collision_monitor', ['slows down before a hit'], NAV2)
    p.box(40, 1140, 460, 100, 'simulator', ['Python or Unity'])
    p.arrow([(1130, 660), (1130, 910)], '/cmd_vel_nav', (1130, 780))
    p.arrow([(700, 840), (700, 960), (900, 960)], '/cmd_vel_nav', (700, 900))
    p.arrow([(1130, 1010), (1130, 1140)], '/cmd_vel_smoothed', (1130, 1075))
    p.arrow([(900, 1190), (500, 1190)], '/cmd_vel', (700, 1165))
    p.arrow([(100, 1140), (100, 660)], '/scan  /odom  /tf\n(used by all of Nav2)', (170, 780))
    p.box(1070, 250, 290, 100, 'adaptive.py', ['optional node'])
    p.arrow([(1230, 350), (1230, 500)], 'margin size', (1230, 420))
    p.legend(1280)
    p.save('code_4_driving.png')


def measuring():
    p = Page('5. Measuring and checking', 1400, 940)
    p.box(40, 110, 380, 100, 'simulator', ['true robot position'])
    p.box(510, 100, 380, 130, 'benchmark.py', ['sends the goal,', 'scores the drive'])
    p.box(980, 110, 380, 100, 'scenario.py', ['distance to obstacles'])
    p.arrow([(420, 160), (510, 160)], '/odom', (465, 135))
    p.arrow([(980, 160), (890, 160)])
    p.box(510, 310, 380, 100, 'results/*.csv', ['one row per run'], DATA)
    p.box(510, 490, 380, 100, 'report.py', ['tables per algorithm pair'])
    p.arrow([(700, 230), (700, 310)])
    p.arrow([(700, 410), (700, 490)])
    p.box(40, 660, 400, 160, 'check_parity.py', ['same commands to Python', 'and Unity: do they', 'behave alike?'])
    p.box(500, 660, 400, 160, 'run_tests.sh', ['runs all tests'])
    p.box(960, 660, 400, 160, 'the tests', ['test_scenario.py', 'test_nav_config.py', 'test_adaptive, _auto_goal', 'CoreTests.cs'])
    p.arrow([(900, 740), (960, 740)])
    p.legend(870)
    p.save('code_5_measuring.png')


ROUTE, TRY, PICK, OBSTACLE = (150, 158, 170), (170, 195, 235), (20, 100, 200), (205, 70, 60)


def arc(draw, x, y, curve, length, colour, width=3):
    """A path starting at (x, y) heading right; positive curve bends upwards."""
    points, heading = [(x, y)], 0.0
    for _ in range(20):
        heading += curve * length / 20
        x, y = x + length / 20 * math.cos(heading), y - length / 20 * math.sin(heading)
        points.append((x, y))
    draw.line(points, fill=colour, width=width, joint='curve')
    return x, y


def dot(draw, x, y, r, colour):
    draw.ellipse([x - r, y - r, x + r, y + r], fill=colour)


def ideas():
    """One small sketch per controller: blue dot = robot, grey = route, red = obstacle."""
    p = Page('How each controller picks its next move', 1500, 1270)
    d = p.draw
    panels = [('DWB', 'try many arcs, score them, take the best'), ('RPP', 'steer at a point ahead on the route'),
              ('MPPI', 'try random paths, average the good ones'), ('Graceful', 'one smooth curve to a target'),
              ('VO / TTC', 'drop arcs that will meet a mover'), ('StopWait', 'stop while something is ahead'),
              ('VFH+', 'pick a free direction'), ('APF', 'route pulls, obstacles push'),
              ('AdaptiveHybrid', 'switch between four behaviours')]
    for i, (name, idea) in enumerate(panels):
        x, y = 30 + 490 * (i % 3), 100 + 380 * (i // 3)
        d.rounded_rectangle([x, y, x + 470, y + 360], 14, outline=LINE, width=2)
        d.text((x + 235, y + 28), name, font=HEAD, fill=INK, anchor='mm')
        d.text((x + 235, y + 332), idea, font=SMALL, fill=INK, anchor='mm')
        rx, ry, gx = x + 60, y + 190, x + 420
        if name not in ('VFH+', 'AdaptiveHybrid'):
            d.line([(rx, ry), (gx, ry)], fill=ROUTE, width=8)
        if name in ('DWB', 'VO / TTC'):
            for k in range(-4, 5):
                arc(d, rx, ry, k * 0.0014, 220, TRY)
            arc(d, rx, ry, -0.0032 if name == 'VO / TTC' else 0.0, 270, PICK, 6)
        if name == 'DWB':
            dot(d, x + 300, y + 95, 28, OBSTACLE)
        if name in ('VO / TTC', 'StopWait'):
            dot(d, x + 290, y + 95, 26, OBSTACLE)
            p.arrow([(x + 290, y + 125), (x + 290, y + 170)])
        if name == 'RPP':
            px, py = rx + 150, ry - 60
            d.line([(rx, ry), (px, py), (rx + 300, py)], fill=ROUTE, width=8)
            d.line([(rx, ry), (rx + 70, ry - 8), (px, py)], fill=PICK, width=6, joint='curve')
            dot(d, px, py, 11, PICK)
            d.text((px, py - 30), 'look-ahead point', font=SMALL, fill=INK, anchor='mm')
        if name == 'MPPI':
            for k in range(26):
                arc(d, rx, ry, 0.0055 * math.sin(k * 2.4), 150 + 7 * (k % 9), TRY, 2)
            arc(d, rx, ry, 0.001, 260, PICK, 6)
            dot(d, x + 310, y + 255, 28, OBSTACLE)
        if name == 'Graceful':
            points = [(rx + 3 * s, ry - 90 * (3 * (s / 100) ** 2 - 2 * (s / 100) ** 3)) for s in range(101)]
            d.line(points, fill=PICK, width=6, joint='curve')
            dot(d, rx + 300, ry - 90, 11, PICK)
            d.text((rx + 300, ry - 120), 'target', font=SMALL, fill=INK, anchor='mm')
        if name == 'StopWait':
            d.rectangle([rx - 20, ry - 45, rx + 260, ry + 45], outline=OBSTACLE, width=3)
            d.text((rx + 120, ry + 70), 'watched box: stop', font=SMALL, fill=INK, anchor='mm')
        if name == 'VFH+':
            cx = x + 235
            for k in range(24):
                a = 2 * math.pi * k / 24
                blocked = k in (0, 1, 2, 22, 23)
                length = 55 if blocked else 120
                d.line([(cx, ry), (cx + length * math.cos(a), ry - length * math.sin(a))],
                       fill=OBSTACLE if blocked else TRY, width=3)
            a = 2 * math.pi * 3 / 24
            p.arrow([(cx, ry), (cx + 130 * math.cos(a), ry - 130 * math.sin(a))])
            dot(d, cx + 90, ry, 28, OBSTACLE)
            rx = cx
        if name == 'APF':
            dot(d, x + 190, y + 250, 30, OBSTACLE)
            p.arrow([(rx, ry), (rx + 130, ry)], 'pull', (rx + 160, ry - 22))
            p.arrow([(rx, ry), (rx - 10, ry - 90)], 'push', (rx - 5, ry - 110))
            d.line([(rx, ry), (rx + 120, ry - 90)], fill=PICK, width=6)
        if name == 'AdaptiveHybrid':
            for k, (mode, text) in enumerate((('RPP', 'follow'), ('WAIT', 'stop'), ('VO', 'dodge'), ('MPPI', 'unstick'))):
                p.box(x + 25 + 215 * (k % 2), y + 80 + 105 * (k // 2), 205, 85, mode, [text])
            continue
        dot(d, rx, ry, 16, PICK)
    p.save('controllers_ideas.png')


def hybrid_modes():
    p = Page('AdaptiveHybrid: which behaviour drives', 1400, 800)
    p.box(470, 300, 460, 150, 'RPP (default)', ['follow the route', 'VO drives instead near a wall (0.65 m)'])
    p.box(40, 100, 420, 150, 'VO', ['dodge, may reverse', 'held for 1.0 s'])
    p.box(940, 100, 420, 150, 'WAIT', ['stop', 'held for 0.3 s'])
    p.box(470, 620, 460, 130, 'MPPI', ['get unstuck', 'held for 2.5 s'])
    p.arrow([(520, 300), (320, 250)], 'mover faster than 0.8 m/s,\nor on a collision course', (290, 320))
    p.arrow([(880, 300), (1080, 250)], 'driving on would come\ntoo close to a slow mover', (1110, 320))
    p.arrow([(940, 140), (460, 140)], 'VO overrides WAIT', (700, 115))
    p.arrow([(700, 450), (700, 620)], 'barely moving for\n2 control steps', (700, 535))
    p.arrow([(470, 660), (240, 660), (240, 440), (470, 440)], '', None)
    p.draw.text((250, 560), 'when the hold time ends,\nback to RPP', font=SMALL, fill=INK)
    p.save('controllers_hybrid.png')


if __name__ == '__main__':
    for draw in (overview, startup, simulators, driving, measuring, ideas, hybrid_modes):
        draw()
    print('wrote docs/images/code_*.png and controllers_*.png')
