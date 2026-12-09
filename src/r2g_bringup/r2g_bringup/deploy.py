"""Yerlesim (deployment) tablolari: hangi dugum nerede calisir, hangi konu ag baglantisindan gecer.

Hem launch dosyasi hem de deney calistirici (scripts/run_experiment.py) bu tek tanimi kullanir.

  distributed : dugum basina bir surec, tek makine, ag baglantisi yok
  split_edge  : ROBOT = sim(sensor/aktuator) + lokalizasyon + kontrol + guard + gorev
                EDGE  = algilama + haritalama + planlama            (kontrol dongusu robotta kapanir)
  split_cloud : ROBOT = sim(sensor/aktuator) + guard
                EDGE  = algilama + lokalizasyon + haritalama + planlama + kontrol + gorev
                                                                    (kontrol dongusu agin ustunden kapanir)
Aktarim satiri bicimi: 'kaynak|hedef|tip|yon|qos|oncelik'
"""

ALL_NODES = ['sim', 'perception', 'localization', 'mapping', 'planner', 'controller', 'guard', 'mission', 'monitor']

# dugum adi -> (paket, calistirilabilir, python modulu)
EXECUTABLES = {
    'sim': ('r2g_sim', 'sim', 'r2g_sim.sim_node'),
    'perception': ('r2g_core', 'perception', 'r2g_core.nodes.perception'),
    'localization': ('r2g_core', 'localization', 'r2g_core.nodes.localization'),
    'mapping': ('r2g_core', 'mapping', 'r2g_core.nodes.mapping'),
    'planner': ('r2g_core', 'planner', 'r2g_core.nodes.planner'),
    'controller': ('r2g_core', 'controller', 'r2g_core.nodes.controller'),
    'guard': ('r2g_core', 'guard', 'r2g_core.nodes.guard'),
    'mission': ('r2g_core', 'mission', 'r2g_core.nodes.mission'),
    'monitor': ('r2g_core', 'monitor', 'r2g_core.nodes.monitor'),
    'link': ('r2g_chaos', 'link_emulator', 'r2g_chaos.link_emulator'),
    'central': ('r2g_core', 'all_in_one', 'r2g_core.nodes.all_in_one'),
}

DEPLOY = {
    'central': {'nodes': ['central'], 'remaps': {}, 'relays': [], 'params': {}},
    'distributed': {'nodes': ALL_NODES, 'remaps': {}, 'relays': [], 'params': {}},
    'split_edge': {
        'nodes': ALL_NODES + ['link'],
        'remaps': {
            'perception': ['/scan:=/edge/scan', '/landmarks:=/edge/landmarks',
                           '/front_clearance:=/edge/front_clearance'],
            'mapping': ['/pose:=/edge/pose'],
            'planner': ['/pose:=/edge/pose', '/goal:=/edge/goal', '/plan:=/edge/plan'],
        },
        'relays': [
            '/scan|/edge/scan|sensor_msgs/msg/LaserScan|up|sensor|1',
            '/pose|/edge/pose|geometry_msgs/msg/PoseWithCovarianceStamped|up|sensor|2',
            '/goal|/edge/goal|geometry_msgs/msg/PoseStamped|up|latched|3',
            '/edge/landmarks|/landmarks|geometry_msgs/msg/PoseArray|down|sensor|1',
            '/edge/front_clearance|/front_clearance|sensor_msgs/msg/Range|down|sensor|2',
            '/edge/plan|/plan|nav_msgs/msg/Path|down|latched|3',
        ],
        'params': {},
    },
    'split_cloud': {
        'nodes': ALL_NODES + ['link'],
        'remaps': {
            'perception': ['/scan:=/edge/scan'],
            'localization': ['/odom:=/edge/odom'],
            'guard': ['/pose:=/onboard/pose'],
        },
        'relays': [
            '/scan|/edge/scan|sensor_msgs/msg/LaserScan|up|sensor|1',
            '/odom|/edge/odom|nav_msgs/msg/Odometry|up|sensor|2',
            '/edge/cmd_vel_nav|/cmd_vel_nav|geometry_msgs/msg/TwistStamped|down|cmd|3',
            '/pose|/onboard/pose|geometry_msgs/msg/PoseWithCovarianceStamped|down|sensor|1',
        ],
        'params': {'controller': {'cmd_topic': '/edge/cmd_vel_nav'}},
    },
}
