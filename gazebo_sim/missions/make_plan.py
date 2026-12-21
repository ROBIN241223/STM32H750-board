#!/usr/bin/env python3
"""Write a QGroundControl .plan (format v2) around the Gazebo home pad.

Usage: python3 make_plan.py OUT.plan [square_circle|straight]
square_circle: TAKEOFF 5 m -> WP (20 N, 0 E) -> WP (20 N, 20 E) ->
               LOITER_TURNS 1 lap, r = 8 m counter-clockwise around (0 N, 20 E) -> RTL
straight:      TAKEOFF 5 m -> WP (30 N, 0 E) -> RTL   (obstacle tests)
slalom:        TAKEOFF 5 m -> 10 WPs weaving through obstacle_course at 5 m: between
               the two poles, the 3 m gaps between the city blocks, along the west
               wall corridor and back through its 3 m door -> RTL. Most legs cross
               a building: the avoidance has to find the way.
gauntlet:      the hardest course, every test of obstacle_course in one flight
               (tools/gauntlet_score.py scores each): poles gap, hairpin, the two
               3 m city gaps, the west corridor with a 3 s precision hold, the
               3 m door, a climb over the 10 m route block at 12 m, a dive into
               the forest at 2.5 m (0.25 m trunks, 2.5 m apart) zig-zagging
               across it, an orbit 3.3 m off the tower, RTL and landing.
"""
import json, math, sys

HOME = (47.397742, 8.545594, 500.0)


def ll(north, east):
    lat = HOME[0] + math.degrees(north / 6378137.0)
    lon = HOME[1] + math.degrees(east / (6378137.0 * math.cos(math.radians(HOME[0]))))
    return lat, lon


def item(seq, cmd, params, north=None, east=None, alt=0.0, frame=3):
    if north is None:
        lat = lon = 0.0
    else:
        lat, lon = ll(north, east)
    return {"type": "SimpleItem", "doJumpId": seq + 1, "autoContinue": True,
            "command": cmd, "frame": frame,
            "params": params[:4] + [lat, lon, alt], "AltitudeMode": 1,
            "Altitude": alt, "AMSLAltAboveTerrain": None}


nan = None  # QGC writes NaN yaw as null
PLANS = {
    'square_circle': [
        item(0, 22, [0, 0, 0, nan], 0, 0, 5.0),
        item(1, 16, [0, 0, 0, nan], 20, 0, 6.0),
        item(2, 16, [0, 0, 0, nan], 20, 20, 6.0),
        item(3, 18, [1, 0, -8, 0], 0, 20, 6.0),
        item(4, 20, [0, 0, 0, 0], None, None, 0.0, frame=2),
    ],
    'slalom': [item(0, 22, [0, 0, 0, nan], 0, 0, 5.0)] + [
        item(i + 1, 16, [0, 0, 0, nan], n, e, 5.0) for i, (n, e) in enumerate([
            (8, 6),       # east of the route block
            (20, 9),      # between the poles (E 7 / E 11)
            (20, -2),     # back across, behind the route block
            (31.5, -9),   # 3 m gap between city_0 and city_1
            (31.5, 2),    # between the city rows
            (40.5, 0),    # 3 m gap between city_3 / city_1 and city_4
            (40.5, -17),  # out west along the same gap
            (22, -20),    # corridor between the west walls
            (14.5, -20),  # in front of the door (N 13-16 in wall E -14)
            (14.5, -9),   # through the door
        ])] + [item(11, 20, [0, 0, 0, 0], None, None, 0.0, frame=2)],
    'gauntlet': [item(0, 22, [0, 0, 0, nan], 0, 0, 5.0)] + [
        item(i + 1, 16, [hold, 0, 0, nan], n, e, alt) for i, (n, e, alt, hold) in enumerate([
            (8, 6, 5.0, 0),       # 1  warm-up, east of the route block
            (20, 9, 5.0, 0),      # 2  between the poles (E 7 / E 11, 3.2 m)
            (20, -2, 5.0, 0),     # 3  hairpin back behind the route block
            (31.5, -9, 5.0, 0),   # 4  3 m gap city_0 / city_1
            (40.5, -6.5, 5.0, 0), # 5  into the 3 m gap city_1 / city_4 (90 deg)
            (40.5, -17, 5.0, 0),  # 6  out west along it
            (22, -20, 5.0, 0),    # 7  west corridor between the walls
            (14.5, -20, 5.0, 3),  # 8  precision hold 3 s in front of the door
            (14.5, -9, 5.0, 0),   # 9  through the 3 m door
            (8, 0, 12.0, 0),      # 10 climb to 12 m
            (24, 0, 12.0, 0),     # 11 over the 10 m route block
            (-6, 7, 2.5, 0),      # 12 dive to the forest edge at 2.5 m (trees 4 m)
            (-30, 13, 2.5, 0),    # 13 diagonal through the forest
            (-8, 19, 2.5, 0),     # 14 zig-zag back
            (-30, 25, 2.5, 0),    # 15 and across again
            (-6, 27, 5.0, 0),     # 16 climb out over the trees (the orbit's way in has no planner)
        ])] + [
        item(17, 18, [1, 0, -4.5, 0], 0, 20, 5.0),   # 17 orbit the tower (r 1.2) at 4.5 m
        item(18, 20, [0, 0, 0, 0], None, None, 0.0, frame=2),
    ],
    'straight': [
        item(0, 22, [0, 0, 0, nan], 0, 0, 5.0),
        item(1, 16, [0, 0, 0, nan], 30, 0, 5.0),
        item(2, 20, [0, 0, 0, 0], None, None, 0.0, frame=2),
    ],
}
items = PLANS[sys.argv[2] if len(sys.argv) > 2 else 'square_circle']
plan = {
    "fileType": "Plan", "groundStation": "QGroundControl", "version": 1,
    "geoFence": {"circles": [], "polygons": [], "version": 2},
    "rallyPoints": {"points": [], "version": 2},
    "mission": {"cruiseSpeed": 3, "hoverSpeed": 3, "firmwareType": 12,
                "globalPlanAltitudeMode": 1, "vehicleType": 2, "version": 2,
                "plannedHomePosition": [HOME[0], HOME[1], HOME[2]],
                "items": items},
}
json.dump(plan, open(sys.argv[1], 'w'), indent=4)
print('wrote', sys.argv[1])
