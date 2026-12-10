#!/usr/bin/env python3
"""Write a QGroundControl .plan (format v2) around the Gazebo home pad.

Usage: python3 make_plan.py OUT.plan [square_circle|straight]
square_circle: TAKEOFF 5 m -> WP (20 N, 0 E) -> WP (20 N, 20 E) ->
               LOITER_TURNS 1 lap, r = 8 m counter-clockwise around (0 N, 20 E) -> RTL
straight:      TAKEOFF 5 m -> WP (30 N, 0 E) -> RTL   (obstacle tests)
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
