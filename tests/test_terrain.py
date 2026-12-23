from mfs_pilot.cli import build_demo
from mfs_pilot.ctrl.enroute import Enroute
from mfs_pilot.terrain import TerrainWatch, ahead_points
from mfs_pilot.types import Waypoint


def test_floor_is_highest_point_ahead_plus_clearance():
    w = TerrainWatch(fetch=lambda pts: [100.0] * (len(pts) - 1) + [1500.0], threaded=False)
    assert w.floor_ft(44.0, 6.0, 0.0, [40.0]) == 6000.0        # 1500 m = 4921 ft + 1000, up to 500
    assert len(ahead_points(44.0, 6.0, [40.0, 90.0, 120.0])) <= 100


def test_game_route_is_followed_only_if_it_leads_to_the_goal():
    ac = build_demo("c172", seed=1)[1]
    st = build_demo("c172", seed=1)[0].read()
    st.lat, st.lon = 44.0, 6.0
    ctl = Enroute.__new__(Enroute)
    ctl.wps = [Waypoint(lat=45.0, lon=6.0)]
    st.raw.update(gps_plan=1, gps_wp_lat=44.2, gps_wp_lon=6.1)
    assert ctl._game_waypoint(st, 100000.0) == (44.2, 6.1)
    st.raw.update(gps_wp_lat=43.6)                              # behind us, away from the goal
    assert ctl._game_waypoint(st, 100000.0) is None
    assert ac is not None
    st.raw.update(gps_plan=1, gps_wp_lat=44.2)
    st.lat, st.lon = 44.19, 6.1                                 # reached that point ...
    assert ctl._game_waypoint(st, 100000.0) is None
    st.lat = 44.1                                               # ... and never go back to it
    assert ctl._game_waypoint(st, 100000.0) is None
    st.raw.update(gps_wp_lat=44.6)
    assert ctl._game_waypoint(st, 40000.0) is None              # close to the destination: own arrival
