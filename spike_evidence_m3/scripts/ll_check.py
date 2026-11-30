#!/usr/bin/env python3
"""Criterion 5: fromLL/toLL of navsat_transform_node against the world's spherical coordinates.
Points are given in gz's local ENU (true east/north metres from the origin) and converted to
lat/lon with the same small-area WGS84 formula that matched gz's NavSat to 1 mm (block0)."""
import math, sys, rclpy
from rclpy.node import Node
from robot_localization.srv import FromLL, ToLL
sys.path.insert(0, '/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike')
from bagread import LAT0, LON0, A, E2
phi = math.radians(LAT0); s = 1 - E2 * math.sin(phi) ** 2
M_N = math.radians(1) * A * (1 - E2) / s ** 1.5; M_E = math.radians(1) * A / math.sqrt(s) * math.cos(phi)
def enu_to_ll(e, n):
    return LAT0 + n / M_N, LON0 + e / M_E
rclpy.init(); node = Node('ll_check')
fr = node.create_client(FromLL, '/fromLL'); to = node.create_client(ToLL, '/toLL')
for c in (fr, to):
    if not c.wait_for_service(timeout_sec=20):
        print('service missing', c.srv_name); sys.exit(1)
def call(c, req):
    for _ in range(50):
        f = c.call_async(req); rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        r = f.result()
        if r is not None:
            return r
    return None
for e, n in [(0, 0), (100, 0), (0, 100), (-100, 0), (-35, -1.8), (500, 500), (1000, 0)]:
    lat, lon = enu_to_ll(e, n)
    rq = FromLL.Request(); rq.ll_point.latitude = lat; rq.ll_point.longitude = lon; rq.ll_point.altitude = 0.0
    r = call(fr, rq)
    p = r.map_point
    rq2 = ToLL.Request(); rq2.map_point = p
    r2 = call(to, rq2)
    dlat = (r2.ll_point.latitude - lat) * M_N; dlon = (r2.ll_point.longitude - lon) * M_E
    print(f'ENU ({e:7.1f}, {n:7.1f}) -> lat {lat:.8f} lon {lon:.8f} -> fromLL map ({p.x:9.3f}, {p.y:9.3f}, {p.z:.2f})'
          f' [dx {p.x - e:+.3f} dy {p.y - n:+.3f}] -> toLL round trip error ({dlon:+.4f}, {dlat:+.4f}) m', flush=True)
