#!/usr/bin/env python3
"""Headless result collector for the VI-MEAN demo: counts estimator poses, GPU depth maps,
point clouds and OpenChisel meshes; at the end saves the TSDF mesh to PLY and prints a verdict."""
import sys, time, math, rospy, rosgraph
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, PointCloud2
from visualization_msgs.msg import Marker
from geometry_msgs.msg import TransformStamped
import numpy as np

wall_timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
out_ply = sys.argv[2] if len(sys.argv) > 2 else '/out/vi_mean_mesh.ply'
st = dict(path_len=0, path_xyz=None, ref=0, cur=0, depth=0, valid_px=[], cloud=0, cloud_pts=0, mesh=0, mesh_tris=0)

gt = []
def on_vicon(m):
    t = m.transform.translation; gt.append((m.header.stamp.to_sec(), t.x, t.y, t.z))

def ate(path_msg):
    # associate estimated keyframe poses with Vicon ground truth (|dt| < 10 ms), align with
    # Umeyama (rotation + translation; scale reported separately) and return the RMSE in metres
    if not gt or path_msg is None: return None
    g = np.array(gt); g = g[np.argsort(g[:, 0])]
    est, ref = [], []
    for q in path_msg.poses:
        t = q.header.stamp.to_sec(); i = np.searchsorted(g[:, 0], t)
        for j in (i - 1, i):
            if 0 <= j < len(g) and abs(g[j, 0] - t) < 0.01:
                p = q.pose.position; est.append([p.x, p.y, p.z]); ref.append(g[j, 1:]); break
    if len(est) < 10: return None
    A, B = np.array(est), np.array(ref)
    ma, mb = A.mean(0), B.mean(0); X, Y = A - ma, B - mb
    U, D, Vt = np.linalg.svd(Y.T @ X / len(A))
    S = np.eye(3); S[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ S @ Vt
    scale = np.trace(np.diag(D) @ S) / (X ** 2).sum(1).mean()
    e_se3 = np.sqrt((((R @ X.T).T - Y) ** 2).sum(1).mean())
    e_sim3 = np.sqrt((((scale * R @ X.T).T - Y) ** 2).sum(1).mean())
    gt_len = float(np.sum(np.linalg.norm(np.diff(B, axis=0), axis=1)))
    return len(A), e_se3, e_sim3, scale, gt_len

last_path = [None]
def on_path(m):
    last_path[0] = m
    st['path_len'] = len(m.poses)
    if m.poses:
        p = m.poses[-1].pose.position; st['path_xyz'] = (p.x, p.y, p.z)
        pts = np.array([[q.pose.position.x, q.pose.position.y, q.pose.position.z] for q in m.poses])
        st['path_m'] = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1))) if len(pts) > 1 else 0.0
def on_ref(m): st['ref'] += 1
def on_cur(m): st['cur'] += 1
def on_depth(m):
    st['depth'] += 1
    try:
        a = np.frombuffer(m.data, dtype=np.float32).reshape(m.height, m.width)
        v = np.isfinite(a) & (np.nan_to_num(a) > 0.3) & (np.nan_to_num(a) < 10.0)
        st['valid_px'].append(float(v.mean()))
        if v.any(): st['median_depth'] = float(np.median(a[v]))
    except Exception as e:
        st['depth_err'] = str(e)
def on_cloud(m): st['cloud'] += 1; st['cloud_pts'] = max(st['cloud_pts'], m.width * m.height)
def on_mesh(m):
    st['mesh'] += 1; st['mesh_tris'] = max(st['mesh_tris'], len(m.points) // 3)

rospy.init_node('vimean_monitor', disable_signals=True)
rospy.Subscriber('/self_calibration_estimator/path', Path, on_path)
rospy.Subscriber('/vicon/firefly_sbx/firefly_sbx', TransformStamped, on_vicon, queue_size=1000)
rospy.Subscriber('/self_calibration_estimator/ref_pose', PoseStamped, on_ref)
rospy.Subscriber('/self_calibration_estimator/cur_pose', PoseStamped, on_cur)
rospy.Subscriber('/stereo_mapper/depth/image_raw', Image, on_depth, queue_size=50)
rospy.Subscriber('/stereo_mapper/point_cloud2', PointCloud2, on_cloud, queue_size=50)
rospy.Subscriber('/Chisel/full_mesh', Marker, on_mesh, queue_size=5)

t0 = time.time(); last = 0
master = rosgraph.Master('/vimean_monitor')
player_seen = False
while time.time() - t0 < wall_timeout:
    time.sleep(2)
    nodes = [n for n in master.getSystemState()[0] for n in n[1]]
    if '/player' in nodes: player_seen = True
    if time.time() - last > 15:
        last = time.time()
        print('[monitor] t=%.0fs path=%d ref/cur=%d/%d depth=%d cloud=%d mesh_msgs=%d tris=%d' % (
            time.time() - t0, st['path_len'], st['ref'], st['cur'], st['depth'], st['cloud'], st['mesh'], st['mesh_tris']), flush=True)
    if player_seen and '/player' not in nodes:
        print('[monitor] bag playback finished', flush=True); time.sleep(8); break

saved = False
try:
    from chisel_ros.srv import SaveMeshService
    rospy.wait_for_service('/Chisel/SaveMesh', 10)
    rospy.ServiceProxy('/Chisel/SaveMesh', SaveMeshService)(out_ply)
    saved = True
except Exception as e:
    print('[monitor] SaveMesh failed:', e)

vp = np.mean(st['valid_px']) if st['valid_px'] else 0.0
print('[demo] estimator: path poses=%d, path length=%.2f m, last position=%s' % (
    st['path_len'], st.get('path_m', 0.0), st['path_xyz']))
print('[demo] stereo_mapper (CUDA): depth maps=%d, mean valid-pixel ratio=%.2f, median depth=%.2f m, max cloud pts=%d' % (
    st['depth'], vp, st.get('median_depth', float('nan')), st['cloud_pts']))
print('[demo] OpenChisel: mesh msgs=%d, max triangles=%d, ply saved=%s (%s)' % (st['mesh'], st['mesh_tris'], saved, out_ply))
a = ate(last_path[0])
if a:
    print('[demo] trajectory vs Vicon: %d matched poses, GT length %.1f m, ATE RMSE %.3f m (SE3 align), %.3f m (Sim3 align, scale %.3f)' % (a[0], a[4], a[1], a[2], a[3]))
else:
    print('[demo] trajectory vs Vicon: not available')
ok = st['path_len'] > 10 and st['depth'] > 5 and st['mesh_tris'] > 0 and (a is None or a[1] < 1.0)
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'), flush=True)
sys.exit(0 if ok else 1)
