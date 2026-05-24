#!/usr/bin/env python3
import os, sys, json, struct, math
from pathlib import Path

def quat_to_rot_matrix(q):
    # q = [w, x, y, z]
    w, x, y, z = q
    Nq = w*w + x*x + y*y + z*z
    if Nq < 1e-8:
        return [[1,0,0],[0,1,0],[0,0,1]]
    s = 2.0 / Nq
    wx = s * w * x; wy = s * w * y; wz = s * w * z
    xx = s * x * x; xy = s * x * y; xz = s * x * z
    yy = s * y * y; yz = s * y * z; zz = s * z * z
    R = [[1 - (yy + zz), xy - wz, xz + wy],
         [xy + wz, 1 - (xx + zz), yz - wx],
         [xz - wy, yz + wx, 1 - (xx + yy)]]
    return R

def make_homogeneous(R, t):
    T = [[R[0][0], R[0][1], R[0][2], t[0]],
         [R[1][0], R[1][1], R[1][2], t[1]],
         [R[2][0], R[2][1], R[2][2], t[2]],
         [0,0,0,1]]
    return T

def matmul4(A, B):
    # 4x4 matrices
    C = [[0]*4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            s = 0.0
            for k in range(4):
                s += A[i][k]*B[k][j]
            C[i][j] = s
    return C

def extract_flts_from_bin(path):
    with open(path, 'rb') as f:
        data = f.read()
    l = len(data)//4
    if l == 0:
        return []
    fmt = '<' + 'f'*l
    return struct.unpack(fmt, data)


def main():
    if len(sys.argv) < 4:
        print('Usage: nuScenes_to_kitti.py <v1.0-mini-root> <out_scans_dir> <out_pose_txt> [max_frames]')
        sys.exit(1)
    root = Path(sys.argv[1])
    out_scans = Path(sys.argv[2])
    out_pose = Path(sys.argv[3])
    max_frames = int(sys.argv[4]) if len(sys.argv) > 4 else None

    meta_root = root
    # Expect JSON files under the nuScenes folder (sample.json, sample_data.json, ego_pose.json, calibrated_sensor.json)
    with open(meta_root / 'sample.json') as f:
        samples = json.load(f)
    with open(meta_root / 'sample_data.json') as f:
        sample_data = json.load(f)
    with open(meta_root / 'ego_pose.json') as f:
        ego_poses = json.load(f)
    with open(meta_root / 'calibrated_sensor.json') as f:
        cal_sensors = json.load(f)

    # Build maps
    sample_data_map = {}
    for sd in sample_data:
        sample_data_map.setdefault(sd['sample_token'], []).append(sd)
    ego_map = {ep['token']:(ep['translation'], ep['rotation']) for ep in ego_poses}
    cal_map = {cs['token']:(cs['translation'], cs['rotation']) for cs in cal_sensors}

    out_scans.mkdir(parents=True, exist_ok=True)
    pose_lines = []
    written = 0

    for idx, sample in enumerate(samples):
        if max_frames and written >= max_frames:
            break
        token = sample['token']
        if token not in sample_data_map:
            continue
        # find LIDAR_TOP sample_data
        entries = sample_data_map[token]
        lidar_entry = None
        for e in entries:
            fname = e.get('filename','')
            if 'LIDAR_TOP' in fname:
                lidar_entry = e
                break
        if lidar_entry is None:
            continue
        raw_fname = lidar_entry.get('filename', '')
        # sanitize filename: remove literal escape sequences, actual newlines, whitespace and leading slashes
        raw_fname = raw_fname.replace('\\n', '').replace('\\r', '')
        raw_fname = raw_fname.replace('\n', '').replace('\r', '')
        raw_fname = raw_fname.strip().lstrip('./\\')
        filename = None
        # try resolving under meta_root and a few parent directories
        candidates = [meta_root] + list(meta_root.parents)[:3]
        for cand in candidates:
            cand_path = cand / raw_fname
            if cand_path.exists():
                filename = cand_path
                break
        if filename is None:
            # fallback: try to find by basename under a few parent roots
            bn = os.path.basename(raw_fname)
            found = None
            search_roots = [meta_root, meta_root.parent, meta_root.parent.parent]
            for rootcand in search_roots:
                if rootcand is None:
                    continue
                for dirpath, dirnames, filenames in os.walk(str(rootcand)):
                    if bn in filenames:
                        found = Path(dirpath) / bn
                        break
                if found:
                    break
            if found:
                filename = found
            else:
                print('Missing file:', meta_root / raw_fname)
                # debug: show raw filename representation and attempted candidates
                print('DEBUG raw filename repr:', repr(raw_fname))
                print('DEBUG attempted roots:', [str(c) for c in candidates])
                continue
        # read binary floats
        try:
            flts = extract_flts_from_bin(filename)
        except Exception as ex:
            print('Failed reading', filename, ex)
            continue
        if len(flts) % 4 != 0:
            # try to find pattern (if pcd header present skip it)
            print('Warning: {} length {} not divisible by 4'.format(filename, len(flts)))
        pts = flts
        npts = len(pts)//4
        out_file = out_scans / f"{written:06d}.bin"
        with open(out_file, 'wb') as f:
            # write as float32 little-endian x,y,z,intensity
            for i in range(npts):
                x = float(pts[4*i])
                y = float(pts[4*i+1])
                z = float(pts[4*i+2])
                intensity = float(pts[4*i+3]) if (4*i+3) < len(pts) else 0.0
                f.write(struct.pack('<ffff', x, y, z, intensity))

        # compute pose: T_world_ego * T_ego_sensor
        ego_pose_token = lidar_entry.get('ego_pose_token')
        cal_token = lidar_entry.get('calibrated_sensor_token')
        if ego_pose_token not in ego_map or cal_token not in cal_map:
            print('Missing pose tokens for', token)
            continue
        ego_t, ego_r = ego_map[ego_pose_token]
        cal_t, cal_r = cal_map[cal_token]
        R_ego = quat_to_rot_matrix(ego_r)
        T_ego = make_homogeneous(R_ego, ego_t)
        R_cal = quat_to_rot_matrix(cal_r)
        T_cal = make_homogeneous(R_cal, cal_t)
        T_ws = matmul4(T_ego, T_cal)
        # write top 3 rows and 4 cols as 12 floats, row-major
        line_vals = [T_ws[0][0],T_ws[0][1],T_ws[0][2],T_ws[0][3],
                     T_ws[1][0],T_ws[1][1],T_ws[1][2],T_ws[1][3],
                     T_ws[2][0],T_ws[2][1],T_ws[2][2],T_ws[2][3]]
        pose_lines.append(' '.join(['{:.6f}'.format(v) for v in line_vals]))

        written += 1
        if written % 50 == 0:
            print('Converted', written, 'frames')

    with open(out_pose, 'w') as f:
        for ln in pose_lines:
            f.write(ln + '\n')

    print('Done. Wrote', written, 'scans to', out_scans, 'and poses to', out_pose)

if __name__ == '__main__':
    main()
