"""Generate legacy GUI bags without changing source images or header stamps."""
import bisect
import copy
import csv
import json
from pathlib import Path
import numpy as np
import rosbag
import rospy
import yaml
from sensor_msgs.msg import CameraInfo
from marine_acoustic_msgs.msg import SonarImage
import imaging_sonar_calibration as isc

WS = Path('/jl/imaging_sonar_calibration_ws')
SOURCE = Path('/jl/data/sonar_camera_20261203')
OUT = SOURCE / 'gui_sync_35ms'
OUT.mkdir(exist_ok=True)
CAL = yaml.safe_load((WS/'intrinsics_20261203/camera.yaml').read_text())
CAM = '/usb_cam/image_raw'
PING = '/sonar_oculus_node/ping'
GUI_CAM = '/raven/stereo/left/image_raw'
GUI_INFO = '/raven/stereo/left/camera_info'
GUI_SON = '/raven/oculus/sonar_image'
SLOP_NS = 35_000_000

def convert(msg):
    assert msg.ping.encoding in ('8UC1', 'mono8')
    assert len(msg.bearings) == msg.num_beams
    assert len(msg.ping.data) == msg.num_ranges * msg.num_beams
    assert msg.range_resolution > 0
    angles = np.asarray(msg.bearings, dtype=np.float64) * np.pi / 18000
    assert np.all(np.diff(angles) > 0)
    # This driver has a malformed sensor_msgs/Image.step (398, not 512).
    # Use OculusPing dimensions and packed bytes, not cv_bridge's Image decoder.
    matrix = np.frombuffer(msg.ping.data, np.uint8).reshape(msg.num_ranges, msg.num_beams)
    out = SonarImage()
    out.header = copy.deepcopy(msg.header)
    out.frequency = msg.frequency
    out.sound_speed = msg.speed_of_sound
    # Unknown beam widths remain zero rather than assuming a device model.
    out.azimuth_angles = angles.tolist()
    out.elevation_angles = []
    out.ranges = ((np.arange(msg.num_ranges) + .5) * msg.range_resolution).tolist()
    out.is_bigendian = False
    out.data_size = 1
    out.intensities = matrix.T.copy().tobytes()
    # Ensure the official azimuth-major message reconstructs source data exactly.
    assert np.array_equal(np.frombuffer(out.intensities, np.uint8).reshape(msg.num_beams, msg.num_ranges).T, matrix)
    return out

def camera_info(image):
    assert (image.width, image.height) == (CAL['image_width'], CAL['image_height'])
    info = CameraInfo()
    info.header = copy.deepcopy(image.header)
    info.width, info.height = image.width, image.height
    info.distortion_model = CAL['distortion_model']
    info.K = CAL['camera_matrix']['data']
    info.D = CAL['distortion_coefficients']['data']
    info.R = CAL['rectification_matrix']['data']
    info.P = CAL['projection_matrix']['data']
    return info

def process(path):
    target = OUT / (path.stem + '_gui_35ms.bag')
    if target.exists():
        raise FileExistsError(target)
    cameras, pings = [], []
    with rosbag.Bag(str(path)) as bag:
        for topic,msg,t in bag.read_messages(topics=[CAM,PING]):
            (cameras if topic == CAM else pings).append((msg.header.stamp.to_nsec(),msg,t.to_nsec()))
    cameras.sort(key=lambda v:v[0]); pings.sort(key=lambda v:v[0])
    stamps = [v[0] for v in cameras]
    used = set(); pairs=[]
    for stamp,msg,t in pings:
        lo=bisect.bisect_left(stamps,stamp-SLOP_NS)
        hi=bisect.bisect_right(stamps,stamp+SLOP_NS)
        candidates=[i for i in range(lo,hi) if i not in used]
        if candidates:
            i=min(candidates,key=lambda i:(abs(stamps[i]-stamp),stamps[i]))
            used.add(i);pairs.append(((stamp,msg,t),cameras[i]))
    partial=target.with_suffix('.partial.bag')
    rows=[]
    with rosbag.Bag(str(partial),'w',compression=rosbag.Compression.LZ4) as bag:
        for i,((sn,ping,sbt),(cn,cam,cbt)) in enumerate(pairs):
            if i:
                assert sn > pairs[i-1][0][0]+2
            son=convert(ping);info=camera_info(cam)
            # Original GUI pairs by record order. Group triplets using record
            # times only; both acquisition header stamps remain untouched.
            for topic,msg,offset in [(GUI_SON,son,0),(GUI_INFO,info,1),(GUI_CAM,cam,2)]:
                bag.write(topic,msg,rospy.Time(sn//10**9,sn%10**9+offset))
            rows.append(dict(pair=i,sonar_stamp_ns=sn,camera_stamp_ns=cn,
                camera_minus_sonar_ms=(cn-sn)/1e6,source_sonar_bag_ns=sbt,
                source_camera_bag_ns=cbt,output_triplet_bag_ns=sn,
                sonar_seq=ping.header.seq,camera_seq=cam.header.seq))
    # Exercise the exact generator used by the GUI, including final frame.
    count=0
    for son,info,cam in isc.generate_sensor_pairs(str(partial),GUI_INFO,GUI_CAM,GUI_SON):
        row=rows[count]
        assert son.header.stamp.to_nsec()==row['sonar_stamp_ns']
        assert cam.header.stamp.to_nsec()==row['camera_stamp_ns']
        assert info.header.stamp.to_nsec()==cam.header.stamp.to_nsec()
        assert info.header.frame_id==cam.header.frame_id
        assert info.header.seq==cam.header.seq
        assert abs((cam.header.stamp-son.header.stamp).to_nsec())<=SLOP_NS
        assert np.allclose(info.K,CAL['camera_matrix']['data'])
        assert np.allclose(info.D,CAL['distortion_coefficients']['data'])
        assert len(son.intensities)==len(son.ranges)*len(son.azimuth_angles)
        count+=1
    assert count==len(rows) and count>0
    partial.rename(target)
    with target.with_suffix('.pairs.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    dt=np.abs([r['camera_minus_sonar_ms'] for r in rows])
    report=dict(source=path.name,output=target.name,camera_frames=len(cameras),
        sonar_frames=len(pings),matched_pairs=count,dropped_sonar=len(pings)-count,
        unused_camera=len(cameras)-len(used),mean_abs_dt_ms=float(dt.mean()),
        max_abs_dt_ms=float(dt.max()),p95_abs_dt_ms=float(np.percentile(dt,95)),
        output_bytes=target.stat().st_size,gui_generator_verified=True)
    print(json.dumps(report),flush=True)
    return report

reports=[process(p) for p in sorted(SOURCE.glob('*.bag'))]
summary=dict(slop_ms=35,matching='chronological sonar, nearest unused camera within inclusive threshold',
    timestamp_source='OculusPing.header.stamp and Image.header.stamp; originals preserved',
    bag_record_times='sonar header time; info +1 ns, image +2 ns, for legacy GUI triplet order',
    image_processing='raw original bytes, no undistortion',
    sonar_type='marine_acoustic_msgs/SonarImage',sonar_layout='official azimuth-major',
    bearing_conversion='original signed bearings * pi / 18000; positive starboard/NED convention',
    range_convention='bin centers (index + 0.5) * range_resolution, matching APL Oculus converter; no measured range offset correction',
    message_definition_source='marine_msgs commit fa22c73 parent, acoustic_msgs/msg/SonarImage.msg; package renamed marine_acoustic_msgs',
    calibration=CAL,topics=[GUI_SON,GUI_INFO,GUI_CAM],bags=reports)
(OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print('TOTAL PAIRS',sum(r['matched_pairs'] for r in reports),flush=True)
