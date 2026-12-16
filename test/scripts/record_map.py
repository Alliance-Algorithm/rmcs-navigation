"""Verify record-map.sh orchestrates point_lio, mapless rmcs_localization, and clean_map_bundle."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"


class RecordMapTest(unittest.TestCase):
    def run_mapper(self, mode="normal"):
        with tempfile.TemporaryDirectory(prefix="rmcs-record-map-test-") as temporary:
            root = Path(temporary)
            scripts = root / "scripts"
            scripts.mkdir()
            shutil.copyfile(SCRIPTS / "record-map.sh", scripts / "record-map.sh")
            (scripts / "stop-navigation.sh").write_text(
                'printf "stopped\\n" >>"$RMCS_RECORD_STATE_DIR/stop-nav.log"\n'
            )

            state = root / "state"
            state.mkdir()
            bags = root / "bags"
            bag = bags / "livox-test-bag"
            bag.mkdir(parents=True)
            (bag / "metadata.yaml").write_text("rosbag2_bagfile_information:\n")

            setup = root / "env_setup.bash"
            setup.write_text(":\n")

            # Fake ROS package prefixes for point_lio and rmcs_localization.
            lio_prefix = root / "pkg_point_lio"
            (lio_prefix / "share/point_lio/config").mkdir(parents=True)
            (lio_prefix / "share/point_lio/config/mid360.yaml").write_text(
                "/**:\n  ros__parameters:\n    common:\n      init_pose:\n        translation: [0.12, -0.11, 0.14]\n"
            )
            (lio_prefix / "lib/point_lio").mkdir(parents=True)
            lio_exe = lio_prefix / "lib/point_lio/pointlio_mapping"
            lio_exe.write_text(
                """#!/usr/bin/python3
import json, os, pathlib, signal, sys, time
state = pathlib.Path(os.environ['RMCS_RECORD_STATE_DIR'])
(state / 'point_lio_args.json').write_text(json.dumps(sys.argv[1:]))
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
while True:
    time.sleep(0.05)
"""
            )
            lio_exe.chmod(0o755)

            loc_prefix = root / "pkg_rmcs_localization"
            (loc_prefix / "share/rmcs_localization/config").mkdir(parents=True)
            (loc_prefix / "share/rmcs_localization/config/localization.yaml").write_text("rmcs_localization: {}\n")
            (loc_prefix / "lib/rmcs_localization").mkdir(parents=True)
            loc_exe = loc_prefix / "lib/rmcs_localization/rmcs_localization"
            loc_exe.write_text(
                """#!/usr/bin/python3
import json, os, pathlib, signal, sys, time
state = pathlib.Path(os.environ['RMCS_RECORD_STATE_DIR'])
(state / 'loc_args.json').write_text(json.dumps(sys.argv[1:]))
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
while True:
    time.sleep(0.05)
"""
            )
            loc_exe.chmod(0o755)

            clean_exe = loc_prefix / "lib/rmcs_localization/clean_map_bundle"
            clean_exe.write_text(
                """#!/usr/bin/python3
import json, os, pathlib, sys
state = pathlib.Path(os.environ['RMCS_RECORD_STATE_DIR'])
(state / 'clean_args.json').write_text(json.dumps(sys.argv[1:]))
mode = os.environ.get('RMCS_TEST_MODE', 'normal')
if mode == 'clean_fail':
    print('simulated cleanup failure', file=sys.stderr)
    sys.exit(1)
in_dir = pathlib.Path(sys.argv[sys.argv.index('--in') + 1])
out_dir = pathlib.Path(sys.argv[sys.argv.index('--out') + 1])
assert (in_dir / 'keyframes.txt').is_file(), f'missing keyframes.txt in {in_dir}'
out_dir.mkdir(parents=True, exist_ok=True)
(out_dir / 'map.pcd').write_bytes(b'CLEANED_PCD_DATA')
print('Wrote cleaned bundle')
"""
            )
            clean_exe.chmod(0o755)

            binaries = root / "bin"
            binaries.mkdir()
            ros2 = binaries / "ros2"
            ros2.write_text(
                f"""#!/usr/bin/python3
import json, os, pathlib, re, sys
state = pathlib.Path(os.environ['RMCS_RECORD_STATE_DIR'])
mode = os.environ.get('RMCS_TEST_MODE', 'normal')
args = sys.argv[1:]
if args[:2] == ['pkg', 'prefix']:
    if args[2] == 'point_lio':
        print({str(lio_prefix)!r})
        sys.exit(0)
    if args[2] == 'rmcs_localization':
        print({str(loc_prefix)!r})
        sys.exit(0)
    sys.exit(1)
if args[:2] == ['bag', 'info']:
    print('Messages: 42')
    print('Topic information: Topic: /livox/lidar_test | Type: livox_ros_driver2/msg/CustomMsg | Count: 20 |')
    print('                   Topic: /livox/imu_test | Type: sensor_msgs/msg/Imu | Count: 22 |')
    sys.exit(0)
if args[:2] == ['bag', 'play']:
    (state / 'events.log').open('a').write('bag_play\\n')
    sys.exit(0)
if args[:2] == ['service', 'list']:
    if (state / 'point_lio_args.json').exists():
        lio_args = json.loads((state / 'point_lio_args.json').read_text())
        ns = next(a.split(':=', 1)[1] for a in lio_args if a.startswith('__ns:='))
        print(f'{{ns}}/save_pcd_map')
    if (state / 'loc_args.json').exists():
        loc_args = json.loads((state / 'loc_args.json').read_text())
        ns = next(a.split(':=', 1)[1] for a in loc_args if a.startswith('__ns:='))
        print(f'{{ns}}/rmcs_localization/relocalize')
        print(f'{{ns}}/rmcs_localization/save_map_bundle')
    sys.exit(0)
if args[:2] == ['service', 'call']:
    srv_name, srv_type, payload = args[2], args[3], args[4]
    (state / 'events.log').open('a').write(f'call:{{srv_type}}\\n')
    if srv_type == 'rmcs_localization/srv/Relocalize':
        print("rmcs_localization.srv.Relocalize_Response(accepted=True, message='red relocalization queued')")
        sys.exit(0)
    if srv_type == 'rmcs_localization/srv/SaveMapBundle':
        if mode == 'save_fail':
            print("rmcs_localization.srv.SaveMapBundle_Response(success=False, message='no keyframes collected yet')")
            sys.exit(0)
        m = re.search(r"directory:\\s*'([^']+)'", payload)
        assert m, payload
        bundle_dir = pathlib.Path(m.group(1))
        (bundle_dir / 'clouds').mkdir(parents=True, exist_ok=True)
        (bundle_dir / 'keyframes.txt').write_text('# backend_map 1\\n')
        (bundle_dir / 'clouds/000000.pcd').write_bytes(b'KF0')
        print("rmcs_localization.srv.SaveMapBundle_Response(success=True, message='saved 1 keyframes')")
        sys.exit(0)
sys.exit(1)
"""
            )
            ros2.chmod(0o755)

            # Speed up sleep calls in test.
            sleep = binaries / "sleep"
            sleep.write_text("#!/bin/sh\nexit 0\n")
            sleep.chmod(0o755)

            # Stub tmux so host tmux sessions are never touched.
            tmux = binaries / "tmux"
            tmux.write_text("#!/bin/sh\nexit 1\n")
            tmux.chmod(0o755)

            env = dict(
                os.environ,
                PATH=str(binaries) + os.pathsep + os.environ["PATH"],
                RMCS_RECORD_STATE_DIR=str(state),
                RMCS_RECORD_BAG=str(bag),
                RMCS_RECORD_ENV_FILE=str(setup),
                RMCS_TEST_MODE=mode,
            )
            result = subprocess.run(
                ["bash", str(scripts / "record-map.sh")],
                env=env,
                capture_output=True,
                text=True,
                timeout=20,
            )
            status = (state / "record-map.status").read_text().strip()
            log = (state / "record-map.log").read_text() if (state / "record-map.log").exists() else ""
            output_pcd = bags / "maps" / "livox-test-bag.pcd"
            return {
                "returncode": result.returncode,
                "status": status,
                "log": log,
                "output_pcd": output_pcd,
                "output_bytes": output_pcd.read_bytes() if output_pcd.exists() else None,
                "events": (state / "events.log").read_text().splitlines() if (state / "events.log").exists() else [],
                "loc_args": json.loads((state / "loc_args.json").read_text()) if (state / "loc_args.json").exists() else [],
                "clean_args": json.loads((state / "clean_args.json").read_text()) if (state / "clean_args.json").exists() else [],
            }

    def test_full_mapless_cleanup_pipeline(self):
        res = self.run_mapper(mode="normal")
        self.assertEqual(res["returncode"], 0, res["log"])
        self.assertTrue(res["status"].startswith("success "), res["status"])
        self.assertEqual(res["output_bytes"], b"CLEANED_PCD_DATA")
        # Must trigger relocalize BEFORE bag playback, and save_map_bundle AFTER playback.
        self.assertEqual(
            res["events"],
            [
                "call:rmcs_localization/srv/Relocalize",
                "bag_play",
                "call:rmcs_localization/srv/SaveMapBundle",
            ],
        )
        self.assertIn("use_prior_map:=false", res["loc_args"])
        self.assertIn("odometry.stream_timeout:=0.0", res["loc_args"])
        self.assertIn("frontend.pose_source:=odometry", res["loc_args"])
        self.assertIn('frontend.reset_service:=""', res["loc_args"])
        self.assertIn("loop_closure.keyframe.voxel:=0.05", res["loc_args"])
        self.assertIn("loop_closure.keyframe.distance:=0.5", res["loc_args"])
        self.assertIn("loop_closure.keyframe.angle:=15.0", res["loc_args"])
        self.assertIn("--free-observations", res["clean_args"])
        self.assertIn("--map-voxel", res["clean_args"])
        idx = res["clean_args"].index("--map-voxel")
        self.assertEqual(res["clean_args"][idx + 1], "0.05")
        oidx = res["clean_args"].index("--lidar-origin")
        self.assertEqual(res["clean_args"][oidx + 1 : oidx + 4], ["0.12", "-0.11", "0.14"])

    def test_save_bundle_failure_reports_failed(self):
        res = self.run_mapper(mode="save_fail")
        self.assertNotEqual(res["returncode"], 0)
        self.assertTrue(res["status"].startswith("failed: save_map_bundle"), res["status"])
        self.assertIsNone(res["output_bytes"])

    def test_cleanup_failure_reports_failed(self):
        res = self.run_mapper(mode="clean_fail")
        self.assertNotEqual(res["returncode"], 0)
        self.assertTrue(res["status"].startswith("failed: clean_map_bundle"), res["status"])
        self.assertIsNone(res["output_bytes"])


if __name__ == "__main__":
    unittest.main()
