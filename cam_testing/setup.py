import os
from glob import glob

from setuptools import setup

PKG = 'cam_testing'
SHARE = os.path.join('share', PKG)
LIB = os.path.join('lib', PKG)

share_globs = ['*.launch.py', '*.yaml', '*.py', '*.sh',
               'arena_methods/*.py', 'diagnostics/*.py', 'diagnostics/*.md',
               'diagnostics/aruco/*', 'diagnostics/depth/*', 'diagnostics/sweep/*',
               'diagnostics/benchmarks/*']
executables = [
    'whycon_viewer.py', 'arena_localizer.py', 'arena_calibrate.sh',
    'arena_pnp_calibrate.py', 'arena_pnp_localizer.py', 'arena_flatness.py', 'realsense_recorder.py',
    'webcam_camera.py', 'webcam_find.py', 'webcam_checkerboard_calibrate.py',
    'diagnostics/arena_check.py', 'diagnostics/aruco/aruco_detect.py',
    'diagnostics/benchmarks/detect_quality.py', 'diagnostics/benchmarks/latency_probe.py',
    'diagnostics/depth/depth_accuracy.py', 'diagnostics/depth/set_depth_options.sh',
    'diagnostics/sweep/sweep.py', 'diagnostics/sweep/analyse.py']


def files_by_dir(patterns):
    out = {}
    for pat in patterns:
        for f in glob(pat):
            if os.path.isfile(f) and f not in ('setup.py',):
                out.setdefault(os.path.dirname(f), set()).add(f)
    return out


data_files = [('share/ament_index/resource_index/packages', ['resource/' + PKG]),
              (SHARE, ['package.xml'])]
for d, fs in sorted(files_by_dir(share_globs).items()):
    data_files.append((os.path.join(SHARE, d), sorted(fs)))
data_files.append((LIB, executables))

setup(
    name=PKG,
    version='0.1.0',
    packages=[],
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pluto-swarm-26',
    maintainer_email='353780892+pluto-swarm-26@users.noreply.github.com',
    description='Overhead RealSense bench tools (WhyCon, ArUco, arena calibration, depth, latency, sweep).',
    license='Apache-2.0',
)
