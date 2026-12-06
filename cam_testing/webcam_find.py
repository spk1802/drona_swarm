#!/usr/bin/env python3
"""Which /dev/videoN is the USB webcam?  Run inside the container after plugging it in and running
`bash scripts/attach_video.sh` on the host.

    ros2 run cam_testing webcam_find.py                 # list cameras, show the one that will be used, its modes
    ros2 run cam_testing webcam_find.py --device 046d:0823
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import webcam_common as wc  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--device', default='', help="default: `device` in webcam_params.yaml ('auto')")
    a = p.parse_args()
    selector = a.device or wc.load_params()['device']
    cams = wc.list_cameras()
    print('Cameras on this PC:\n' + wc.describe(cams))
    try:
        cam = wc.find_webcam(selector, cams)
    except RuntimeError as e:
        print(f'\n{e}')
        return 1
    print(f"\nWebcam to be used: {cam['node']}  ({cam['name']}, USB {cam['vid']}:{cam['pid']})")
    modes = wc.mjpg_modes(cam['node'])
    if modes:
        def area(k):
            w, h = k.split('x')
            return int(w) * int(h)
        listed = ', '.join(f'{k}@{modes[k]:.0f}' for k in sorted(modes, key=area, reverse=True))
        print(f'MJPG modes (width x height @ max fps): {listed}')
    else:
        print('No MJPG modes reported (or the node cannot be opened): check permissions / attach_video.sh.')
    controls = wc.list_controls(cam['node'])
    print('Controls offered: ' + (', '.join(sorted(controls)) if controls else 'none reported'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
