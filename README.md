# us3d

Freehand 3D ultrasound with a Franka Emika Panda robot and a TELEMED MicrUs Pro (L40S) probe.

Code accompanying the diploma thesis *Integration of medical ultrasound into a robotic system for synchronized data acquisition and three-dimensional reconstruction* (F. Hodak, FSB Zagreb, 2026).

The robot pose and the ultrasound images are paired on a single monotonic clock, the scans are placed in the robot base coordinate system and written as a 3D volume (.nrrd). Segmentation of the scans (lumen of vessels and lesions) is a separate step.

## Programs

| Folder | Program | Runs on | Purpose |
|---|---|---|---|
| `sender/` | `frame_sender` | Windows 11 VM | Reads the probe through the TELEMED SDK and sends every scan to the host over TCP |
| `receiver/` | `frame_receiver` | Ubuntu host | Shows the live image, records sessions, starts the logger, builds the volume |
| `logger/` | `franka_logger` | Ubuntu host | Writes the robot pose at 1 kHz (read-only, the arm can be guided by hand) |
| `visualizer/` | `live_view.py`, `offline_view.py` | Ubuntu host | 3D view in napari, reconstruction and export |
| `segmentation/` | `segment.py`, `tune.py` | Ubuntu host | 2D segmentation and a window for tuning its parameters |

Each folder has its own `setup.txt` (build, settings) and `config.ini`.

## Requirements

- Ubuntu with a PREEMPT_RT kernel and libfranka (robot control), Qt 5 (receiver)
- Python with napari, numpy, scipy (visualizer, segmentation)
- A Windows VM with Qt and the TELEMED SDK (sender)
- `usgfw2wrapper.dll` is **not** in this repository (it is TELEMED's file): copy it from the TELEMED SDK into `sender/`

## Quick start

1. `./build.sh` builds the receiver and the logger on the host.
2. Enter your robot's address as `robot_ip` in `logger/config.ini`.
3. Build `sender/` in the VM and start `frame_sender.exe <host_ip> 5555`.
4. Start `receiver/build/frame_receiver`, press Run, tick the boxes and press Record.

More in `README.txt`.

## License

MIT, see `LICENSE`.
