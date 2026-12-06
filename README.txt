us3d - freehand 3D ultrasound with a Franka arm (Telemed MicrUs Pro)
=====================================================================

Programs that work on the same machine (the Ubuntu host) and talk only through files:

  frame_receiver   receiver/     shows the live image (and, ticked, the segmented image), records sessions, starts the
                                 robot logger, builds volume.nrrd after a recording
  franka_logger    logger/       writes the robot pose at 1 kHz (started by frame_receiver)
  live_view.py     visualizer/   3D view in napari that grows while you scan (or replays a session)

and one program in the Windows VM:

  frame_sender     sender/       reads the probe through the Telemed DLL and sends the scans to the host

Everything uses ONE clock: the Ubuntu CLOCK_MONOTONIC (std::chrono::steady_clock).

Folders
  receiver/  logger/  sender/  visualizer/  segmentation/   one program each, each with its own setup.txt and config.ini
  (segmentation/: 2D lumen segmentation of the scans, segment.py, and a window for tuning its parameters, tune.py;
   segment.py is also used by frame_receiver (live preview) and offline_view.py (mask volume), one config.ini for all)
  data/sessions/  everything the programs record: one folder per recording
  build.sh        builds receiver and logger on the host

First time
  1. ./build.sh                      (receiver + logger; see receiver/setup.txt and logger/setup.txt)
  2. set the robot IP in logger/config.ini
  3. install napari once            (see visualizer/setup.txt) and set 'python' in receiver/config.ini
  4. copy sender/ to the Windows VM and build it there (sender/setup.txt)

A scan, step by step
  1. VM:    frame_sender.exe <host_ip> 5555
  2. host:  receiver/build/frame_receiver
  3. host:  press Run; tick 'Robot pose' and 'Ultrasound frames'; press Record  (this also starts franka_logger)
            (one box only records only the poses, or only the images)
            Before Record you can tick 'Segmentation' (the segmented image appears next to the live one) and
            'Build .nrrd' (needs both boxes); while recording they are greyed out.
  4. host:  press '3D view'  (or: python live_view.py)   -> the volume grows while you move the probe
  5. host:  press Record again to stop.  The session is in data/sessions/<time>/
            With 'Build .nrrd' the receiver now builds reconstruction/volume.nrrd (+ volume_mask.nrrd with
            'Segmentation'); Record is blocked until it is done (a few seconds to about a minute).
  6. later: python visualizer/offline_view.py [session]   -> reconstruct again / view / --export

A session folder (data/sessions/<UTC time>[_label]/)
  frames.bin        pixels of all scans            (only if 'Ultrasound frames' was ticked)
  scans.csv         one row per scan (timing + position of the scan in frames.bin)   (same)
  pose_<time>.csv   robot poses                    (only if 'Robot pose' was ticked)
  session.txt       description of the files
  session_info.ini  values for the later programs (crosshair / TCP depth in the image)
  reconstruction/   written by offline_view.py (volume.nrrd, and volume_mask.nrrd = lumen, 1/0, with --segment)
  nrrd_build.log    output of the 'Build .nrrd' run (only if it was ticked)

The total delay of the image (90.1 ms) is set in visualizer/config.ini (total_delay_ms).
