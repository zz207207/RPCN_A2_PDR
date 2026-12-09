# D2 start/end check with raw IMU and the synchronized front camera

Scripts: `scripts/10_video_extract_in_docker.py` (runs in the ROS container, bag read-only) and `scripts/11_video_check.py`.
Data: `/usb_cam_external/image_raw`, 705 frames, 1280x720, ~4.4 fps, first frame at 1.29 s, last at 163.55 s after the first IMU sample. Frame times use the camera header stamp on the IMU time base (**assumption**: same clock, latency unknown).
Figures: `Fig13_start_end_imu_video`, `Fig14_video_frames`. Tables: `start_end_window_stats.csv`, `frame_similarity_to_start_frame.csv`, `video_motion.csv`. Frames themselves (PNG) are not committed.

## A. Recorded facts
| Window | std of raw \|a\| (m/s^2) | mean raw \|omega\| (rad/s) | video mean \|frame diff\| (median) |
|---|---|---|---|
| start 0-4 s | 0.136 | 0.058 | 4.8 |
| start 4-6 s | 0.101 | 0.103 | 12.1 |
| walking 10-150 s | 0.536 | 0.238 | 12.0 |
| end 150-156 s | 0.654 | 0.169 | 14.3 |
| end 157-163 s | 0.060 | 0.032 | 3.5 |

- End: the step oscillation in \|a\| and \|omega\| stops at about 154.5 s; after about 158.5 s both signals are flat and the video frame difference stays low (last frame with diff >= 8: 158.41 s).
- In the frames at ~157.1 s a hand is in front of the lens (frame diff up to ~30 around 156.2-157.8 s); the background is the same as in the frames after 161 s.
- Start: IMU is quiet for 0-~1.7 s and ~2.4-3.4 s (mean \|omega\| < 0.07 rad/s; bumps at ~2.0 s and 3.5-4.2 s); video frame diff is low (3-6) from ~2.8 to 4.1 s; a face/hand is visible at the left edge of frames at 1.3 s and 3.0 s. From ~4.5 s IMU and video show walking-level activity.
- The frames at 161-163 s show the same corridor view as the frame at 5.0 s (same wall map, pillar, bin); mean abs difference of these frames to the 5.0 s frame is 28-29, versus 7.9 for the 1.3 s frame and 45-52 for frames during the route.
- The IMU quiet rule (07) flags 156.8-162.7 s; the video does not support rest in 156.8-158.5 s.

## B. Inferences (not verified)
- The device is at rest from ~159 s to the end (strong: IMU and video agree, two independent sources). Window used downstream: E = 159.04-163.66 s (IMU quiet AND video frame diff < 8, + 0.5 s margin; the threshold 8 is ~2/3 of the walking median, a hypothesis).
- The device is close to rest during 0-~3.5 s (moderate: IMU quiet but std 0.136 vs 0.060 at the end; a person is next to the lens). The initial velocity 0 is therefore plausible but not proven.
- The end view resembles the start view; this suggests an end pose near the start pose but is NOT enough to assume a closed route (the frame difference to the start frame, 28, is clearly larger than within the start period, 8, so the pose differs somewhat). No equal start/end height or heading is assumed.
- A person walking while carrying the device is inferred from step-frequency oscillations and scene change; who held it and how is unknown.
