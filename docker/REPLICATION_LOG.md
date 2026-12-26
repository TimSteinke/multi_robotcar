---
venue: IROS
year: 2025
repo: TimSteinke__multi_robotcar
url: https://github.com/TimSteinke/multi_robotcar
commit: 3a5cfe3
paper: Collaborative Dynamic 3D Scene Graphs for Open-Vocabulary Urban Scene Understanding
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/fetch_data.py, docker/demo/, docker/patches/
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded: official public Large Sample of the Oxford Radar RobotCar dataset, no account (about 10 GB of the 10.75 GB zip)"
demo: "plays the sample as two agents through the authors' launch file and compares every message stream with the dataset files"
run_command: "docker build -t multi_robotcar:demo . && docker run --rm -v <data>:/data:ro multi_robotcar:demo"
result: partial
result_detail: "Helper player only, not the CURB-OSG method. Real data, two agents, 0.1x speed: 99.7-100 % of all messages, all 8003 lidar clouds and 1343 sampled images equal to the files, 5 of 6 checks ok; demo prints FAIL because ins/pose is shifted by a constant 0.14 m (float32 origin). At real time on 2 CPUs only 14-33 % of the stereo frames arrive (3 runs)"
fixes: "message target built before the node (missing dependency in CMakeLists.txt); camera models taken from the pinned RobotCar SDK; own launch file, because the commented multi-agent example uses an argument that no longer exists; slowed /clock with a start delay"
image_size: 3.95 GB
build_minutes: 7
work_minutes: 132
date: "2026-12-24"
---

## Summary

This repository is a ROS 1 node that plays the cameras, 3D lidars and GPS/INS of the Oxford Radar RobotCar dataset for several
simulated cars at once. It is a **helper tool** of the paper, not its method. It builds, and on official real data it does what the
paper says of it: two agents in parallel, each in its own namespace and TF tree, with delayed start and clipping. The paper gives no
numbers about the player, so there is nothing to compare and the result cannot be `success`. Our own check ends with `FAIL`, because
one of its six parts (the INS pose) misses the limit we had set.

**The main code of the paper is another public repository: https://github.com/robot-learning-freiburg/CURB-OSG.** It was not run here.

## Repository

- **Paper:** T. Steinke, M. Büchner, N. Vödisch, A. Valada, "Collaborative Dynamic 3D Scene Graphs for Open-Vocabulary Urban Scene
  Understanding", IROS 2025, DOI 10.1109/IROS60139.2025.11245861, arXiv 2503.08474.
- **The match is certain.** Footnote 1 of the paper gives this URL ("Open-sourced multi-agent Oxford Radar RobotCar player"), the
  README names CURB-OSG, the owner is the first author, and CURB-OSG has this repository as a submodule at this same commit.
- **What the paper says of the player:** it can "play multiple different sequences in parallel", with "delayed playback of single
  sequences and clipping". The experiments use three full sequences of 2019-01-11, 2019-01-14 and 2019-01-15.

## Steps

1. **Data.** The full dataset needs a registration, which we did not make. The dataset's download page also offers four samples on
   Google Drive without an account. We used the largest one (126 s of 2019-01-10-14-36-48). The player averages the first 1000
   timestamps of each stream without checking the length (`radar_robotcar_player.cpp:947`), so the smaller samples would make it
   read outside the list.
2. **Download.** `docker/fetch_data.py` reads only the needed files from the zip by HTTP ranges and checks every CRC. It leaves out the
   radar, 2D lidars and raw Velodyne images, and the images and clouds after second 116: the demo plays 115 s, and this keeps the
   download under 10 GB. All timestamp lists and the GPS/INS tables are complete.
3. **Pass criterion**, written before the first build (it was amended twice in the setup, never in the limits; see steps 5 and 6):
   - C1: all 19 README topics of both agents arrive, with the agent's own frame prefix.
   - C2: at least 99 % of the entries of every stream arrive, without duplicates.
   - C3: all lidar clouds and every 10th mono and stereo/left image equal the dataset file, decoded separately in Python; the INS
     position is within 0.01 m of our own computation.
   - C4: stamps follow the dataset time within 1 ms; 95 % of the images and clouds arrive less than 50 ms after their stamp.
   - C5: the second agent starts 30 s further in the data and 10 s later.
   - C6: the 10 fixed joints and the moving `world` transform of each agent are on TF.
4. **Build.** The first build stopped at `fatal error: radar_robotcar_player/OxfordTime.h: No such file or directory`: the node does not
   declare that it needs the generated message. The README of CURB-OSG says that several builds may be needed; we build the message
   target first. No upstream file was changed.
5. **Run 1, 0.25x speed** (`run_slow1.log`): FAIL in C2, C3 (pose) and C4. With 2 CPUs on a loaded machine the player skipped frames (its
   design) and our recorder was seconds behind. Amendment: repeat at 0.1x with a two-thread recorder, same limits.
6. **Run 2, 0.1x** (`run_slow2.log`): the second agent was fine, but the first took its start time before the first `/clock` message, so
   all its streams jumped to the end. The player does not wait for a valid time. Amendment: our launch file gives start delays of 1 s
   and 11 s instead of 0 s and 10 s, because the delay does wait.
7. **Run 3, 0.1x** (`run_slow3.log`): the judged run, below.
8. **Two runs at real time** (`run_rt1.log`, `run_rt2.log`), reported and not judged.

Authors' code: the node, `radar_robotcar.launch`, the URDF. Ours: the outer launch file, `/clock`, the recorder and the checker.

## Result

Run 3, 0.1x speed (load average 5 to 6 on 8 threads):

```
[check] robotcar_0: topic      sent window      %  late50  late95 ms  content
[check] lidar/left             2302   2303  100.0     0.2     1.6     2302/2302 clouds equal
[check] mono/left              1954   1955   99.9     0.7     4.2     196/196 images equal mono_left
[check] stereo/left            1838   1840   99.9     0.8     2.9     184/184 images equal stereo/left
[check] ins/pose               7520   7538   99.8     0.2     3.8     position error max 0.1427 m, mean [-0.14, -0.0275, -0.0]
[check] robotcar_1 starts 10.00 s later and 30.02 s further in the data
[demo] C1: ok
[demo] C2: ok
[demo] C3: FAIL robotcar_0/ins/pose position error max 0.1427 m ...; robotcar_1/ins/pose position error max 0.1427 m ...
[demo] C4: ok
[demo] C5: ok
[demo] C6: ok
[demo] RESULT: FAIL
```

(Lines shortened; lateness is in dataset time.)

| Run | Speed | Load average, start / end | Lidar received | Mono images received | Stereo images received | Failed checks |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 0.25x | 11 / 25 | 95-96 % | 82-86 % | 57-74 % | C2, C3 pose, C4 |
| 2 | 0.1x | 1 / 5 | 99.9 % (agent 1 only) | 99.9 % (agent 1 only) | 99.9 % (agent 1 only) | C1, C3 pose, C5 (agent 0 lost) |
| **3** | 0.1x | 5 / 6 | 99.9-100 % | 99.9 % | 99.8-99.9 % | **C3 pose** |
| real time 1 | 1.0x | 22 / 22 | 76-82 % | 38-50 % | 14-18 % | C2, C3 pose, C4 |
| real time 2 | 1.0x | 6 / 4 | 96-98 % | 56-72 % | 19-30 % | C2, C3 pose, C4 |
| real time 3 (rerun by the reviewer) | 1.0x | 2 / 10 | 84-89 % | 49-64 % | 17-33 % | C2, C3 pose, C4 |

The low shares at real time come from a container limited to 2 CPUs for both players and the recorder. They say nothing about the
authors' machine; the README itself asks for very fast disk reads.

**Defects of the player that we saw:**

- **`ins/pose` is shifted by a constant (-0.140, -0.0275) m.** The world origin is stored in `float` (line 733), which rounds the
  northing 5735848.36 to 5735848.5. All agents with the same origin get the same shift, so it does not separate them.
- **`stereo/centre` and `stereo/right` are swapped.** `stereo/right` is read from the folder `centre` and `stereo/centre` from `right`
  (lines 282 and 287), while the frames stay as named: 0 of 320 sampled images match the folder of their name, 320 of 320 match the
  other one, for each topic in run 3. `stereo/left` and the mono cameras are right.
- **`gps/gps` is published one period early**, 0.2 s before its own stamp, because it is sent before the wait (line 691).
- **The player can crash when the data ends.** 3 of the 10 player processes ended with a segmentation fault, all in the slowed runs, some
  hundredths of a second after other streams had finished. Two backtraces show a stream still calling `ros::Publisher::publish`. At most
  the last few messages are lost. The cause was found later, see "Test of this branch".
- **Otherwise it never exits**: the pose thread loops until ROS stops (line 793). Our recorder ends the demo.
- **The documentation is behind the code.** The README's launch file `radar_robotcar_player.launch` does not exist (it is
  `radar_robotcar_standalone.launch`), and the commented multi-agent block, once enabled, stops with
  `unused args [agent_name]` (`launch_check.txt`).

The swap, the early GPS and the missing exit were found by reading the code before the first run, noted in the criterion as reported and
not judged, and then confirmed by the runs. The `float` origin was also seen in the code before the first run, but was not noted in the
criterion; the 0.01 m limit was kept, so C3 fails.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TimSteinke__multi_robotcar.git
cd TimSteinke__multi_robotcar
python3 docker/fetch_data.py <data>          # about 10 GB, resumable, needs python3-requests
docker build -t multi_robotcar:demo .
docker run --rm -v <data>:/data:ro multi_robotcar:demo                # 0.1x speed, about 22 minutes
docker run --rm -e RATE=1.0 -v <data>:/data:ro multi_robotcar:demo    # real time, about 3.5 minutes
```

In this first version the expected last line is `[demo] RESULT: FAIL`, with only C3 failing, for the pose shift explained above.
The demo of this branch has the same limits but another exit code, see "Test of this branch".

## Limitations / notes

- The method of the paper (collaborative SLAM and scene graphs) and its Table I are not in this repository and were not run.
- Both agents play the same sample with a 30 s offset; the paper uses three different sequences, which need a registration.
- The container needs a network, also for ROS inside it: with `--network none` roslaunch stops with "Unable to contact my own server".
- Two agents were tested, not three. No image was viewed in RViz; correctness was checked by comparing the data.
- Images other than the sampled 10 % were counted and timed, but not compared.
- The judged run is ten times slower than real time, so it does not show that the player keeps real-time speed.
- The sample's GPS/INS table starts 35.8 s before its images, so each agent first plays 35.8 s of GPS/INS only. Clipping is applied to
  each stream from its own start, so this gap stays.

## Test of this branch

Everything above describes the first replication. Before we made this branch we repeated the test on a second computer (container
with 3 CPUs, shared with other jobs, 2026-12-25), and looked for the cause of each deviation.

**Changes to the demo.** The limits are the same. The exit code now leaves out the position part of C3, which has a known cause
(`-e STRICT=1` asks for all criteria), the default speed is 0.2x instead of 0.1x, and `docker/patches` can be applied with a build
argument. The demo also prints how many players crashed at the end of the data; this is reported and not judged.

| Speed | Player | Runs | Lidar received | Mono images received | Stereo images received | Failed checks | Players crashed at the end |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0.2x | unchanged | 3 | 99.9-100 % | 99.9 % | 99.8-99.9 % | C3 pose (0.1427 m) | 3 of 6 |
| 0.5x | unchanged | 2 | 99.9-100 % | 99.9 % | 99.8-99.9 % | C3 pose (0.1427 m) | 1 of 4 |
| 1.0x | unchanged | 2 | 75-94 % | 47-71 % | 27-52 % | C2, C3 pose, C4 | 3 of 4 |
| 0.2x | all patches | 1 | 99.9-100 % | 99.9 % | 99.9 % | none | 0 of 2 |
| 0.5x | all patches | 1 | 99.9-100 % | 99.9 % | 99.9 % | none | 0 of 2 |
| 1.0x | all patches | 1 | 86-90 % | 57-69 % | 30-50 % | C2, C4 | 0 of 2 |

At 0.2x and 0.5x every stream had at least 99.3 % of its messages (the lowest is `gps/gps`, 600 of 604: the first ones are sent while
the subscribers connect). All received clouds (about 8000 in each of these runs) and all 1343 compared images were equal to the files. The low shares at real time
change with the load of the computer (load average 6 to 16 on 16 threads). Half speed is
also the default of CURB-OSG (`clock_multiplier` in `curb_osg.launch`).

**What we found about each point:**

- **Pose** (`pose_origin_double.patch`). With `double` in line 733 the difference is 0.0000 m, so the `float` is the whole cause. The
  ground truth in the error metrics of CURB-OSG and the initial poses of its agents come from the same transform of this player
  (`gt/base_link`), so a constant shift cancels there. Only two of its plot scripts (`plot-gps-ins.py`, `draw_gt_trajectory.py`)
  subtract the origin themselves, in double precision. We read these files, we did not run them.
- **Stereo** (`stereo_folders.patch`). The folder names of the dataset are right. We matched features in 42 frames (25221 points seen in
  all three images): the shift between `left` and `right` changes 2.00 times as much with the depth as the one between `left` and `centre`.
  This agrees with the camera models of the SDK (0.239983 m and 0.119997 m) and with the URDF of the player. The player from which this
  one is adapted (Rongxi-Zhang/radar-robotcar-dataset-ros, branch `ros1`, 1b48b8a) reads the right folders, so the swap is not
  inherited. In the files of CURB-OSG we found only `stereo/left` in use. With the patch, 320 of 320 sampled images of each of the two
  topics match the folder of their name.
- **GPS** (`gps_after_wait.patch`). `gps/gps` arrives 199.6 ms before its stamp (median, 0.2x). With the publish call after the wait it
  arrives 0.5 ms after it.
- **Crash at the end** (`keep_publishers.patch`). It is a race, and its cause is in roscpp (1.17.4, the latest Noetic release).
  `TopicManager::unadvertise()` looks for the topic in a vector, releases the lock, takes it again and erases the element with the old
  iterator. If two threads do this at the same time, the wrong topic can be erased. The next `publish()` on that topic then uses a null
  pointer; our backtraces end in `Publication::hasSubscribers()`, called with `this=0x0`. The player meets this case because each thread
  destroys its publishers when its stream ends.
  - Real data: 7 of 14 unchanged players crashed, at all three speeds, and 0 of 6 with the patches.
  - Small synthetic data where all streams end together: 5 of 68 unchanged players crashed (2 of 20 and 3 of 48), 0 of 48 with the
    patches. Ten more players of the first series were stopped by our time limit before their data ended, and are not counted. Twelve runs in a debugger had no crash; they are not in these numbers.
  - A small program with 8 threads and no code of the player crashed in 5 of 5 runs, and in 0 of 5 when it kept its publishers.
- **Build** (`message_dependency.patch`). 5 of 5 clean builds failed without `add_dependencies` (3 with `catkin_make`, 2 with
  `catkin build`), always at `OxfordTime.h`; 5 of 5 worked with it.
- **Launch files** (`launch_names.patch`). The launch file of the README does not exist. The commented block for several agents stops at
  `agent_name`; with only this name corrected, it stops again because the nodes of all agents have the same name (`ns` is missing).
  With the patch, roslaunch lists the nodes of three agents. We did not play three agents.

Not tested: any use of the stereo pairs, and the changes together with CURB-OSG.
