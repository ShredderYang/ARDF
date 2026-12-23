---
venue: IROS
year: 2025
repo: ShredderYang__ARDF
url: https://github.com/ShredderYang/ARDF
commit: 68e650d
paper: An Adaptive ROS2 Node Deployment Framework in Mobile Edge-Robot Systems
languages: Python
ros: ROS 2 Foxy
upstream_docker: none
replication_files: Dockerfile, docker/patches, docker/ardf_demo_tasks, docker/yaml, docker/udp_only.xml, docker/run_demo.py, docker/run_two_hosts.sh
base_image: ros:foxy-ros-base-focal
gpu_required: "no"
data: synthetic (six-node task chain; the application nodes and data/ files are not in the repository)
demo: runs the robot and edge masters, which profile a synthetic six-node chain, solve the 0-1 placement program, deploy the nodes and repeat the decision; the placement is compared with a brute-force optimum
run_command: docker build -t osrr/shredderyang__ardf:demo . && docker run --rm --init osrr/shredderyang__ardf:demo
result: partial
result_detail: "with a 12-line patch, one container: placement optimal, chain response 51.5 to 52.9 ms measured vs 51.1 to 52.3 ms predicted (186 ms predicted all on robot); without the patch the first run stops (data/ files are made by a profiling run that must be switched on; typo in a method name) and the profile and the placement program need three corrections; adaptation to a faster link, two containers: seen once, with a worse response (188 to 358 ms); the last 2 runs stopped waiting for a lost probe, possibly because of our network setup; paper numbers not available"
fixes: data_acquisition switch set to profile (a mode of the program, not an error); strat() typo; tau_result list instead of element; swapped transfer directions; local execution time stored as edge time; service client deadlock in the timer; negative predicted transfer times; duplicate nodes when several must move; stale placement; timer period of 0 s; Fast DDS shared memory off; synthetic application nodes written
image_size: 837 MB
build_minutes: 1
work_minutes: 79
date: "2026-12-22"
---

## Summary
ARDF moves the nodes of a ROS 2 application between a robot and an edge server to shorten the critical path of the
node graph. The repository holds the two master nodes and their messages, but not the managed application, the
profile files that the code reads, or any of the paper's experiments.

The published code needs small corrections to run. We applied a small patch inside the image and wrote a synthetic six-node chain that
follows the authors' reporting protocol. In one container, the patched framework then profiles, places and monitors
the chain correctly. The adaptive part, which is the paper's main claim, was not reproduced: see Result.

**Paper match: certain.** The README title equals the title of doi 10.1109/IROS60139.2025.11247728 (Xincheng Yang and
Biao Hu, IROS 2025; Crossref and OpenAlex), and the abstract names the framework ARDF and says its code is on GitHub.
The paper is closed access and we found no free copy. We read only the abstract, so **no number is compared with it**.

## Repository
- `src/controller`: `master_local.py` (robot), `master_edge.py` (edge), `ip.py` (constraints), `linear_regression.py`, `yaml/`.
- `src/controller_api`: messages and services.
- The YAML files name six nodes of a package that is not included. The README says a demo may come later.
- Upstream branches `version-1.0` and `version-1.1` (HEAD) have the same files; only `master_local.py` differs, slightly.

## Steps
1. **Criterion, written before the first run:** both masters start; the first placement equals the brute-force optimum
   of the README's model on the same profile; the chosen nodes really run on the edge; one adaptive round completes.
   Checks were only added later: every round has an objective (after run 1), the chain still delivers in the last 15 s
   (after run 2, which passed although the chain had stopped), no Python exception. For two containers: response after
   the link change below the one before, then tightened to at least 20 % lower.
2. **Stand-in application** (`docker/ardf_demo_tasks`): busy loops of 2, 40, 60, 30, 50 and 2 ms, four times faster on
   the edge. The abstract also mentions "numerically simulated ROS2 tasks", but these values are ours.
3. **Upstream code without changes** (only our YAML package name):
   - as cloned: `FileNotFoundError: ... 'data/idle_cpu.txt'`; with an empty `data/`: the same for `data/cpu_usage.txt`.
     This is expected: `data_acquisition=True` means "read a saved profile", and the profile comes from an earlier run
     with `False` (README, "Pre-data Collection"). The README does not name the switch or the `data/` folder;
   - with a hand-made profile in `data/`: the program answers "all on robot" (189 ms), then
     `AttributeError: 'Process' object has no attribute 'strat'`.
4. **Check of the placement program alone:** we fixed each of the 16 placements in the unmodified upstream program.
   With the hand-made profile, only "all on robot" is feasible (189 ms; the optimum is all on the edge, 63 ms), with
   PuLP 2.7.0 and 2.9.0. With a profile that ARDF measured itself, "all on the edge" is also feasible; see
   "Check of the pull-request branch".
5. **Patches** (`docker/patches/`, applied to the copy in the image). Upstream lines at 68e650d:

| Patch | Where | Problem | Change |
| --- | --- | --- | --- |
| 1 | `master_local.py:731` | `data_acquisition=True` reads a saved profile; `False` makes one | set to `False` |
| 1 | `master_local.py:887` | `.strat()` | `.start()` |
| 2 | `master_local.py:652` | whole list `tau_result` passed, so most placements are infeasible | `tau_result[i]` |
| 2 | `ip.py:51-52` | robot-to-edge and edge-to-robot times swapped; at 10 Mbit/s it chose 382 ms instead of 189 ms | swapped back |
| 2 | `master_local.py:351` | robot execution time stored as edge time | stored in `et_local` |
| 3 | `master_local.py:209` | client shares the timer's exclusive callback group: the first move in a round hangs | reentrant group, as for `LRdata_client` |
| 4 | `master_local.py:694-695` | fitted transfer time can be negative for our 20 kB messages, far below the probes of 3 to 15 MB; this makes offloading infeasible | at least 1e-6 s |
| 3 | `master_local.py:715` | with several nodes to move, those not moved are started again on the robot | only nodes now on the edge |
| 3 | `master_local.py:678` | placement used to label new samples is never refreshed (found by reading) | refreshed each round |
| 4 | `master_local.py:893` | `int(DAG_etime*0.75)` is 0 s for graphs under 1.33 s, such as our short chain; rounds run back to back, each sending 45 MB of probes | at least 10 s (our value) |

   Patch 1 (`1_start`) is needed to start, 2 (`2_placement`) for a right placement, 3 (`3_rounds`) to move nodes in later
   rounds. Patch 4 (`4_demo_only`) is for our small, short chain and is not a fault of the code: the README application
   sends camera images and is probably slower.
6. **Fast DDS shared memory:** in one container, nodes that ARDF had stopped and restarted were no longer received
   (run 1). With UDP only, the next run had a complete profile. This comes from our one-container setup.
7. **Two containers** with the link limited by `tc netem`, raised to 1 Gbit/s 90 s after the first placement.

## Result
One container, final patch (run4):
```
[demo] profile et_local ms [2.0, 40.0, 60.0, 30.0, 50.0, 2.0]
[demo] profile et_edge  ms [0, 10.0, 15.0, 7.5, 12.5, 0]
[demo] initial placement (0=robot, 1=edge) (1, 1, 1, 1), solver value 0.0510734553927783 s, model cost 51.1 ms; brute force (1, 1, 1, 1) 51.1 ms; all on robot 186.0 ms
[demo] 10 rounds, placements in order: [[1, 1, 1, 1]], rounds without objective: 0
[demo] measured response hosts=leeeel n=181 median=51.5 ms
[demo] RESULT: PASS
```
All runs:

| Run | Setup | Patch | Outcome |
| --- | --- | --- | --- |
| run1 | one container, shared memory | first 4 fixes | FAIL: incomplete profile, empty objective |
| run2 | one container, UDP | same | passed the first criterion, but the chain stopped (deadlock) |
| run3 | one container | + deadlock, positive times (first version, limit 0) | FAIL: 47 of 332 rounds without objective, caused by our limit of 0 |
| run4 | one container | final | PASS, 51.5 ms |
| two1 | 10 Mbit/s, 200 kB messages | as run3, limit 1e-6 | FAIL: wrong first placement, duplicate nodes |
| two2 | same | + swap, duplicates | PASS on the checks of that time; see below |
| two3 | same | final | FAIL: no adaptive round in 300 s |
| two4 | 50 Mbit/s, 1 MB messages | final | FAIL: same; the edge answered 4 of the 5 probes of the first round |

On the slow link the first placement was optimal in two2 to two4 (all on the robot; two2: 188.8 ms predicted, 188.2 ms
measured). In **two2** ARDF reacted to the faster link and moved the nodes one at a time, as the README describes. But it
then kept changing its mind, and the median response with all nodes on the edge was 358 ms, worse than the 188 ms on the
robot. The rounds ran back to back in that run, so its own probes probably filled the link (not confirmed).
In **two3 and two4** ARDF kept waiting for the answer to a probe of 3 to 15 MB. The message was probably lost in our setup
(small default UDP buffers, or the emulated link); not confirmed, and we do not count it as a fault of ARDF.

## Check of the pull-request branch
We built the image again on a second computer, from the branch of the pull request (3 CPUs, 2026-12-23), with the
corrections split into four patches. The code in the image is the same as with the single patch.

| Patches (`--build-arg PATCHES`) | Outcome of the default demo |
| --- | --- |
| none | stops: `data/cpu_usage.txt` not found (no saved profile yet) |
| 1 | runs; all nodes stay on the robot, 190 ms measured. The profile has 0 ms for every node on the robot (line 351). The demo prints PASS, because it compares with this same profile |
| 1, 2 | first placement optimal (all on the edge, 52.1 ms); the next round chooses all on the robot and does not end (FAIL) |
| 1, 2, 3, 4 | PASS: 52.3 ms predicted, 52.9 ms measured (n=179), 9 rounds, 344 s |

Separate checks of single functions:
- **Placement program, all 16 placements, measured profile:** without patch 2, only "all on robot" and "all on the edge" are
  feasible; "all on the edge" is possible only because the swapped times read two entries that are never measured
  (0 s). With patch 2 all 16 are feasible and equal to the README model.
- **Swapped times:** with 160 ms for each transfer (200 kB at 10 Mbit/s) and only the swap left in, the program chooses "all on the
  edge" and gives it 51 ms; the README model gives 371 ms, and 187 ms for "all on robot". With the swap corrected it chooses the robot.
- **Meaning of the values:** 1 is the edge everywhere (README; `master_local.py:203, 484`), and `lte` is robot to edge, as in
  the README figure and in `update_ct`. We found no convention under which the order in `ip.py` is right.
- **Moving a node inside a timer round:** without patch 3 the call at `master_local.py:476` was still waiting after 40 s, although the edge
  had started the node; with it the round returns.
- **Four nodes to move at once:** without patch 3, three of them run twice after one round; with it, each runs once.
- **Graphs with branches (not patched):** `master_local.py:651-652` use the position `i` in the critical path as a node number.
  In a four-node graph with path 0, 2, 3 the program gave a transfer no cost and chose a placement of 429 ms instead of 106 ms.
- Withdrawn after this check: that the program can only answer "all on robot", that the missing `data/` files are an
  error, and that the timer period and the negative times are faults for the authors' application.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ShredderYang__ARDF.git
cd ShredderYang__ARDF
docker build -t osrr/shredderyang__ardf:demo .
docker run --rm --init osrr/shredderyang__ardf:demo      # about 6 minutes
docker/run_two_hosts.sh                    # about 9 minutes, ended with FAIL for us (see Result)
ARDF_PAYLOAD=200000 docker/run_two_hosts.sh 10mbit 1gbit                                 # setup of two1 to two3
```
That branch has the same corrections in one file, `docker/ardf_fixes.patch`. CPU only. `run_two_hosts.sh` needs a kernel with `netem`; only the `tc` helper containers get `NET_ADMIN`.

## Limitations / notes
- Partial: synthetic application, no comparison with the paper, main claim (better response under changing bandwidth) not shown.
- The robotic-arm and 3D-detection experiments are not in the repository.
- The edge is "faster" only because our nodes work four times less there; both hosts share one computer and one clock.
- run4 used the build just before the last one. The demo was repeated on the final image in the review: PASS, 51.6 ms
  measured, 51.1 ms predicted, 5 min 45 s.
- Not patched, found by reading: `cpu_usage.txt` and `mem_usage.txt` are written from the last node only, so reusing saved
  profiles probably disables the CPU and memory limits; the reported DAG time uses edge times (0.050 s printed for a 0.187 s path).
- The CPU and memory limits never became active in our runs.
