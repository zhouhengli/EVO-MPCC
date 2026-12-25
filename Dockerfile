# VPMPCC / EVO-MPCC (Li et al., "A Data-Driven Aggressive Autonomous Racing Framework Utilizing Local
# Trajectory Planning with Velocity Prediction", ICRA 2025): ROS Noetic, CPU only, headless.
#
# Follows the "Reconfigure from scratch using Docker" section of the README (ros:noetic-robot-focal plus
# setup_env.sh, without the X11, RViz and editor packages) and uses the CasADi 3.5.5 bundled in toolkit/.
#
# Build:  docker build -t vpmpcc:demo .
#
# Demo:   the repository's F1TENTH simulator (Pacejka single-track model, track wheV1) driven by the
#         repository's planner with params/mpc/BO_params_icra.json, the parameters of the ICRA 2025 paper:
#         one lap from standstill, then 25 flying laps (about 8 minutes, real time as in the README).
#         Prints the lap times beside the paper's and ends with "[demo] RESULT: PASS|FAIL".
#
#   docker run --rm --cpus=2 vpmpcc:demo
#
# Options (-e NAME=value):
#   LAPS=25         flying laps
#   RTF=            empty: wall clock, as upstream; a number: simulated clock at that real-time factor
#   MODE=vpmpcc     vpmpcc (BO_params_icra.json) | no_vp (the same with the velocity term off, q_v = 0) |
#                   mpcc (the paper's MPCC parameters on the track centreline; an approximation, see
#                   docker/demo/make_variant.py)
#   DEMO_OUT=<dir>  where to write laps, trajectory and solver times (default: a temporary directory)

FROM ros:noetic-robot-focal

ENV DEBIAN_FRONTEND=noninteractive

# Take the ROS packages from packages.ros.org instead of the snapshot server set in the base image.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python-is-python3 libgfortran5 ros-noetic-map-server ros-noetic-interactive-markers \
        ros-noetic-tf2-geometry-msgs ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --retries 10 --timeout 60 numpy==1.24.4 scipy==1.10.1 matplotlib==3.7.5

# The upstream launch files and maps use /home/ddrx/f1tenth_ws. The workspace is compiled here, so the
# tracked build/ and devel/ folders are not copied.
RUN useradd -m -u 1000 ddrx
COPY toolkit /home/ddrx/f1tenth_ws/toolkit
COPY params /home/ddrx/f1tenth_ws/params
COPY src /home/ddrx/f1tenth_ws/src
COPY docker/demo /home/ddrx/f1tenth_ws/src/vpmpcc_demo
RUN . /opt/ros/noetic/setup.sh && cd /home/ddrx/f1tenth_ws && chmod +x src/vpmpcc_demo/*.py && catkin_make -DCMAKE_BUILD_TYPE=Release -j2
COPY docker/run_demo.sh /home/ddrx/f1tenth_ws/docker/run_demo.sh

ENV PYTHONUNBUFFERED=1 ROSCONSOLE_STDOUT_LINE_BUFFERED=1 MPLBACKEND=Agg OMP_NUM_THREADS=1
USER ddrx
CMD ["/home/ddrx/f1tenth_ws/docker/run_demo.sh"]
