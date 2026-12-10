# Fisher Information Field (FIF, ICRA 2019 "Beyond Point Clouds") -- headless ROS Melodic image.
#
# Builds the catkin workspace (act_map core library + experiments + gtests, act_map_ros,
# act_map_exp planners and their third-party deps) on Ubuntu 18.04 / ROS Melodic, CPU only.
# UnrealEngine / UnrealCV rendering and the Isaac setup are NOT used (unrealcv_bridge is only
# compiled because act_map links against it).
#
# Build:   docker build --progress=plain -t osrr/uzh-rpg__rpg_information_field:demo .
#
# Demo (unit tests + paper's simulation experiments, prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm --cpus=3 -v <out>:/out osrr/uzh-rpg__rpg_information_field:demo
#   env:   N_QUERY (default 200), N_OPTIM_ORIENT (default 200) samples for exp_compare_diff_maps,
#          GP_LIST (default sim_gp_list.txt), SKIP_TESTS=1 to skip the gtests.
#
# Other entry points:
#          docker run --rm --cpus=3 osrr/uzh-rpg__rpg_information_field:demo /docker/run_tests.sh
#          docker run --rm -it --cpus=3 osrr/uzh-rpg__rpg_information_field:demo bash
#
# Not included: act_map_exp planning runs on the pre-built warehouse maps and anything that needs
# the UnrealEngine/Isaac warehouse (rendering, localization-accuracy evaluation).
FROM ros:melodic-perception-bionic

ENV DEBIAN_FRONTEND=noninteractive \
    OMP_NUM_THREADS=3 \
    ROS_MASTER_URI=http://localhost:11630

RUN apt-get update && apt-get install -y --no-install-recommends \
        python-catkin-tools python-vcstool git wget ca-certificates autoconf automake libtool \
        libgoogle-glog-dev libgflags-dev libatlas-base-dev libeigen3-dev libsuitesparse-dev \
        libyaml-cpp-dev libprotobuf-dev protobuf-compiler \
        ros-melodic-ompl ros-melodic-tf ros-melodic-tf-conversions ros-melodic-eigen-conversions \
        ros-melodic-cmake-modules ros-melodic-interactive-markers \
        python-numpy python-matplotlib python-yaml python-colorama python-scipy python-pip \
    && rm -rf /var/lib/apt/lists/*

# Ceres 2.0 from source (act_map_exp uses GradientProblemSolver::Options::update_state_every_iteration,
# which the Ubuntu 18.04 libceres-dev 1.13 does not have)
RUN wget -q http://ceres-solver.org/ceres-solver-2.0.0.tar.gz -O /tmp/ceres.tgz \
    && tar -xzf /tmp/ceres.tgz -C /tmp && mkdir /tmp/ceres-build && cd /tmp/ceres-build \
    && cmake /tmp/ceres-solver-2.0.0 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
         -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF -DBUILD_SHARED_LIBS=ON \
    && make -j3 install && cd / && rm -rf /tmp/ceres* && ldconfig

# third-party catkin packages (dependencies.yaml, over HTTPS, pinned)
WORKDIR /ws/src
COPY docker/dependencies.https.yaml /tmp/deps.yaml
RUN vcs import --shallow < /tmp/deps.yaml || vcs import < /tmp/deps.yaml; \
    touch minkindr/minkindr_python/CATKIN_IGNORE \
    && touch voxblox/voxblox_rviz_plugin/CATKIN_IGNORE \
    && sed -i '/voxblox_rviz_plugin/d' voxblox/voxblox_ros/package.xml \
    && rm -rf */.git

WORKDIR /ws
RUN catkin config --init --mkdirs --extend /opt/ros/melodic \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
# heavy third-party deps first (cached layer)
RUN catkin build -j3 --no-status --summarize catkin_simple eigen_catkin glog_catkin gflags_catkin \
        eigen_checks minkindr minkindr_conversions protobuf_catkin voxblox voxblox_ros \
    && rm -rf /ws/build/protobuf_catkin/protobuf_src* /ws/logs

# package sources only, so that editing docker/ does not invalidate the build layers
WORKDIR /ws/src/rpg_information_field
COPY act_map act_map/
COPY act_map_msgs act_map_msgs/
COPY act_map_ros act_map_ros/
COPY act_map_exp act_map_exp/
COPY unrealcv_bridge unrealcv_bridge/
COPY third_party third_party/
WORKDIR /ws
RUN catkin build -j3 --no-status --summarize act_map act_map_ros act_map_exp && rm -rf /ws/logs
# gtests. act_map/tests/test_information_potential.cpp includes <vi_utils/numdiff-jacobian-tester.h>,
# which is not in rpg_vi_utils; the identical header ships in act_map_exp -> expose it under that name.
RUN mkdir -p /usr/local/include/vi_utils \
    && cp src/rpg_information_field/act_map_exp/include/act_map_exp/numdiff-jacobian-tester.h \
          /usr/local/include/vi_utils/ \
    && catkin build -j3 --no-status --no-deps act_map act_map_exp --make-args tests \
    && rm -rf /ws/logs

# exp_compare_diff_maps.py uses yaml.FullLoader (PyYAML >= 5.1; bionic ships 3.12)
RUN pip install --no-cache-dir 'PyYAML==5.4.1'

COPY . /ws/src/rpg_information_field
RUN chmod +x /ws/src/rpg_information_field/docker/*.sh /ws/src/rpg_information_field/docker/*.py \
    && ln -s /ws/src/rpg_information_field/docker /docker

CMD ["/docker/run_demo.sh"]
