# PTO (path tree optimization) planner in the OMPL fork from
# "Camera-Based Belief Space Planning in Discrete Partially-Observable Domains"
# (Freund, Phiquepal, Orthey, Toussaint, IROS 2024), with the authors' PyBullet
# front end (github.com/janisfreund/thesis-pybullet) for the benchmark scenarios.
#
# Build (C++ library, thesis demos and the Python bindings of the modified OMPL
# modules util/base/geometric; about 15 min with 3 jobs on our machine):
#   docker build --progress=plain -t osrr/janisfreund__path-tree-optimization:demo .
#
# Run the headless benchmark demo (door environment, default vs camera-based
# state sampler, prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm osrr/janisfreund__path-tree-optimization:demo
#
# Options (environment variables, see docker/run_demo.py):
#   PTO_ENV=door|toy|sar|obs|parking   scenario (default door)
#   PTO_SEEDS=12                        runs per sampler (paper: 12)
#   PTO_ITERS=1000 PTO_STEP=50          PTO iterations and checkpoint step
#   PTO_OUT=/out                        where CSV results are written
#                                       (default: a fresh temporary directory)
#
# Other entry point (pure C++ toy benchmark from demos/Thesis):
#   docker run --rm osrr/janisfreund__path-tree-optimization:demo thesis_RigidBodyPlanning
#
# The paper used Ubuntu 20.04, OMPL 1.5 and PyBullet 3.2.5; those are pinned here.
FROM ubuntu:20.04

ARG MAKE_JOBS=3
ARG PYBULLET_FRONTEND_COMMIT=8e4f64ad69fe19eda1fb9dda3cb5163b96ebbf80

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake pkg-config git ca-certificates \
        libboost-serialization-dev libboost-filesystem-dev libboost-system-dev \
        libboost-program-options-dev libboost-test-dev \
        libboost-python-dev libboost-numpy-dev \
        libeigen3-dev libassimp-dev libccd-dev libfcl-dev libflann-dev \
        castxml python3-dev python3-pip python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Binding generator (versions of the OMPL 1.5 era) and the run-time packages
# listed in the README (pybullet numpy opencv-python scipy matplotlib progressbar).
RUN pip3 install pygccxml==2.2.1 pyplusplus==1.8.5 \
    && pip3 install pybullet==3.2.5 "numpy<1.24" opencv-python-headless==4.7.0.72 \
        scipy==1.10.1 matplotlib==3.7.1 progressbar2==4.2.0

# Authors' PyBullet front end (environments, robots, camera-based state sampler).
RUN git clone https://github.com/janisfreund/thesis-pybullet.git /opt/thesis-pybullet \
    && git -C /opt/thesis-pybullet checkout ${PYBULLET_FRONTEND_COMMIT} \
    && rm -rf /opt/thesis-pybullet/.git

# Py++ fix: shorten over-long value-traits file names (Partial's Boost.Graph types).
COPY docker/patch_pyplusplus.py /opt/pto/docker/patch_pyplusplus.py
RUN python3 /opt/pto/docker/patch_pyplusplus.py

WORKDIR /opt/pto
COPY CMakeLists.txt .registered ./
COPY CMakeModules CMakeModules
COPY ompl ompl
COPY src src
COPY demos demos
COPY benchmark benchmark
COPY py-bindings py-bindings
COPY gui gui
COPY doc doc
COPY resources resources
COPY webapp webapp

# 1) configure, 2) generate the Py++ code for the modules pb_ompl.py imports,
# 3) compile libompl, the thesis demos and those Python modules.
RUN mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DOMPL_REGISTRATION=OFF \
         -DOMPL_BUILD_TESTS=OFF -DPYTHON_EXEC=/usr/bin/python3 \
    && make update_geometric_bindings \
    && for m in util base geometric; do \
         grep -q "Traceback" pyplusplus_$m.log && { tail -30 pyplusplus_$m.log; exit 1; }; \
         ls bindings/$m | head -3; done \
    && cmake . \
    && make -j${MAKE_JOBS} ompl \
    && make -j${MAKE_JOBS} py_ompl_util py_ompl_base py_ompl_geometric \
    && make -j${MAKE_JOBS} thesis_RigidBodyPlanning thesis_Benchmark \
    && cp -a lib/libompl.so* /usr/local/lib/ && ldconfig \
    && cp bin/thesis_* /usr/local/bin/ \
    && rm -rf bindings ompl/src/ompl/CMakeFiles

ENV PYTHONPATH=/opt/pto/ompl/py-bindings \
    MPLBACKEND=Agg

# python3-numpy 1.17 from apt satisfied "numpy<1.24" above; SciPy 1.10 needs >= 1.19.5.
RUN pip3 install numpy==1.23.5

COPY docker /opt/pto/docker

RUN useradd -m -u 1000 pto
USER pto
WORKDIR /home/pto
CMD ["python3", "/opt/pto/docker/run_demo.py"]
