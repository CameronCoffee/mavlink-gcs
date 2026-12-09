# ArduPilot SITL (software-in-the-loop) underwater vehicle, headless.
# The real ArduSub autopilot code runs against ArduPilot's built-in physics model of a
# vectored-thruster ROV/AUV and speaks MAVLink over TCP, on the same ports as the copter.
FROM ubuntu:22.04

ARG ARDUPILOT_BRANCH=Sub-4.5
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        git ca-certificates build-essential g++ python3 python3-dev python3-pip \
        python3-setuptools pkg-config libtool \
    && rm -rf /var/lib/apt/lists/*

# empy 3.x is required by ArduPilot's MAVLink header generator (empy 4 breaks it)
RUN pip3 install --no-cache-dir "empy==3.3.4" pexpect future pymavlink

WORKDIR /ardupilot
RUN git clone --depth 1 --branch ${ARDUPILOT_BRANCH} --recurse-submodules --shallow-submodules \
        https://github.com/ArduPilot/ardupilot.git . \
    && ./waf configure --board sitl \
    && ./waf sub

EXPOSE 5760 5762 5763

# --model vectored : six-thruster vectored frame (BlueROV2 layout)
# --home           : lat,lon,alt(m),heading  (Port Phillip, off St Kilda; alt 0 = sea surface)
CMD ["/ardupilot/build/sitl/bin/ardusub", "--model", "vectored", "--speedup", "1", "-I0", \
     "--defaults", "/ardupilot/Tools/autotest/default_params/sub.parm", \
     "--home", "-37.8700,144.9500,0,0"]
