# Everything Tools/scripts/ma_local_ci.sh needs, at the versions the GitHub CI uses, so the local CI
# can run on Windows (Git Bash with Docker Desktop) or a Mac without an Ubuntu clone.
# Tools/scripts/ma_docker_ci.sh builds and runs it; there's no need to build it by hand.
FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive

# Ubuntu 22.04 ships Python 3.10, the newest waf in the 4.3 tree runs on
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ccache g++ gawk git make wget curl ca-certificates bzip2 \
        python3 python3-dev python3-pip python3-numpy python3-psutil \
        libtool libxml2-dev libxslt1-dev \
    && rm -rf /var/lib/apt/lists/*

# the ARM toolchain ArduPilot 4.3 builds the boards with (Tools/environment_install), for --full
ARG ARM_ROOT=gcc-arm-none-eabi-10-2020-q4-major
RUN wget -q "https://firmware.ardupilot.org/Tools/STM32-tools/${ARM_ROOT}-x86_64-linux.tar.bz2" \
    && tar xjf "${ARM_ROOT}-x86_64-linux.tar.bz2" -C /opt \
    && rm "${ARM_ROOT}-x86_64-linux.tar.bz2"
ENV PATH=/opt/${ARM_ROOT}/bin:$PATH

# same pins as .github/workflows/ma_ci.yml and test_sitl_copter.yml
RUN python3 -m pip install --no-cache-dir \
        empy==3.3.4 future lxml pexpect dronecan flake8==7.1.1 \
        pymavlink==2.4.49 MAVProxy==1.8.74

# actionlint, so changed workflow files get checked as they are on GitHub
ARG ACTIONLINT_VERSION=1.7.7
RUN curl -sSL "https://github.com/rhysd/actionlint/releases/download/v${ACTIONLINT_VERSION}/actionlint_${ACTIONLINT_VERSION}_linux_amd64.tar.gz" \
        | tar xz -C /usr/local/bin actionlint

# the repo is mounted from the host and owned by another user; the build cache lives in a volume
RUN git config --system --add safe.directory '*' \
    && git config --system protocol.file.allow always
ENV CCACHE_DIR=/ccache
WORKDIR /work
