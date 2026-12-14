# Copyright (c) 2021-2023 The Regents of the University of California
# All Rights Reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
FROM ghcr.io/gem5/ubuntu-26.04_all-dependencies:latest

LABEL org.opencontainers.image.source=https://github.com/gem5/gem5
LABEL org.opencontainers.image.licenses=BSD-3-Clause

ARG SST_VERSION=16.1.0
ENV SST_CORE_HOME=/sst
ENV PATH="${SST_CORE_HOME}/bin:${PATH}"
ENV PKG_CONFIG_PATH="${SST_CORE_HOME}/lib/pkgconfig"

WORKDIR ${SST_CORE_HOME}

# GNU tar can fail with ENOSYS under amd64 emulation on Apple Silicon.
# Use Python's tarfile module to extract both releases.

# Download and build SST-Core without MPI support
RUN wget https://github.com/sstsimulator/sst-core/releases/download/v${SST_VERSION}_Final/sstcore-${SST_VERSION}.tar.gz && \
    python3 -m tarfile -e sstcore-${SST_VERSION}.tar.gz && \
    cd sstcore-${SST_VERSION} && \
    ./configure --prefix=$SST_CORE_HOME --with-python=/usr/bin/python3-config \
                --disable-mpi && \
    make all -j $(nproc) && \
    make install && \
    cd $SST_CORE_HOME && \
    rm -rf sstcore-${SST_VERSION}.tar.gz sstcore-${SST_VERSION}

# Download and build SST-Elements
RUN wget https://github.com/sstsimulator/sst-elements/releases/download/v${SST_VERSION}_Final/sstelements-${SST_VERSION}.tar.gz && \
    python3 -m tarfile -e sstelements-${SST_VERSION}.tar.gz && \
    cd sst-elements-library-${SST_VERSION} && \
    ./configure --prefix=$SST_CORE_HOME --with-python=/usr/bin/python3-config \
                --with-sst-core=$SST_CORE_HOME && \
    make all -j $(nproc) && \
    make install && \
    cd $SST_CORE_HOME && \
    rm -rf sstelements-${SST_VERSION}.tar.gz sst-elements-library-${SST_VERSION}
