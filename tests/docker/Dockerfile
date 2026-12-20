# Test image of the K1 edition: the K1 Klipper image (built from the
# Dockerfile of the K1 series Klipper fork) plus numpy for the measurement
# code and vermin for the Python 3.8 compatibility check.
#
#   docker build -t k1-klipper tests/docker/klipper   (klipper/Dockerfile:
#                                                   fetches the K1 series Klipper)
#   docker build -t k1-pc -f tests/docker/Dockerfile tests/docker
#
# NUMPY: the newest numpy that has wheels for Python 3.8 (the K1's
# interpreter).  The printer itself compiles numpy from source (MIPS).
ARG K1_IMAGE=k1-klipper
FROM ${K1_IMAGE}
ARG NUMPY=numpy==1.24.4
ARG VERMIN=vermin
ARG PYFLAKES=pyflakes
RUN pip install --no-cache-dir "${NUMPY}" "${VERMIN}" "${PYFLAKES}"
# BusyBox: the shell and the tools of the printer, for the install.sh tests
# (tests/docker/k1_install.py)
RUN apt-get update && apt-get install -y --no-install-recommends busybox \
        && rm -rf /var/lib/apt/lists/*
