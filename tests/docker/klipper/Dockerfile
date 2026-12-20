# Build/test image for Creality's K1 series Klipper fork, self-contained:
# the image fetches the K1 series Klipper itself.
#
#   docker build -t k1-klipper tests/docker/klipper
#   docker run --rm -v "$PWD:/src" k1-klipper build          # K1 firmwares -> ./out/firmware
#   docker run --rm -v "$PWD:/src" k1-klipper test           # klippy plugin tests
#   docker run --rm -it -v "$PWD:/src" k1-klipper shell      # interactive shell
#
# The first build needs the network (Debian, PyPI, GitHub) and takes a few
# minutes; the image is 2.3 GB.  Creality's K1 series Klipper is cloned into
# the image at /src, at the commit K1_KLIPPER names, so the image also works
# on its own (docker run --rm k1-klipper build).  Mount a working tree at
# /src to build and test local changes instead.
# Run "docker run --rm k1-klipper help" for all commands.
# See README.md next to this file.  This repository's tests use the image
# through tests/k1.sh.

# Python 3.8 is what the K1's own klippy-env runs on, and it is the newest
# interpreter for which every pin in scripts/klippy-requirements.txt still has
# a prebuilt wheel (greenlet==1.1.2 does not compile on Python >= 3.11).
# 3.9 and 3.10 work too: docker build --build-arg PYTHON_VERSION=3.9 ...
ARG PYTHON_VERSION=3.8
FROM python:${PYTHON_VERSION}-slim-bookworm

# Toolchains:
#   arm-none-eabi   STM32 nozzle MCU, GD32 main/bed MCU and most test/configs
#   avr             AVR boards in test/configs: their dictionaries are what
#                   most test/klippy runs against (at present those boards
#                   do not build in this fork, see docker/test-plugins.sh)
#   gcc / g++ (x86) tool/host_crc16.c, klippy/chelper/c_helper.so, the host
#                   simulator and linux mcu targets, rp2040 elf2uf2 helper
#   srecord         srec_cat, used by the stm32/gd32 rules to build klipper.hex
#   libffi-dev      only needed to build cffi from source (PYTHON_VERSION >= 3.10)
#   git             fetches the K1 series Klipper
RUN DEBIAN_FRONTEND=noninteractive apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        gcc-arm-none-eabi \
        binutils-arm-none-eabi \
        libnewlib-arm-none-eabi \
        gcc-avr \
        avr-libc \
        srecord \
        libffi-dev \
        git \
    && rm -rf /var/lib/apt/lists/*

# Creality's K1 series Klipper.  K1_KLIPPER names the commit (a tag or a
# branch goes too): the default is the commit the tests of this repository
# ran against.  Left out of the copy: .git, and the MIPS build of klippy's C
# helper that is committed in the repository (klippy builds the helper again
# for the machine at hand when it is missing).
ARG K1_REPOSITORY=https://github.com/CrealityOfficial/K1_Series_Klipper.git
ARG K1_KLIPPER=e09f36e6ada60e5467b0bef731a96263b5d8095b
RUN git clone "$K1_REPOSITORY" /src \
    && git -C /src checkout --detach "$K1_KLIPPER" \
    && rm -rf /src/.git /src/klippy/chelper/c_helper.so /src/klippy/.version

# Klippy virtualenv, laid out like the "klippy-env" on the printer.
# Pillow is not listed in scripts/klippy-requirements.txt but this fork's
# klippy/extras/metadata.py imports PIL.
ENV KLIPPY_VENV=/opt/klippy-env
RUN python -m venv "$KLIPPY_VENV" \
    && "$KLIPPY_VENV/bin/pip" install --no-cache-dir --upgrade pip wheel \
    && "$KLIPPY_VENV/bin/pip" install --no-cache-dir \
        -r /src/scripts/klippy-requirements.txt Pillow
ENV PATH="$KLIPPY_VENV/bin:$PATH"

# Directory layout of the printer. Several plugins of this fork read and write
# state files below these hardcoded paths (temperature_info.json, z_pos.json,
# pres_data/ ...), so klippy finds them here as it would on a K1.
RUN mkdir -p /usr/data/creality/userdata/config /usr/data/printer_data/config \
        /usr/data/printer_data/gcodes /usr/share/klipper/pres_data \
    && chmod -R a+rwx /usr/data /usr/share/klipper

WORKDIR /src
COPY docker/entrypoint.sh docker/common.sh docker/build-fw.sh docker/test-plugins.sh /usr/local/bin/

ENTRYPOINT ["entrypoint.sh"]
CMD ["help"]
