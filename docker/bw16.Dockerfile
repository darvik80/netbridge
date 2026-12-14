# Build environment for the BW16 (AmebaD) image set.
#
# The AmebaD SDK and the asdk toolchain are not baked in: build.py mounts the
# caller's checkout and toolchain at /ameba/sdk and /ameba/tc.
FROM debian:bookworm-slim

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        file \
        python-is-python3 \
    && rm -rf /var/lib/apt/lists/*
