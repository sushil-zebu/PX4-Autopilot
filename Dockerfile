# FROM ubuntu:22.04

# ENV DEBIAN_FRONTEND=noninteractive \
#     TZ=UTC \
#     LANG=en_US.UTF-8 \
#     LANGUAGE=en_US:en \
#     LC_ALL=en_US.UTF-8 \
#     HOME=/root

# RUN apt-get update && apt-get install -y --no-install-recommends \
#     git \
#     wget \
#     curl \
#     sudo \
#     lsb-release \
#     gnupg \
#     locales \
#     && locale-gen en_US.UTF-8 \
#     && rm -rf /var/lib/apt/lists/*

# WORKDIR /root/PX4-Autopilot

# # Copy your local directory (with custom msgs) as-is
# COPY . .

# # Run as root directly — no sudo, no user-switch headaches
# RUN bash ./Tools/setup/ubuntu.sh

# RUN make clean
# RUN make

# EXPOSE 14550/udp 14556/udp 14540/udp

# ENTRYPOINT ["bash"]