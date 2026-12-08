FROM ubuntu:24.04
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# Python 3.11 is the interpreter Apple AMP declares. The ROS container stays on 3.12.
# Noble's own archive has no python3.11. AMP declares >=3.11,<3.12, so the
# interpreter comes from the deadsnakes PPA rather than running AMP on 3.12.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        ca-certificates curl gnupg git bubblewrap software-properties-common \
    && add-apt-repository -y ppa:deadsnakes/ppa \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        python3.11 python3.11-venv \
    && rm -rf /var/lib/apt/lists/*
ARG AMP_SHA=d887c5f2accb258a633cd6d3db308adc677a7a27
RUN mkdir -p /opt/ml-amp \
    && git -C /opt/ml-amp init \
    && git -C /opt/ml-amp remote add origin https://github.com/apple-aiml-research/ml-amp.git \
    && git -C /opt/ml-amp sparse-checkout set --cone src pyproject.toml LICENSE README.md \
    && git -C /opt/ml-amp fetch --depth 1 origin "${AMP_SHA}" \
    && git -C /opt/ml-amp checkout FETCH_HEAD
RUN python3.11 -m venv /opt/amp-venv \
    && /opt/amp-venv/bin/pip install --no-cache-dir numpy scipy pillow pyyaml opencv-python-headless hatchling \
    && /opt/amp-venv/bin/pip install --no-cache-dir -e /opt/ml-amp
ENV PATH="/opt/amp-venv/bin:${PATH}" \
    PYTHONUNBUFFERED=1 \
    AMP_SHA=d887c5f2accb258a633cd6d3db308adc677a7a27
WORKDIR /opt/rc10
COPY agent/rc10_amp /opt/rc10/rc10_amp
ENV PYTHONPATH=/opt/rc10
RUN python -m rc10_amp.sdk_patch /opt/ml-amp
ARG RC10_BUILD_SHA=unknown
LABEL org.opencontainers.image.revision=$RC10_BUILD_SHA
ENTRYPOINT ["python", "-m", "rc10_amp"]
