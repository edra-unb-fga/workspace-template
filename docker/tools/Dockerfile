FROM python:3.14-slim-trixie@sha256:f184ac0582d6fbb935f7398493e0e2dc0a378afb0ee0ce9fe9cf42529e419f76 AS tools

ENV PYTHONPATH=/opt/edra-tools:/opt/edra-tools/bin PATH=/opt/edra-tools/bin:$PATH
COPY docker/tools/requirements.txt /opt/edra-tools/
RUN PIP_NO_CACHE_DIR=1 python -m pip install --only-binary=:all: --require-hashes -r /opt/edra-tools/requirements.txt && \
    python -m pip check

COPY docker/tools/binaries.json /opt/edra-tools/
COPY tools/install_ci_binaries.py /opt/edra-tools/bin/
RUN python /opt/edra-tools/bin/install_ci_binaries.py --manifest /opt/edra-tools/binaries.json \
        --dest /opt/edra-tools/bin --licenses-dir /opt/edra-tools/LICENSES/ && \
    ruff --version && clang-format --version | grep -q ' 21\.1\.8' && \
    shellcheck --version && actionlint -version

COPY tools/edra_lint /opt/edra-tools/edra_lint/
COPY tools/check.sh tools/yamlio.py tools/packages.py /opt/edra-tools/bin/
COPY LICENSE /opt/edra-tools/LICENSE
COPY pyproject.toml .clang-format .shellcheckrc /opt/edra-tools/config/
ARG EDRA_VERSION=dev
ARG EDRA_REVISION=0000000000000000000000000000000000000000
ARG EDRA_CONTRACT_ID=sha256:0000000000000000000000000000000000000000000000000000000000000000
LABEL org.edra.platform.release="${EDRA_VERSION}+${EDRA_REVISION}" \
      org.edra.platform.contract="${EDRA_CONTRACT_ID}" \
      org.edra.platform.service="tools" \
      org.opencontainers.image.version="${EDRA_VERSION}" \
      org.opencontainers.image.revision="${EDRA_REVISION}"
ENTRYPOINT ["bash", "/opt/edra-tools/bin/check.sh"]
