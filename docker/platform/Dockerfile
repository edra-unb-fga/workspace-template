FROM scratch AS platform
COPY platform/ /platform
ARG EDRA_VERSION=dev
ARG EDRA_REVISION=0000000000000000000000000000000000000000
ARG EDRA_CONTRACT_ID=sha256:0000000000000000000000000000000000000000000000000000000000000000
LABEL org.edra.platform.release="${EDRA_VERSION}+${EDRA_REVISION}" \
      org.edra.platform.contract="${EDRA_CONTRACT_ID}" \
      org.edra.platform.service="platform" \
      org.opencontainers.image.version="${EDRA_VERSION}" \
      org.opencontainers.image.revision="${EDRA_REVISION}"
