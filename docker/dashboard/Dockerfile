FROM node:22-bookworm-slim AS assets
WORKDIR /src
COPY dashboard/package.json /src/package.json
COPY dashboard/static /src/static
RUN npm install && npx esbuild static/src/main.js --bundle --format=esm --outfile=/src/bundle.js

FROM python:3.12-slim
RUN pip install --no-cache-dir fastapi==0.115.6 "uvicorn[standard]==0.34.0"
WORKDIR /opt/dashboard
COPY dashboard /opt/dashboard
COPY --from=assets /src/bundle.js /opt/dashboard/static/bundle.js
EXPOSE 8080
ARG RC10_BUILD_SHA=unknown
LABEL org.opencontainers.image.revision=$RC10_BUILD_SHA
CMD ["uvicorn", "app:app", "--host", "0.0.0.0", "--port", "8080"]
