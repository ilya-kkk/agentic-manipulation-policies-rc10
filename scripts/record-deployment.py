"""Publish inspectable identity for the running Compose project; never start services.

The agent gets a read-only bind of the output directory, not the Docker socket.
Only fixed metadata fields are requested; do not dump docker inspect or Config.Env.
"""
import hashlib
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SERVICES = ("rc10", "amp-agent", "amp-bridge", "amp-dashboard")


def output(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True, timeout=15).strip()


def collect(project):
    services = {}
    for service in SERVICES:
        container = output("docker", "compose", "-p", project, "ps", "-q", service)
        if not re.fullmatch(r"[a-f0-9]{12,64}", container):
            raise RuntimeError(f"expected exactly one running {service}")
        destination = "/opt/rc10/rc10_amp" if service == "amp-agent" else "/ws"
        mount = output("docker", "inspect", "-f",
                       '{{range .Mounts}}{{if eq .Destination "' + destination
                       + '"}}{{.Source}}{{end}}{{end}}', container)
        expected = ROOT / "agent/rc10_amp" if service == "amp-agent" else ROOT
        if Path(mount).resolve() != expected or not mount:
            raise RuntimeError(f"{service} is not using this checkout")
        cid, image = output("docker", "inspect", "-f", "{{.Id}} {{.Image}}", container).split()
        revision = output("docker", "image", "inspect", "-f",
                          '{{with .Config.Labels}}{{index . "org.opencontainers.image.revision"}}{{end}}', image)
        services[service] = {"container_id": cid, "image_id": image,
                             "baked_sha": revision if re.fullmatch("[0-9a-f]{40}", revision) else None}
        if service in ("amp-agent", "amp-bridge"):
            services[service]["mount_namespace"] = output(
                "docker", "exec", cid, "readlink", "/proc/self/ns/mnt")
        if service == "amp-agent":
            # Bind the isolation acceptance to the inspected configuration even
            # when a service is recreated from the same immutable image.
            settings = output("docker", "inspect", "-f",
                              "{{json .HostConfig.CapAdd}} {{json .HostConfig.CapDrop}} "
                              "{{json .HostConfig.SecurityOpt}} {{.HostConfig.Privileged}} "
                              "{{.HostConfig.NetworkMode}} {{.Config.User}}", cid)
            services[service]["isolation_sha256"] = hashlib.sha256(settings.encode()).hexdigest()
    return {"mounted_git_sha": output("git", "rev-parse", "HEAD"), "services": services}


if __name__ == "__main__":
    metadata = collect(sys.argv[1] if len(sys.argv) > 1 else "rc10_amp")
    directory = ROOT / ".runtime/deployment"
    directory.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=directory, delete=False) as handle:
        json.dump(metadata, handle)
        handle.write("\n")
    temp = Path(handle.name)
    temp.chmod(0o644)
    temp.replace(directory / "identity.json")
